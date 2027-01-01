// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <atomic>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include <esp_twai.h>
#include <esp_twai_onchip.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>

#include "async_event_loop/event_loop.hpp"

namespace async_event_loop {

// Receives the frames with 29-bit identifiers through the CAN controller of an
// ESP32, called TWAI there. Unless it is opened to send, the controller only
// listens and does not even acknowledge frames.
class Esp32CanStream final : public IByteStream {
public:
    enum class Result : uint8_t {
        Frame,
        None, // nothing to read now
        Down, // unused here, as in LinuxCanStream
        Lost, // not open
    };

    // About 140 ms of a full bus at 250 kbit/s, while the sketch does other work.
    static constexpr size_t QueueLength = 256;
    static constexpr size_t SendQueueLength = 8;

    Esp32CanStream() = default;
    Esp32CanStream(const Esp32CanStream&) = delete;
    Esp32CanStream& operator=(const Esp32CanStream&) = delete;
    ~Esp32CanStream() override { close(); }

    // tx_pin keeps the transmit input of the transceiver at rest. It can be -1
    // if nothing is connected there and ESP-IDF is 5.5.2 or later.
    bool open(int rx_pin, int tx_pin, uint32_t bitrate, bool send = false) {
        close();
        queue_ = xQueueCreate(QueueLength, sizeof(QueuedFrame));
        if (!queue_) return false;
        twai_onchip_node_config_t config{};
        config.io_cfg.tx = static_cast<gpio_num_t>(tx_pin);
        config.io_cfg.rx = static_cast<gpio_num_t>(rx_pin);
        config.io_cfg.quanta_clk_out = GPIO_NUM_NC;
        config.io_cfg.bus_off_indicator = GPIO_NUM_NC;
        config.bit_timing.bitrate = bitrate;
        config.tx_queue_depth = SendQueueLength; // ESP-IDF before 5.5.2 wants it to listen, too
        config.fail_retry_cnt = -1;              // repeat a frame until another device has it
        config.flags.enable_listen_only = !send;
        twai_event_callbacks_t callbacks{};
        callbacks.on_rx_done = &Esp32CanStream::on_frame;
        callbacks.on_tx_done = &Esp32CanStream::on_sent;
        callbacks.on_state_change = &Esp32CanStream::on_state;
        for (auto& frame : sending_) frame.busy = false;
        bus_off_ = false;
        sends_ = send;
        if (twai_new_node_onchip(&config, &node_) != ESP_OK) {
            node_ = nullptr;
            close();
            return false;
        }
        if (twai_node_register_event_callbacks(node_, &callbacks, this) != ESP_OK || twai_node_enable(node_) != ESP_OK) {
            close();
            return false;
        }
        return true;
    }

    void close() {
        if (node_) {
            // Fails if the node is not enabled, which is what delete needs.
            twai_node_disable(node_);
            twai_node_delete(node_);
            node_ = nullptr;
        }
        if (queue_) vQueueDelete(queue_);
        queue_ = nullptr;
    }

    Result read_frame(uint32_t& id, uint8_t& size, uint8_t (&data)[8]) {
        if (!queue_) return Result::Lost;
        QueuedFrame frame;
        if (xQueueReceive(queue_, &frame, 0) != pdTRUE) return Result::None;
        id = frame.id;
        size = frame.size;
        memcpy(data, frame.data, sizeof(data));
        return Result::Frame;
    }

    // Sends a frame with a 29-bit identifier. Returns false if that is not
    // possible now because the frames before it still wait.
    bool write_frame(uint32_t id, uint8_t size, const uint8_t (&data)[8]) {
        if (!node_ || !sends_ || bus_off_ || size > 8) return false;
        for (auto& slot : sending_) {
            if (slot.busy) continue;
            // The driver reads this until on_sent().
            memcpy(slot.data, data, sizeof(slot.data));
            slot.frame = twai_frame_t{};
            slot.frame.header.id = id;
            slot.frame.header.dlc = size;
            slot.frame.header.ide = true;
            slot.frame.buffer = slot.data;
            slot.frame.buffer_len = size;
            slot.busy = true;
            if (twai_node_transmit(node_, &slot.frame, 0) == ESP_OK) return true;
            slot.busy = false;
            return false;
        }
        return false;
    }

    // The controller left the bus after too many errors. open() it again, but
    // not at once: it may be this device that disturbs the bus.
    bool bus_off() const { return bus_off_; }

    // Frames that came while the queue was full, since the last call.
    uint32_t take_dropped() { return dropped_.exchange(0); }

    int read(uint8_t*, size_t) override { return 0; } // use read_frame()
    int write(const uint8_t*, size_t) override { return 0; }
    bool readable() const override { return queue_ && uxQueueMessagesWaiting(queue_) != 0; }
    bool writable() const override { return false; }
    bool valid() const override { return node_ != nullptr; }
    bool is_datagram() const override { return true; }

private:
    struct QueuedFrame {
        uint32_t id;
        uint8_t size;
        uint8_t data[8];
    };

    // Runs in an interrupt.
    static bool on_frame(twai_node_handle_t node, const twai_rx_done_event_data_t*, void* context) {
        auto& self = *static_cast<Esp32CanStream*>(context);
        QueuedFrame queued{};
        twai_frame_t frame{};
        frame.buffer = queued.data;
        frame.buffer_len = sizeof(queued.data);
        if (twai_node_receive_from_isr(node, &frame) != ESP_OK || !frame.header.ide || frame.header.rtr) return false;
        queued.id = frame.header.id;
        queued.size = static_cast<uint8_t>(frame.header.dlc > 8 ? 8 : frame.header.dlc);
        BaseType_t woken = pdFALSE;
        if (xQueueSendFromISR(self.queue_, &queued, &woken) != pdTRUE) self.dropped_.fetch_add(1);
        return woken == pdTRUE;
    }

    static bool on_sent(twai_node_handle_t, const twai_tx_done_event_data_t* event, void* context) {
        for (auto& slot : static_cast<Esp32CanStream*>(context)->sending_)
            if (event->done_tx_frame == &slot.frame) slot.busy = false;
        return false;
    }

    static bool on_state(twai_node_handle_t, const twai_state_change_event_data_t* event, void* context) {
        if (event->new_sta == TWAI_ERROR_BUS_OFF) static_cast<Esp32CanStream*>(context)->bus_off_ = true;
        return false;
    }

    struct SendingFrame {
        twai_frame_t frame{};
        uint8_t data[8]{};
        std::atomic<bool> busy{false};
    };

    SendingFrame sending_[SendQueueLength];
    std::atomic<bool> bus_off_{false};
    bool sends_ = false;
    twai_node_handle_t node_ = nullptr;
    QueueHandle_t queue_ = nullptr;
    std::atomic<uint32_t> dropped_{0};
};

} // namespace async_event_loop
