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
// ESP32, called TWAI there. The controller only listens: it does not even
// acknowledge frames, and write() does not send anything.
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

    Esp32CanStream() = default;
    Esp32CanStream(const Esp32CanStream&) = delete;
    Esp32CanStream& operator=(const Esp32CanStream&) = delete;
    ~Esp32CanStream() override { close(); }

    // tx_pin keeps the transmit input of the transceiver at rest. It can be -1
    // if nothing is connected there and ESP-IDF is 5.5.2 or later.
    bool open(int rx_pin, int tx_pin, uint32_t bitrate) {
        close();
        queue_ = xQueueCreate(QueueLength, sizeof(QueuedFrame));
        if (!queue_) return false;
        twai_onchip_node_config_t config{};
        config.io_cfg.tx = static_cast<gpio_num_t>(tx_pin);
        config.io_cfg.rx = static_cast<gpio_num_t>(rx_pin);
        config.io_cfg.quanta_clk_out = GPIO_NUM_NC;
        config.io_cfg.bus_off_indicator = GPIO_NUM_NC;
        config.bit_timing.bitrate = bitrate;
        config.tx_queue_depth = 1; // never used, but ESP-IDF before 5.5.2 asks for it
        config.flags.enable_listen_only = true;
        twai_event_callbacks_t callbacks{};
        callbacks.on_rx_done = &Esp32CanStream::on_frame;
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

    twai_node_handle_t node_ = nullptr;
    QueueHandle_t queue_ = nullptr;
    std::atomic<uint32_t> dropped_{0};
};

} // namespace async_event_loop
