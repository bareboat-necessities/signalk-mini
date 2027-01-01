// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// Esp32CanStream against a stand-in for the driver of the chip.

#include <stdio.h>

#include <async_event_loop_arduino/esp32_can_stream.hpp>

struct FakeNode {
    twai_onchip_node_config_t config;
    twai_event_callbacks_t callbacks;
    void* context;
    bool enabled;
    twai_frame_header_t header;
};

static FakeNode* node = nullptr;
static int fail_step = 0; // 1: create, 2: register, 3: enable
static int failures = 0;

esp_err_t twai_new_node_onchip(const twai_onchip_node_config_t* config, twai_node_handle_t* out) {
    // ESP-IDF before 5.5.2 wants a transmit queue even to listen.
    if (fail_step == 1 || node || config->tx_queue_depth == 0) return -1;
    *out = node = new FakeNode{};
    node->config = *config;
    return ESP_OK;
}
esp_err_t twai_node_register_event_callbacks(twai_node_handle_t n, const twai_event_callbacks_t* callbacks, void* context) {
    n->callbacks = *callbacks;
    n->context = context;
    return fail_step == 2 || n->enabled ? -1 : ESP_OK;
}
esp_err_t twai_node_enable(twai_node_handle_t n) { return fail_step == 3 ? -1 : (n->enabled = true, ESP_OK); }
esp_err_t twai_node_disable(twai_node_handle_t n) { return n->enabled ? (n->enabled = false, ESP_OK) : -1; }
esp_err_t twai_node_delete(twai_node_handle_t n) {
    if (n->enabled) return -1;
    delete n;
    node = nullptr;
    return ESP_OK;
}
esp_err_t twai_node_receive_from_isr(twai_node_handle_t n, twai_frame_t* frame) {
    frame->header = n->header;
    for (size_t i = 0; i < n->header.dlc && i < frame->buffer_len; ++i) frame->buffer[i] = static_cast<uint8_t>(i + 1);
    return ESP_OK;
}

static void check(bool ok, const char* what) {
    if (ok) return;
    ++failures;
    fprintf(stderr, "FAILED: %s\n", what);
}

static void arrive(uint32_t id, uint16_t size, bool extended = true, bool remote = false) {
    node->header = {};
    node->header.id = id;
    node->header.dlc = size;
    node->header.ide = extended;
    node->header.rtr = remote;
    node->callbacks.on_rx_done(node, nullptr, node->context);
}

int main() {
    using Result = async_event_loop::Esp32CanStream::Result;
    uint32_t id = 0;
    uint8_t size = 0;
    uint8_t data[8]{};
    {
        async_event_loop::Esp32CanStream stream;
        check(!stream.valid() && !stream.readable() && stream.read_frame(id, size, data) == Result::Lost, "closed at first");
        for (fail_step = 1; fail_step <= 3; ++fail_step)
            check(!stream.open(6, 5, 250000) && !stream.valid() && !node && open_queues == 0, "a failed open leaves nothing");
        fail_step = 0;

        check(stream.open(6, 5, 250000) && stream.valid() && node->enabled, "opens");
        check(node->config.flags.enable_listen_only, "only listens");
        check(node->config.io_cfg.rx == 6 && node->config.io_cfg.tx == 5 && node->config.io_cfg.quanta_clk_out == GPIO_NUM_NC &&
              node->config.io_cfg.bus_off_indicator == GPIO_NUM_NC && node->config.bit_timing.bitrate == 250000, "pins and bit rate");

        check(!stream.readable() && stream.read_frame(id, size, data) == Result::None, "no frame yet");
        arrive(0x123, 8, false);
        arrive(0x09F11223, 0, true, true);
        check(!stream.readable(), "ignores 11-bit and remote frames");
        arrive(0x09F11223, 3);
        check(stream.readable() && stream.read_frame(id, size, data) == Result::Frame && id == 0x09F11223 && size == 3 &&
              data[0] == 1 && data[2] == 3 && data[3] == 0, "passes a frame on");
        arrive(0x09F11223, 15);
        check(stream.read_frame(id, size, data) == Result::Frame && size == 8, "a frame has at most 8 bytes");

        for (size_t i = 0; i < stream.QueueLength + 5; ++i) arrive(static_cast<uint32_t>(i), 8);
        check(stream.take_dropped() == 5 && stream.take_dropped() == 0, "counts frames that did not fit");
        size_t count = 0;
        while (stream.read_frame(id, size, data) == Result::Frame) check(id == count++, "keeps the order");
        check(count == stream.QueueLength, "keeps the frames that fit");

        check(stream.open(6, -1, 250000) && open_queues == 1 && node->config.io_cfg.tx == -1, "opens again, without tx pin");
    }
    check(!node && open_queues == 0, "the destructor closes");
    if (!failures) printf("ok\n");
    return failures ? 1 : 0;
}
