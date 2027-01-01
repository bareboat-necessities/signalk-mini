// The parts of Espressif's CAN driver that Esp32CanStream uses, for a test
// without an ESP32. The test implements the functions.
#pragma once
#include <stddef.h>
#include <stdint.h>

using esp_err_t = int;
constexpr esp_err_t ESP_OK = 0;
using twai_node_handle_t = struct FakeNode*;

struct twai_frame_header_t {
    uint32_t id;
    uint16_t dlc;
    struct {
        uint32_t ide : 1;
        uint32_t rtr : 1;
    };
};
struct twai_frame_t {
    twai_frame_header_t header;
    uint8_t* buffer;
    size_t buffer_len;
};
struct twai_rx_done_event_data_t {};
struct twai_tx_done_event_data_t {
    bool is_tx_success;
    const twai_frame_t* done_tx_frame;
};
enum twai_error_state_t { TWAI_ERROR_ACTIVE, TWAI_ERROR_WARNING, TWAI_ERROR_PASSIVE, TWAI_ERROR_BUS_OFF };
struct twai_state_change_event_data_t {
    twai_error_state_t old_sta, new_sta;
};
struct twai_event_callbacks_t {
    bool (*on_rx_done)(twai_node_handle_t, const twai_rx_done_event_data_t*, void*);
    bool (*on_tx_done)(twai_node_handle_t, const twai_tx_done_event_data_t*, void*);
    bool (*on_state_change)(twai_node_handle_t, const twai_state_change_event_data_t*, void*);
};

esp_err_t twai_node_enable(twai_node_handle_t);
esp_err_t twai_node_disable(twai_node_handle_t);
esp_err_t twai_node_delete(twai_node_handle_t);
esp_err_t twai_node_register_event_callbacks(twai_node_handle_t, const twai_event_callbacks_t*, void*);
esp_err_t twai_node_transmit(twai_node_handle_t, const twai_frame_t*, int timeout_ms);
esp_err_t twai_node_receive_from_isr(twai_node_handle_t, twai_frame_t*);
