#pragma once
#include "esp_twai.h"

enum gpio_num_t : int { GPIO_NUM_NC = -1 };
struct twai_onchip_node_config_t {
    struct {
        gpio_num_t tx, rx, quanta_clk_out, bus_off_indicator;
    } io_cfg;
    struct {
        uint32_t bitrate;
    } bit_timing;
    int8_t fail_retry_cnt;
    uint32_t tx_queue_depth;
    struct {
        uint32_t enable_listen_only : 1;
    } flags;
};

esp_err_t twai_new_node_onchip(const twai_onchip_node_config_t*, twai_node_handle_t*);
