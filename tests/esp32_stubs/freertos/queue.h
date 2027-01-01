#pragma once
#include <deque>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <vector>

#include "FreeRTOS.h"

struct FakeQueue {
    size_t length, item;
    std::deque<std::vector<uint8_t>> items;
};
using QueueHandle_t = FakeQueue*;
inline int open_queues = 0;

inline QueueHandle_t xQueueCreate(size_t length, size_t item) { ++open_queues; return new FakeQueue{length, item, {}}; }
inline void vQueueDelete(QueueHandle_t queue) { --open_queues; delete queue; }
inline size_t uxQueueMessagesWaiting(QueueHandle_t queue) { return queue->items.size(); }
inline BaseType_t xQueueSendFromISR(QueueHandle_t queue, const void* item, BaseType_t* woken) {
    if (queue->items.size() == queue->length) return pdFALSE;
    const auto* bytes = static_cast<const uint8_t*>(item);
    queue->items.emplace_back(bytes, bytes + queue->item);
    *woken = pdTRUE;
    return pdTRUE;
}
inline BaseType_t xQueueReceive(QueueHandle_t queue, void* item, int) {
    if (queue->items.empty()) return pdFALSE;
    memcpy(item, queue->items.front().data(), queue->item);
    queue->items.pop_front();
    return pdTRUE;
}
