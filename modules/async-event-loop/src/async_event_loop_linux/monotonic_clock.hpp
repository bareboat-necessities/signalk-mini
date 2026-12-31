// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stdint.h>
#include <chrono>
#include "async_event_loop/scheduler.hpp"

namespace async_event_loop {

class LinuxMonotonicClock final : public IClock {
public:
    uint64_t micros() const override {
        using namespace std::chrono;
        return duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count();
    }
};

} // namespace async_event_loop
