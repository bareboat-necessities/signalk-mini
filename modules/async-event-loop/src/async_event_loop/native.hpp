// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>

#if defined(ARDUINO)
#include "async_event_loop_arduino/arduino_clock.hpp"
#include "async_event_loop_arduino/arduino_loop.hpp"

namespace async_event_loop {
using NativeDescriptor = int;
using NativeClock = ArduinoClock;
using NativeScheduler = ArduinoLoop;

template<size_t MaxCallbacks>
using NativeSchedulerFor = ArduinoLoopImpl<MaxCallbacks>;
} // namespace async_event_loop

#elif defined(__linux__) || defined(_WIN32)
#include "async_event_loop_linux/monotonic_clock.hpp"
#include "async_event_loop_linux/libevent_loop.hpp"

namespace async_event_loop {
using NativeDescriptor = evutil_socket_t;
using NativeClock = LinuxMonotonicClock;
using NativeScheduler = LinuxLibeventLoop;

/** N is unused on Linux; scheduler capacity is unbounded and heap-backed. */
template<size_t>
using NativeSchedulerFor = LinuxLibeventLoop;
} // namespace async_event_loop

#else
#error "Unsupported pypilot-event-loop platform: define ARDUINO or build on Linux/Windows"
#endif
