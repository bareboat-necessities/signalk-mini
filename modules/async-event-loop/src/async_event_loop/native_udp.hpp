// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#if defined(__linux__) || defined(_WIN32)
#include "async_event_loop_linux/linux_udp_datagram_stream.hpp"
#endif

#if defined(ARDUINO) && defined(ASYNC_EVENT_LOOP_ENABLE_ARDUINO_WIFI_UDP)
#include "async_event_loop_arduino/arduino_wifi_udp.hpp"
#endif

namespace async_event_loop {

#if defined(__linux__) || defined(_WIN32)
using NativeUdpDatagramStream = LinuxUdpDatagramStream;
#endif

#if defined(ARDUINO) && defined(ASYNC_EVENT_LOOP_ENABLE_ARDUINO_WIFI_UDP)
using NativeUdpDatagramStream = ArduinoWiFiUdpDatagramStream;
#endif

} // namespace async_event_loop
