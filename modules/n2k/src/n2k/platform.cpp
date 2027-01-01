// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// The NMEA2000 library has its own clock on Linux, ESP32 and Arduino. Elsewhere
// it asks the application for millis().

#if !defined(ARDUINO) && !defined(ESP_PLATFORM) && !defined(__linux__)

#include <chrono>
#include <stdint.h>

extern "C" uint32_t millis() {
    using namespace std::chrono;
    return static_cast<uint32_t>(duration_cast<milliseconds>(steady_clock::now().time_since_epoch()).count());
}

#endif
