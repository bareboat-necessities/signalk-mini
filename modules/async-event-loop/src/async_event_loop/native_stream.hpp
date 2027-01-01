// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#if defined(ARDUINO)
#include <Arduino.h>
#include "async_event_loop_arduino/arduino_serial_stream.hpp"
// Arduino cores before ESP-IDF 5.5, and a few chips, lack this CAN driver.
#if defined(ESP32) && __has_include(<esp_twai_onchip.h>)
#include <esp_idf_version.h>
#include <soc/soc_caps.h>
#if SOC_TWAI_SUPPORTED
#define ASYNC_EVENT_LOOP_HAS_CAN 1
#include "async_event_loop_arduino/esp32_can_stream.hpp"
#endif
#endif
#elif defined(_WIN32)
#include "async_event_loop_windows/serial_stream.hpp"
#else
#include <unistd.h>
#define ASYNC_EVENT_LOOP_HAS_CAN 1
#include "async_event_loop_linux/linux_can_stream.hpp"
#include "async_event_loop_linux/linux_fd_stream.hpp"
#include "async_event_loop_linux/linux_serial_stream.hpp"
#endif

namespace async_event_loop {

#if defined(ARDUINO)
using NativeSerialStream = ArduinoSerialStream;
#if defined(ASYNC_EVENT_LOOP_HAS_CAN)
using NativeCanStream = Esp32CanStream;
#endif

class NativeConsoleStream final : public IByteStream {
public:
    NativeConsoleStream() : serial_(Serial) {}

    void begin(unsigned long baud = 115200) { Serial.begin(baud); }

    int read(uint8_t* dst, size_t max_len) override { return serial_.read(dst, max_len); }
    int write(const uint8_t* src, size_t len) override { return serial_.write(src, len); }
    bool readable() const override { return serial_.readable(); }
    bool writable() const override { return serial_.writable(); }
    bool valid() const override { return serial_.valid(); }

private:
    ArduinoSerialStream serial_;
};
#elif defined(_WIN32)
using NativeSerialStream = WindowsSerialStream;
#else
using NativeSerialStream = LinuxSerialStream;
using NativeCanStream = LinuxCanStream;

class NativeConsoleStream final : public IByteStream {
public:
    NativeConsoleStream() : input_(STDIN_FILENO), output_(STDOUT_FILENO) {}

    void begin(unsigned long = 0) {}

    int read(uint8_t* dst, size_t max_len) override { return input_.read(dst, max_len); }
    int write(const uint8_t* src, size_t len) override { return output_.write(src, len); }
    bool readable() const override { return input_.readable(); }
    bool writable() const override { return output_.writable(); }
    bool valid() const override { return input_.valid() && output_.valid(); }
    int native_fd() const override { return input_.native_fd(); }

private:
    LinuxFdStream input_;
    LinuxFdStream output_;
};
#endif

} // namespace async_event_loop
