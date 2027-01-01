// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once
#include "async_event_loop/event_loop.hpp"
#include <windows.h>
#include <string>

namespace async_event_loop {

// COM handles cannot be registered with Winsock select. The scheduler polls
// readable(), with immediate reads and a bounded write timeout.
class WindowsSerialStream final : public IByteStream {
public:
    WindowsSerialStream() = default;
    WindowsSerialStream(const WindowsSerialStream&) = delete;
    WindowsSerialStream& operator=(const WindowsSerialStream&) = delete;
    ~WindowsSerialStream() override { close(); }

    bool open(const char* device, unsigned long baud) {
        close();
        if (!device || !*device) return false;
        std::string path(device);
        if (path.rfind("\\\\.\\", 0) != 0) path.insert(0, "\\\\.\\");
        handle_ = CreateFileA(path.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
                              OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL, nullptr);
        if (!valid()) return false;
        DCB options{};
        options.DCBlength = sizeof(options);
        options.BaudRate = baud;
        options.ByteSize = 8;
        options.Parity = NOPARITY;
        options.StopBits = ONESTOPBIT;
        options.fBinary = TRUE;
        options.fDtrControl = DTR_CONTROL_ENABLE;
        options.fRtsControl = RTS_CONTROL_ENABLE;
        COMMTIMEOUTS timeouts{};
        timeouts.ReadIntervalTimeout = MAXDWORD;
        timeouts.WriteTotalTimeoutConstant = 10;
        if (!SetCommState(handle_, &options) || !SetCommTimeouts(handle_, &timeouts)) {
            close();
            return false;
        }
        return true;
    }
    void close() {
        if (valid()) CloseHandle(handle_);
        handle_ = INVALID_HANDLE_VALUE;
    }
    // Whether the device was unplugged while open.
    bool lost() const {
        DWORD errors{};
        COMSTAT status{};
        return valid() && !ClearCommError(handle_, &errors, &status);
    }
    bool valid() const override { return handle_ != INVALID_HANDLE_VALUE; }
    bool writable() const override { return valid(); }
    bool readable() const override {
        DWORD errors{};
        COMSTAT status{};
        return valid() && ClearCommError(handle_, &errors, &status) && status.cbInQue;
    }
    int read(uint8_t* dst, size_t len) override {
        DWORD n{};
        return ReadFile(handle_, dst, static_cast<DWORD>(len), &n, nullptr) ? static_cast<int>(n) : -1;
    }
    int write(const uint8_t* src, size_t len) override {
        DWORD n{};
        return WriteFile(handle_, src, static_cast<DWORD>(len), &n, nullptr) ? static_cast<int>(n) : -1;
    }
private:
    HANDLE handle_ = INVALID_HANDLE_VALUE;
};

} // namespace async_event_loop
