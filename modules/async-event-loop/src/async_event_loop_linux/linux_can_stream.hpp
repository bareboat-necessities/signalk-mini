// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <errno.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <sys/socket.h>
#include <unistd.h>

#include "async_event_loop/event_loop.hpp"

namespace async_event_loop {

// Receives the frames with 29-bit identifiers from a SocketCAN interface. The
// interface must be configured and up. Only write_frame() sends.
class LinuxCanStream final : public IByteStream {
public:
    enum class Result : uint8_t {
        Frame,
        None, // nothing to read now
        Down, // the interface went down; frames resume when it is up again
        Lost, // the interface is gone: open() again
    };

    LinuxCanStream() = default;
    LinuxCanStream(const LinuxCanStream&) = delete;
    LinuxCanStream& operator=(const LinuxCanStream&) = delete;
    ~LinuxCanStream() override { close(); }

    bool open(const char* interface_name) {
        close();
        if (!interface_name || !*interface_name || strlen(interface_name) >= IFNAMSIZ) return false;
        const unsigned index = ::if_nametoindex(interface_name);
        if (!index) return false;
        fd_ = ::socket(PF_CAN, SOCK_RAW | SOCK_NONBLOCK | SOCK_CLOEXEC, CAN_RAW);
        if (fd_ < 0) return false;
        can_filter filter{};
        filter.can_id = CAN_EFF_FLAG;
        filter.can_mask = CAN_EFF_FLAG | CAN_RTR_FLAG;
        sockaddr_can address{};
        address.can_family = AF_CAN;
        address.can_ifindex = static_cast<int>(index);
        if (::setsockopt(fd_, SOL_CAN_RAW, CAN_RAW_FILTER, &filter, sizeof(filter)) != 0 ||
            ::bind(fd_, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) != 0) {
            close();
            return false;
        }
        return true;
    }

    void close() {
        if (fd_ >= 0) ::close(fd_);
        fd_ = -1;
    }

    Result read_frame(uint32_t& id, uint8_t& size, uint8_t (&data)[8]) {
        can_frame frame{};
        const int n = read(reinterpret_cast<uint8_t*>(&frame), sizeof(frame));
        if (n == 0) return Result::None;
        if (n < 0) return errno == ENETDOWN ? Result::Down : Result::Lost;
        if (n != static_cast<int>(sizeof(frame)) || frame.can_dlc > 8) return Result::Lost;
        id = frame.can_id & CAN_EFF_MASK;
        size = frame.can_dlc;
        memcpy(data, frame.data, sizeof(data));
        return Result::Frame;
    }

    // Sends a frame with a 29-bit identifier. Returns false if that is not
    // possible now: the queue of the interface is full, or it is down.
    bool write_frame(uint32_t id, uint8_t size, const uint8_t (&data)[8]) {
        if (fd_ < 0 || size > 8) return false;
        can_frame frame{};
        frame.can_id = (id & CAN_EFF_MASK) | CAN_EFF_FLAG;
        frame.can_dlc = size;
        memcpy(frame.data, data, size);
        return ::write(fd_, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame));
    }

    int read(uint8_t* dst, size_t max_len) override {
        if (fd_ < 0 || !dst || max_len == 0) return 0;
        const ssize_t n = ::read(fd_, dst, max_len);
        if (n < 0) return errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR ? 0 : -1;
        return static_cast<int>(n);
    }
    int write(const uint8_t*, size_t) override { return 0; }
    bool readable() const override { return fd_ >= 0; }
    bool writable() const override { return false; }
    bool valid() const override { return fd_ >= 0; }
    bool is_datagram() const override { return true; }
    int native_fd() const override { return fd_; }

private:
    int fd_ = -1;
};

} // namespace async_event_loop
