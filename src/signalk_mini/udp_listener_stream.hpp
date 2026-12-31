// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#if !defined(ARDUINO)
#include "async_event_loop/native_socket.hpp"
#endif

#include "stream_io.hpp"
#include <async_event_loop.hpp>
#include "config.hpp"

namespace signalk_mini {

class UdpListenerStream final : public async_event_loop::IByteStream {
public:
    UdpListenerStream() = default;
    ~UdpListenerStream() override { close(); }

    UdpListenerStream(const UdpListenerStream&) = delete;
    UdpListenerStream& operator=(const UdpListenerStream&) = delete;

    bool open(const UdpTransportConfig& config) {
        close();
#if defined(ARDUINO)
        (void)config;
        return false;
#else
        if (config.listen_port == 0 && (!config.remote_host || config.remote_port == 0)) return false;
        const evutil_socket_t fd = ::socket(AF_INET, SOCK_DGRAM, 0);
        if (fd < 0) return false;

        int one = 1;
        (void)::setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, reinterpret_cast<const char*>(&one), sizeof(one));
        if (config.allow_broadcast) (void)::setsockopt(fd, SOL_SOCKET, SO_BROADCAST, reinterpret_cast<const char*>(&one), sizeof(one));

        if (evutil_make_socket_nonblocking(fd) != 0) {
            evutil_closesocket(fd);
            return false;
        }

        if (config.listen_port != 0) {
            sockaddr_in addr{};
            addr.sin_family = AF_INET;
            addr.sin_port = htons(config.listen_port);
            if (!config.listen_host || strcmp(config.listen_host, "0.0.0.0") == 0) {
                addr.sin_addr.s_addr = htonl(INADDR_ANY);
            } else if (::inet_pton(AF_INET, config.listen_host, &addr.sin_addr) != 1) {
                evutil_closesocket(fd);
                return false;
            }
            if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
                evutil_closesocket(fd);
                return false;
            }
        }

        if (config.remote_host && config.remote_port != 0) {
            remote_addr_ = sockaddr_in{};
            remote_addr_.sin_family = AF_INET;
            remote_addr_.sin_port = htons(config.remote_port);
            if (strcmp(config.remote_host, "255.255.255.255") == 0) {
                remote_addr_.sin_addr.s_addr = htonl(INADDR_BROADCAST);
            } else if (::inet_pton(AF_INET, config.remote_host, &remote_addr_.sin_addr) != 1) {
                evutil_closesocket(fd);
                return false;
            }
            remote_addr_ready_ = true;
        }

        fd_ = fd;
        return true;
#endif
    }

    void close() {
#if !defined(ARDUINO)
        if (fd_ >= 0) {
            evutil_closesocket(fd_);
            fd_ = -1;
        }
        remote_addr_ = sockaddr_in{};
        remote_addr_ready_ = false;
#endif
    }

    uint64_t sender() const { return sender_; }

    int read(uint8_t* dst, size_t max_len) override {
#if defined(ARDUINO)
        (void)dst;
        (void)max_len;
        return 0;
#else
        if (fd_ < 0 || !dst || max_len == 0) return 0;
        sockaddr_in from{};
        ev_socklen_t length = sizeof(from);
        const auto n = ::recvfrom(fd_, reinterpret_cast<char*>(dst), max_len, 0, reinterpret_cast<sockaddr*>(&from), &length);
        sender_ = (static_cast<uint64_t>(from.sin_addr.s_addr) << 16) | from.sin_port;
        if (n < 0) {
            if (async_event_loop::socket_retryable()) return 0;
            return -1;
        }
        return static_cast<int>(n);
#endif
    }

    int write(const uint8_t* src, size_t len) override {
#if defined(ARDUINO)
        (void)src;
        (void)len;
        return 0;
#else
        if (fd_ < 0 || !remote_addr_ready_ || !src || len == 0) return 0;
        const auto n = ::sendto(fd_, reinterpret_cast<const char*>(src), len, 0, reinterpret_cast<const sockaddr*>(&remote_addr_), sizeof(remote_addr_));
        if (n < 0) {
            if (async_event_loop::socket_retryable()) return 0;
            return -1;
        }
        return static_cast<int>(n);
#endif
    }

    bool readable() const override {
#if defined(ARDUINO)
        return false;
#else
        if (fd_ < 0) return false;
        return async_event_loop::socket_available(fd_) > 0;
#endif
    }

    bool writable() const override {
#if defined(ARDUINO)
        return false;
#else
        return fd_ >= 0 && remote_addr_ready_;
#endif
    }

    bool valid() const override {
#if defined(ARDUINO)
        return false;
#else
        return fd_ >= 0;
#endif
    }

    bool is_datagram() const override { return true; }

    async_event_loop::NativeDescriptor native_fd() const override {
#if defined(ARDUINO)
        return -1;
#else
        return fd_;
#endif
    }

private:
    uint64_t sender_ = 0;
#if !defined(ARDUINO)
    evutil_socket_t fd_ = -1;
    sockaddr_in remote_addr_{};
    bool remote_addr_ready_ = false;
#endif
};

} // namespace signalk_mini
