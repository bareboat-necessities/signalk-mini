// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
#else
#include <arpa/inet.h>
#include <netdb.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <unistd.h>
#endif
#include <errno.h>
#include <event2/util.h>

namespace async_event_loop {

inline bool socket_retryable() {
    const int error = EVUTIL_SOCKET_ERROR();
#ifdef _WIN32
    return error == WSAEWOULDBLOCK || error == WSAEINTR;
#else
    return error == EAGAIN || error == EWOULDBLOCK || error == EINTR;
#endif
}

inline bool connect_pending(int error) {
#ifdef _WIN32
    return error == WSAEWOULDBLOCK || error == WSAEINPROGRESS || error == WSAEALREADY;
#else
    return error == EINPROGRESS || error == EALREADY || error == EWOULDBLOCK;
#endif
}

inline size_t socket_available(evutil_socket_t fd) {
#ifdef _WIN32
    u_long n = 0;
    return ioctlsocket(fd, FIONREAD, &n) == 0 ? n : 0;
#else
    int n = 0;
    return ioctl(fd, FIONREAD, &n) == 0 && n > 0 ? static_cast<size_t>(n) : 0;
#endif
}

} // namespace async_event_loop
