// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>

#include "can_frames.hpp"
#include "gateway_formats.hpp"
#include "message.hpp"

namespace n2k {

enum class Format : uint8_t {
    Can,       // frames from a CAN controller, through frame()
    Actisense, // binary of NGT-1, NGX-1 and W2K-1
    YdRaw,     // text of Yacht Devices gateways, one frame a line
    N2kAscii,  // text of Actisense gateways, one message a line
    Ikonvert,  // text of Digital Yacht gateways, one message a line
};

// Turns what one connection delivers into complete messages. Each function
// calls on_message(const Message&), whose argument is valid during the call.
class Receiver {
public:
    struct Counters {
        uint32_t messages = 0;
        uint32_t errors = 0; // damaged, unknown or lost lines and frames
    };

    explicit Receiver(Format format) : format_(format) {}

    Format format() const { return format_; }
    const Counters& counters() const { return counters_; }
    void count_errors(uint32_t count) { counters_.errors += count; }

    template<typename F>
    void frame(const CanFrame& frame, F&& on_message) {
        frames_.feed(frame, [&](const Message& message) { deliver(message, on_message); });
    }

    template<typename F>
    void bytes(const uint8_t* data, size_t count, F&& on_message) {
        if (format_ == Format::Actisense)
            counters_.errors += static_cast<uint32_t>(
                actisense_.feed(data, count, [&](const Message& message) { deliver(message, on_message); }));
        else if (format_ != Format::Can)
            counters_.errors += static_cast<uint32_t>(
                lines_.feed(data, count, [&](const char* text, size_t size) { line(text, size, on_message); }));
    }

    // A datagram has whole lines and frames, whoever sent the one before. A
    // message may still need the CAN frames of several datagrams.
    template<typename F>
    void datagram(const uint8_t* data, size_t count, F&& on_message) {
        actisense_.reset();
        lines_.reset();
        bytes(data, count, on_message);
        if (format_ != Format::Actisense && format_ != Format::Can)
            counters_.errors += static_cast<uint32_t>(
                lines_.end([&](const char* text, size_t size) { line(text, size, on_message); }));
    }

    // Forgets all that is unfinished when the connection starts again.
    void reset() {
        frames_.reset();
        actisense_.reset();
        lines_.reset();
        off_bus_ = false;
    }

    // Whether the gateway has said, since the last call, that it is not on the
    // bus and waits for the command to go there.
    bool take_off_bus() {
        const bool off = off_bus_;
        off_bus_ = false;
        return off;
    }

private:
    template<typename F>
    void deliver(const Message& message, F& on_message) {
        ++counters_.messages;
        on_message(message);
    }

    template<typename F>
    void line(const char* text, size_t size, F& on_message) {
        if (format_ == Format::YdRaw) {
            CanFrame frame;
            if (parse_yd_raw(text, size, frame)) return this->frame(frame, on_message);
        } else if (format_ == Format::Ikonvert && is_ikonvert_answer(text, size)) {
            if (ikonvert_is_off_bus(text, size)) off_bus_ = true;
            return;
        } else {
            uint8_t buffer[MaxMessageSize];
            Message message;
            if (format_ == Format::Ikonvert ? parse_ikonvert(text, size, buffer, message) : parse_n2k_ascii(text, size, buffer, message))
                return deliver(message, on_message);
        }
        ++counters_.errors;
    }

    const Format format_;
    Counters counters_;
    FrameAssembler frames_;
    ActisenseReader actisense_;
    LineReader lines_;
    bool off_bus_ = false;
};

} // namespace n2k
