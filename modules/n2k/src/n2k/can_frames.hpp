// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "library.hpp"
#include "message.hpp"

namespace n2k {

// One CAN frame with a 29-bit identifier.
struct CanFrame {
    uint32_t id = 0;
    uint8_t size = 0; // 0 to 8
    uint8_t data[8]{};
};

// Puts the frames of a bus together to messages, with the NMEA2000 library in
// its listen-only mode. It cannot send: every frame the library might want to
// send is refused here.
class FrameAssembler final : private tNMEA2000 {
public:
    FrameAssembler() {
        SetMode(N2km_ListenOnly);
        EnableForward(false);
        // Open() would also allocate handlers for requests from the bus, which
        // a listener does not need and nobody could free.
        N2kCANMsgBuf = new tN2kCANMsg[MessagesAtOnce];
        MaxN2kCANMsgs = MessagesAtOnce;
        for (uint8_t i = 0; i < MessagesAtOnce; ++i) N2kCANMsgBuf[i].FreeMessage();
        AttachMsgHandler(&handler_);
        // Open() prepares the library, which would then drop all frames for
        // 200 ms while a CAN controller starts up. Here it need not wait.
        Open();
        OpenState = os_Open;
    }
    // The library has no destructor that gives its memory back.
    ~FrameAssembler() {
        DetachMsgHandler(&handler_);
        delete[] N2kCANMsgBuf;
        delete[] CANSendFrameBuf;
        delete[] Devices;
    }
    FrameAssembler(const FrameAssembler&) = delete;
    FrameAssembler& operator=(const FrameAssembler&) = delete;

    // Calls on_message(const Message&) if the frame completes a message. The
    // message is only valid during the call.
    template<typename F>
    void feed(const CanFrame& frame, F&& on_message) {
        if (frame.size > 8) return;
        frame_ = &frame;
        handler_.call = [](void* context, const Message& message) { (*static_cast<F*>(context))(message); };
        handler_.context = const_cast<void*>(static_cast<const void*>(&on_message));
        ParseMessages();
        frame_ = nullptr;
        handler_.call = nullptr;
    }

    // Forgets unfinished messages.
    void reset() {
        for (uint8_t i = 0; i < MaxN2kCANMsgs; ++i) N2kCANMsgBuf[i].FreeMessage();
    }

private:
    // Two devices can send fast-packet messages at the same time.
    static constexpr uint8_t MessagesAtOnce = 24;

    struct Handler final : tMsgHandler {
        Handler() : tMsgHandler(0) {}
        void HandleMsg(const tN2kMsg& message) override {
            if (!call || message.DataLen < 0) return;
            Message out;
            out.pgn = static_cast<uint32_t>(message.PGN);
            out.source = message.Source;
            out.data = message.Data;
            out.size = static_cast<size_t>(message.DataLen);
            call(context, out);
        }
        void (*call)(void*, const Message&) = nullptr;
        void* context = nullptr;
    };

    bool CANOpen() override { return true; }
    bool CANSendFrame(unsigned long, unsigned char, const unsigned char*, bool) override { return false; }
    bool CANGetFrame(unsigned long& id, unsigned char& size, unsigned char* data) override {
        if (!frame_) return false;
        id = frame_->id;
        size = frame_->size;
        memcpy(data, frame_->data, sizeof(frame_->data));
        frame_ = nullptr;
        return true;
    }

    Handler handler_;
    const CanFrame* frame_ = nullptr;
};

} // namespace n2k
