// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "can_frames.hpp"
#include "library.hpp"

namespace n2k {

static constexpr uint8_t MaxAddress = 251;
static constexpr uint8_t NoAddress = 254;
static constexpr uint32_t MaxUniqueNumber = 0x1FFFFF;

struct NodeConfig {
    uint8_t address = 110; // wanted; another device may already have it
    // Two devices of one network must not have the same number.
    uint32_t unique_number = 1;
    const char* model = "signalk-mini";
    const char* version = "";
};

// Makes this program a device of its own on a CAN bus: it claims an address,
// answers who it is, sends its heartbeat and then lets send() send messages.
// The NMEA2000 library does that part. What the other devices report does not
// come through here; FrameAssembler reads it.
class Node final : private tNMEA2000 {
public:
    // Puts one frame on the bus, or returns false to get it again later.
    using FrameSink = bool (*)(void* context, const CanFrame& frame);

    Node(const NodeConfig& config, FrameSink sink, void* context) : sink_(sink), context_(context) {
        char serial[12];
        snprintf(serial, sizeof(serial), "%lu", static_cast<unsigned long>(config.unique_number & MaxUniqueNumber));
        product_.Set(serial, 1, config.model, config.version, "", 1);
        SetProductInformation(&product_);
        // A gateway between networks. 2046 is the code of no manufacturer.
        SetDeviceInformation(config.unique_number & MaxUniqueNumber, 130, 25, 2046, 4);
        SetMode(N2km_NodeOnly, config.address <= MaxAddress ? config.address : NodeConfig().address);
        EnableForward(false);
        // Before the messages: the library skips this once it has those.
        MaxCANSendFrames = FrameBuffer;
        InitCANFrameBuffers();
        // Open() would also allocate handlers, which nobody could free.
        N2kCANMsgBuf = new tN2kCANMsg[MessagesAtOnce];
        MaxN2kCANMsgs = MessagesAtOnce;
        for (uint8_t i = 0; i < MessagesAtOnce; ++i) N2kCANMsgBuf[i].FreeMessage();
        AddGroupFunctionHandler(&name_);
        AddGroupFunctionHandler(&lists_);
        AddGroupFunctionHandler(&heartbeat_);
        AddGroupFunctionHandler(&product_information_);
        AddGroupFunctionHandler(&configuration_information_);
        AddGroupFunctionHandler(&other_);
    }
    // The library has no destructor that gives its memory back.
    ~Node() {
        delete[] N2kCANMsgBuf;
        delete[] CANSendFrameBuf;
        delete[] Devices[0].PGNSequenceCounters;
        delete[] Devices;
        free(LocalConfigurationInformationData);
    }
    Node(const Node&) = delete;
    Node& operator=(const Node&) = delete;

    // Takes a frame from the bus. Only requests to this device and address
    // claims matter here.
    void receive(const CanFrame& frame) {
        const uint8_t format = static_cast<uint8_t>(frame.id >> 16), destination = static_cast<uint8_t>(frame.id >> 8);
        const bool page_one = frame.id >> 24 & 1;
        if (frame.size > 8 || (destination != 0xff && destination != GetN2kSource())) return;
        if (page_one ? format != 0xED : format != 0xE8 && format != 0xEA && format != 0xEB && format != 0xEC && format != 0xEE) return;
        if (!allowed(format, frame)) return;
        drop_old();
        frame_ = &frame;
        ParseMessages();
        frame_ = nullptr;
    }

    // Call this often, 50 times a second or more, for all that is due.
    void poll() {
        drop_old();
        ParseMessages();
    }

    // Forgets what still waits and claims the address again, after the
    // connection to the bus was lost.
    void restart() {
        if (OpenState != os_Open) return;
        CANSendFrameBufferRead = CANSendFrameBufferWrite;
        refused_ = claimed_ = false;
        Restart();
    }

    // The address on the bus, or NoAddress while there is none. Other devices
    // have 250 ms to object once they see the claim.
    uint8_t address() {
        return OpenState == os_Open && !IsAddressClaimStarted(0) && may_use(GetN2kSource()) ? GetN2kSource() : NoAddress;
    }

    // Sends a message from address(), whatever source it has. Returns false,
    // and sends nothing of it, without an address, for an invalid message, or
    // when the bus does not take the messages from before. Messages that the
    // bus does not take within a second, or before another device takes the
    // address, are lost.
    bool send(const tN2kMsg& message) {
        drop_old();
        if (message.DataLen < 0 || message.DataLen > tN2kMsg::MaxDataLen || message.IsTPMessage() || address() == NoAddress) return false;
        const int frames = message.DataLen <= 8 && !IsFastPacket(message) ? 1 : message.DataLen > 6 ? (message.DataLen - 7) / 7 + 2 : 1;
        const int waiting = (CANSendFrameBufferWrite + MaxCANSendFrames - CANSendFrameBufferRead) % MaxCANSendFrames;
        if (waiting + frames + ReservedFrames >= MaxCANSendFrames) return false;
        return SendMsg(message);
    }

private:
    static constexpr uint8_t MessagesAtOnce = 4;
    static constexpr uint16_t FrameBuffer = 64;
    static constexpr uint32_t StallTime = 1000;
    static constexpr uint32_t ClaimTime = 250;
    static constexpr int ReservedFrames = 8; // for the node itself

    // Keeps out what the library would only ignore, or even misread.
    static bool allowed(uint8_t format, const CanFrame& frame) {
        if (format == 0xED && (frame.data[0] & 0x1f) == 0) {
            // First frame of a group function: request, command, read or write.
            const uint8_t function = frame.data[2];
            return frame.size == 8 && (function == 0 || function == 1 || function == 3 || function == 5);
        }
        if (format == 0xEC && (frame.data[0] == 16 || frame.data[0] == 32)) {
            // Start of a long message. Only "commanded address", 65240, is one.
            return frame.size == 8 && frame.data[5] == 0xD8 && frame.data[6] == 0xFE && frame.data[7] == 0;
        }
        return true;
    }

    // Whether the bus has had the claim of this address for long enough.
    bool may_use(uint8_t address) const {
        return claimed_ && claimed_address_ == address && address <= MaxAddress && N2kHasElapsed(claimed_at_, ClaimTime, N2kMillis());
    }

    // Nobody wants old values later. Call this before anything that may send.
    void drop_old() {
        if (refused_ && N2kHasElapsed(refused_since_, StallTime, N2kMillis())) restart();
    }

    bool CANOpen() override { return true; }
    bool CANSendFrame(unsigned long id, unsigned char size, const unsigned char* data, bool) override {
        CanFrame frame;
        frame.id = static_cast<uint32_t>(id);
        frame.size = size > 8 ? 8 : size;
        memcpy(frame.data, data, frame.size);
        const uint8_t source = static_cast<uint8_t>(id);
        const bool claim = (id >> 16 & 0x1ff) == 0xEE;
        // It may have waited until the address was another one. "true" makes
        // the library forget it.
        if (source != GetN2kSource() || (!claim && !may_use(source))) return true;
        if (!sink_(context_, frame)) {
            if (!refused_) refused_since_ = N2kMillis();
            refused_ = true;
            return false;
        }
        refused_ = false;
        if (claim && (!claimed_ || claimed_address_ != source)) {
            claimed_ = true;
            claimed_address_ = source;
            claimed_at_ = N2kMillis();
        }
        return true;
    }
    bool CANGetFrame(unsigned long& id, unsigned char& size, unsigned char* data) override {
        if (!frame_) return false;
        id = frame_->id;
        size = frame_->size;
        memcpy(data, frame_->data, sizeof(frame_->data));
        frame_ = nullptr;
        return true;
    }

    const FrameSink sink_;
    void* const context_;
    const CanFrame* frame_ = nullptr;
    uint32_t refused_since_ = 0;
    bool refused_ = false; // the sink did not take the last frame
    uint32_t claimed_at_ = 0;
    uint8_t claimed_address_ = NoAddress;
    bool claimed_ = false; // the sink took the claim of claimed_address_
    tProductInformation product_;
    tN2kGroupFunctionHandlerForPGN60928 name_{this};
    tN2kGroupFunctionHandlerForPGN126464 lists_{this};
    tN2kGroupFunctionHandlerForPGN126993 heartbeat_{this};
    tN2kGroupFunctionHandlerForPGN126996 product_information_{this};
    tN2kGroupFunctionHandlerForPGN126998 configuration_information_{this};
    tN2kGroupFunctionHandler other_{this, 0};
};

} // namespace n2k
