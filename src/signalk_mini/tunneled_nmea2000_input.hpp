// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <memory>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <utility>
#include <vector>

#include <n2k/can_frames.hpp>
#include <n2k/gateway_formats.hpp>
#include <n2k/receiver.hpp>
#include <nmea0183_connector.hpp>

#include "config.hpp"
#include "model_store.hpp"
#include "nmea2000_input.hpp"
#include "types.hpp"

namespace signalk_mini {

// Multiplexers put NMEA 2000 messages between the NMEA 0183 sentences that they
// send, as $PCDIN or $MXPGN. Every device on the bus behind each sender of such
// sentences is a receiver of its own, as for an NMEA 2000 connector.
template<typename Real>
class TunneledNmea2000Input {
public:
    explicit TunneledNmea2000Input(ModelStore<Real>& store) : store_(store) {}

    // The start of the $PCDIN or $MXPGN sentence of a line, or null.
    static const char* find(const char* line) {
        // A tag block, which has no "$" or "!", may come first.
        const char* sentence = line ? strpbrk(line, "$!") : nullptr;
        return sentence && (strncmp(sentence, "$PCDIN,", 7) == 0 || strncmp(sentence, "$MXPGN,", 7) == 0) ? sentence : nullptr;
    }

    const n2k::Receiver::Counters& counters() const { return counters_; }

    // Takes what find() returned. Returns whether the model has new values.
    bool feed(const char* sentence, ReceiverId sender, uint64_t now, bool validate_checksum) {
        size_t size = strcspn(sentence, "*\r\n");
        if (validate_checksum && !checksum_matches(sentence, size)) return invalid(sender, now);
        while (sentence[size - 1] == ' ') --size;

        if (sentence[1] == 'P') {
            uint8_t buffer[n2k::MaxMessageSize];
            n2k::Message message;
            if (!n2k::parse_pcdin(sentence, size, buffer, message)) return invalid(sender, now);
            ++counters_.messages;
            return stream(sender).input.feed(message, sender.source, now);
        }
        n2k::CanFrame frame;
        bool to_bus = false;
        if (!n2k::parse_mxpgn(sentence, size, frame, to_bus)) return invalid(sender, now);
        if (to_bus) return false; // a request to send, without a source
        Stream& from = stream(sender);
        if (!from.frames) from.frames.reset(new n2k::FrameAssembler);
        bool changed = false;
        from.frames->feed(frame, [&](const n2k::Message& message) {
            ++counters_.messages;
            if (from.input.feed(message, sender.source, now)) changed = true;
        });
        return changed;
    }

    void disconnect(ReceiverId sender, uint64_t now) {
        for (auto& known : streams_) {
            if (!(known->sender == sender)) continue;
            known->input.disconnect(sender.source, now);
            std::swap(known, streams_.back());
            streams_.pop_back();
            return;
        }
    }

private:
    struct Stream {
        Stream(ModelStore<Real>& store, ReceiverId id) : sender(id), input(store, tunneled_peer(id.peer, 0)) {}
        ReceiverId sender;
        Nmea2000Input<Real> input;
        std::unique_ptr<n2k::FrameAssembler> frames; // takes 7 KB, only for $MXPGN
    };

    Stream& stream(ReceiverId sender) {
        for (auto& known : streams_) if (known->sender == sender) return *known;
        streams_.push_back(std::unique_ptr<Stream>(new Stream(store_, sender)));
        return *streams_.back();
    }

    static bool checksum_matches(const char* sentence, size_t size) {
        uint8_t supplied = 0;
        return sentence[size] == '*' && sentence[size + 1] && sentence[size + 2] &&
               nmea0183_connector::parse_checksum_hex(sentence + size + 1, supplied) &&
               nmea0183_connector::nmea_checksum_range(sentence + 1, sentence + size) == supplied;
    }

    bool invalid(ReceiverId sender, uint64_t now) {
        ++counters_.errors;
        if (store_.navigation()) store_.navigation()->error(sender, now);
        return false;
    }

    ModelStore<Real>& store_;
    n2k::Receiver::Counters counters_;
    std::vector<std::unique_ptr<Stream>> streams_;
};

} // namespace signalk_mini
