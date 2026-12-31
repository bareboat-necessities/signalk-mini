// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <seatalk.hpp>

#include "memory_profile.hpp"
#include "model_store.hpp"
#include "seatalk_change_mapper.hpp"
#include "types.hpp"

namespace signalk_mini {

template<typename Real, size_t QueueCapacity = DefaultModelChangeQueueCapacity>
class SeaTalkInput {
public:
    explicit SeaTalkInput(ModelStore<Real, QueueCapacity>& store) : store_(store) { receiver_.require_coordinate_pairs(); }

    void set_stream_gap_timeout_us(uint64_t timeout_us) { stream_gap_timeout_us_ = timeout_us; }
    void reset_stream() { receiver_.reset_stream(); }

    bool feed_datagram(const uint8_t* bytes,
                       size_t length,
                       ReceiverId source_id,
                       uint64_t now_us,
                       ship_data_model::SensorSource source = ship_data_model::SensorSource::serial) {
        const uint32_t before = receiver_.decoded_count();
        if (!receiver_.accept_datagram(bytes, length, store_.model(), now_us, source)) return false;
        mark_changed_if_decoded(before, source_id, now_us);
        return receiver_.decoded_count() != before;
    }

    bool feed_octets(const uint8_t* bytes,
                     size_t length,
                     ReceiverId source_id,
                     uint64_t now_us,
                     ship_data_model::SensorSource source = ship_data_model::SensorSource::serial) {
        if (source_id != stream_) {
            reset_stream();
            stream_ = source_id;
        }
        reset_stream_after_gap(now_us);
        last_stream_octets_us_ = now_us;

        if (!bytes) return false;
        const uint32_t start = receiver_.decoded_count();
        for (size_t i = 0; i < length; ++i) {
            const auto before = receiver_.decoded_count();
            if (!receiver_.accept_octet(bytes[i], store_.model(), now_us, source)) return false;
            mark_changed_if_decoded(before, source_id, now_us);
        }
        return receiver_.decoded_count() != start;
    }

    const seatalk::SeaTalkReceiver<Real>& receiver() const { return receiver_; }

private:
    void reset_stream_after_gap(uint64_t now_us) {
        if (stream_gap_timeout_us_ == 0 || last_stream_octets_us_ == 0) return;
        if (now_us >= last_stream_octets_us_ && now_us - last_stream_octets_us_ > stream_gap_timeout_us_) receiver_.reset_stream();
    }

    void mark_changed_if_decoded(uint32_t before, ReceiverId source_id, uint64_t now_us) {
        if (receiver_.decoded_count() == before) return;
        mark_seatalk_changes(store_, receiver_.last_decoded(), source_id, now_us);
    }

    ModelStore<Real, QueueCapacity>& store_;
    seatalk::SeaTalkReceiver<Real> receiver_;
    ReceiverId stream_;
    uint64_t last_stream_octets_us_ = 0;
    uint64_t stream_gap_timeout_us_ = 500000;
};

} // namespace signalk_mini
