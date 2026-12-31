// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>

#include <ubx.hpp>

#include "memory_profile.hpp"
#include "model_store.hpp"
#include "types.hpp"

namespace signalk_mini {

template<typename Real, size_t QueueCapacity = DefaultModelChangeQueueCapacity>
class UbxInput {
public:
    explicit UbxInput(ModelStore<Real, QueueCapacity>& store) : store_(store) {}

    bool feed_octets(const uint8_t* bytes,
                     size_t length,
                     ReceiverId source_id,
                     uint64_t now_us,
                     ship_data_model::SensorSource source = ship_data_model::SensorSource::ubx) {
        if (!bytes) return false;
        if (source_id != stream_) {
            receiver_.reset_stream();
            stream_ = source_id;
        }
        bool any = false;
        while (length) {
            const auto before = store_.model().gnss.fix;
            const typename ModelStore<Real, QueueCapacity>::GnssReport report(store_.model());
            auto updates = ubx::UpdateKind::None;
            do {
                updates = receiver_.accept_octets(bytes++, 1, store_.model(), now_us, source);
                --length;
            } while (length && updates == ubx::UpdateKind::None);
            if (updates == ubx::UpdateKind::None) continue;
            if (!store_.commit_fix(before, source_id, now_us)) {
                store_.model().gnss.fix_accuracy = report.accuracy;
                continue;
            }
            store_.mark_gnss_details(report, source_id, now_us);
            if (ubx::has_update(updates, ubx::UpdateKind::Sky)) mark_sky(source_id, now_us);
            any = true;
        }
        return any;
    }

    bool feed_datagram(const uint8_t* bytes,
                       size_t length,
                       ReceiverId source_id,
                       uint64_t now_us,
                       ship_data_model::SensorSource source = ship_data_model::SensorSource::ubx) {
        return feed_octets(bytes, length, source_id, now_us, source);
    }

    void reset_stream() { receiver_.reset_stream(); }
    void disconnect(ReceiverId id) { if (stream_ == id) reset_stream(); }
    const ubx::Receiver<Real>& receiver() const { return receiver_; }
    ubx::Receiver<Real>& receiver() { return receiver_; }

private:
    void mark(ModelField field, ReceiverId source_id, uint64_t now_us) {
        store_.mark_changed(field, source_id, now_us);
    }

    template<typename T>
    void mark_if_updated(const ship_data_model::Stamped<T>& value,
                         ModelField field,
                         ReceiverId source_id,
                         uint64_t now_us) {
        if (value.valid && value.last_update_us == now_us) mark(field, source_id, now_us);
    }

    void mark_sky(ReceiverId source_id, uint64_t now_us) {
        const auto& sky = store_.model().gnss.sky_view;
        mark_if_updated(sky.satellites_in_view, ModelField::GnssSatellitesInView, source_id, now_us);
        if (sky.last_update_us == now_us && sky.observation_count > 0) {
            mark(ModelField::GnssSatellitePrn0, source_id, now_us);
            mark(ModelField::GnssSatelliteElevationDeg0, source_id, now_us);
            mark(ModelField::GnssSatelliteAzimuthDeg0, source_id, now_us);
            mark(ModelField::GnssSatelliteSnrDb0, source_id, now_us);
        }
    }

    ModelStore<Real, QueueCapacity>& store_;
    ReceiverId stream_;
    ubx::Receiver<Real> receiver_;
};

} // namespace signalk_mini
