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
                     SourceId source_id,
                     uint64_t now_us,
                     ship_data_model::SensorSource source = ship_data_model::SensorSource::ubx) {
        if (!bytes) return false;
        bool any = false;
        while (length) {
            const auto before = store_.model().gnss.fix;
            const auto accuracy = store_.model().gnss.fix_accuracy;
            auto updates = ubx::UpdateKind::None;
            do {
                updates = receiver_.accept_octets(bytes++, 1, store_.model(), now_us, source);
                --length;
            } while (length && updates == ubx::UpdateKind::None);
            if (updates == ubx::UpdateKind::None) continue;
            if (!store_.commit_fix(before, source_id, now_us)) {
                store_.model().gnss.fix_accuracy = accuracy;
                continue;
            }
            mark_changes(updates, source_id, now_us);
            any = true;
        }
        return any;
    }

    bool feed_datagram(const uint8_t* bytes,
                       size_t length,
                       SourceId source_id,
                       uint64_t now_us,
                       ship_data_model::SensorSource source = ship_data_model::SensorSource::ubx) {
        return feed_octets(bytes, length, source_id, now_us, source);
    }

    void reset_stream() { receiver_.reset_stream(); }
    const ubx::Receiver<Real>& receiver() const { return receiver_; }
    ubx::Receiver<Real>& receiver() { return receiver_; }

private:
    void mark(ModelField field, SourceId source_id, uint64_t now_us) {
        store_.mark_changed(field, source_id, now_us);
    }

    template<typename T>
    void mark_if_updated(const ship_data_model::Stamped<T>& value,
                         ModelField field,
                         SourceId source_id,
                         uint64_t now_us) {
        if (value.valid && value.last_update_us == now_us) mark(field, source_id, now_us);
    }

    void mark_fix(SourceId source_id, uint64_t now_us) {
        const auto& accuracy = store_.model().gnss.fix_accuracy;
        mark_if_updated(accuracy.horizontal_accuracy_m, ModelField::GnssFixAccuracyHorizontalM, source_id, now_us);
        mark_if_updated(accuracy.vertical_accuracy_m, ModelField::GnssFixAccuracyVerticalM, source_id, now_us);
        mark_if_updated(accuracy.speed_accuracy_m_s, ModelField::GnssFixAccuracySpeedMs, source_id, now_us);
        mark_if_updated(accuracy.track_accuracy_deg, ModelField::GnssFixAccuracyTrackDeg, source_id, now_us);
        mark_if_updated(accuracy.time_accuracy_s, ModelField::GnssFixAccuracyTimeS, source_id, now_us);
    }

    void mark_dop(SourceId source_id, uint64_t now_us) {
        const auto& dop = store_.model().gnss.dop_active_satellites;
        const auto& accuracy = store_.model().gnss.fix_accuracy;
        mark_if_updated(dop.fix_mode, ModelField::GnssDopActiveFixMode, source_id, now_us);
        mark_if_updated(dop.pdop, ModelField::GnssDopActivePdop, source_id, now_us);
        mark_if_updated(dop.vdop, ModelField::GnssDopActiveVdop, source_id, now_us);
        mark_if_updated(accuracy.pdop, ModelField::GnssFixAccuracyPdop, source_id, now_us);
        mark_if_updated(accuracy.vdop, ModelField::GnssFixAccuracyVdop, source_id, now_us);
    }

    void mark_sky(SourceId source_id, uint64_t now_us) {
        const auto& sky = store_.model().gnss.sky_view;
        mark_if_updated(sky.satellites_in_view, ModelField::GnssSatellitesInView, source_id, now_us);
        if (sky.last_update_us == now_us && sky.observation_count > 0) {
            mark(ModelField::GnssSatellitePrn0, source_id, now_us);
            mark(ModelField::GnssSatelliteElevationDeg0, source_id, now_us);
            mark(ModelField::GnssSatelliteAzimuthDeg0, source_id, now_us);
            mark(ModelField::GnssSatelliteSnrDb0, source_id, now_us);
        }
    }

    void mark_changes(ubx::UpdateKind updates, SourceId source_id, uint64_t now_us) {
        if (ubx::has_update(updates, ubx::UpdateKind::Fix)) mark_fix(source_id, now_us);
        if (ubx::has_update(updates, ubx::UpdateKind::Dop)) mark_dop(source_id, now_us);
        if (ubx::has_update(updates, ubx::UpdateKind::Sky)) mark_sky(source_id, now_us);
    }

    ModelStore<Real, QueueCapacity>& store_;
    ubx::Receiver<Real> receiver_;
};

} // namespace signalk_mini
