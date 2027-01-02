// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <ship_data_model.hpp>
#include "memory_profile.hpp"
#include "types.hpp"
#include "signalk_paths.hpp"
#include "units.hpp"
#include "fix_history.hpp"
#include "navigation.hpp"
#include "signalk_instances.hpp"

namespace signalk_mini {

inline uint32_t model_change_timestamp_ms(uint64_t now_us) {
    return static_cast<uint32_t>(now_us / 1000ULL);
}

struct ModelChange {
    ModelField field = ModelField::None;
    SourceId source_id = 0;
    bool fix_lost : 1;
    bool ais_position : 1;
    bool unavailable : 1;
    uint32_t timestamp_ms = 0;
    uint32_t sequence = 0;
    ModelChange() : fix_lost(false), ais_position(false), unavailable(false) {}
    ModelChange(ModelField field_, SourceId id, uint32_t ms, uint32_t seq)
        : field(field_), source_id(id), fix_lost(false), ais_position(false), unavailable(false), timestamp_ms(ms), sequence(seq) {}
};

template<size_t Capacity>
class ModelChangeQueue {
public:
    static_assert(Capacity > 0, "ModelChangeQueue capacity must be greater than zero");
    static_assert(Capacity <= MaxSupportedModelChangeQueueCapacity, "ModelChangeQueue capacity exceeds compact index range");

    bool push(const ModelChange& change, uint16_t slot = UINT16_MAX, uint64_t peer = 0) {
        if (coalesce(change, slot, peer)) return true;

        if (count_ == Capacity) {
            tail_ = advance(tail_);
            --count_;
            ++dropped_count_;
        }
        items_[head_] = change;
        slots_[head_] = slot;
        peers_[head_] = peer;
        head_ = advance(head_);
        ++count_;
        ++enqueued_count_;
        if (count_ > high_watermark_) high_watermark_ = count_;
        return true;
    }

    bool pop(ModelChange& change, uint16_t* slot = nullptr, uint64_t* peer = nullptr) {
        if (count_ == 0) return false;
        change = items_[tail_];
        if (slot) *slot = slots_[tail_];
        if (peer) *peer = peers_[tail_];
        tail_ = advance(tail_);
        --count_;
        return true;
    }

    // Compact in ring order so another receiver's pending changes keep
    // their original timestamps and sequence.
    void disconnect(ReceiverId id) {
        uint16_t keep = 0, next = tail_;
        for (uint16_t i = 0, pos = tail_; i < count_; ++i, pos = advance(pos)) {
            if (items_[pos].source_id == id.source && peers_[pos] == id.peer &&
                items_[pos].field != ModelField::AisTargetsObject) continue;
            items_[next] = items_[pos];
            slots_[next] = slots_[pos];
            peers_[next] = peers_[pos];
            next = advance(next);
            ++keep;
        }
        count_ = keep;
        head_ = next;
    }

    size_t size() const { return count_; }
    size_t capacity() const { return Capacity; }
    size_t high_watermark() const { return high_watermark_; }
    bool empty() const { return count_ == 0; }
    uint64_t dropped_count() const { return dropped_count_; }
    uint64_t enqueued_count() const { return enqueued_count_; }
    uint64_t coalesced_count() const { return coalesced_count_; }

private:
    static uint16_t advance(uint16_t value) {
        const uint16_t next = static_cast<uint16_t>(value + 1u);
        return next == Capacity ? 0 : next;
    }

    bool coalesce(const ModelChange& change, uint16_t slot, uint64_t peer) {
        for (uint16_t offset = 0; offset < count_; ++offset) {
            const uint16_t reverse_offset = static_cast<uint16_t>(count_ - 1u - offset);
            const uint16_t index = static_cast<uint16_t>((tail_ + reverse_offset) % Capacity);
            ModelChange& existing = items_[index];
            if (existing.field == change.field && existing.source_id == change.source_id && slots_[index] == slot && peers_[index] == peer) {
                existing.unavailable = change.unavailable;
                existing.fix_lost = change.fix_lost;
                existing.ais_position |= change.ais_position;
                existing.timestamp_ms = change.timestamp_ms;
                existing.sequence = change.sequence;
                ++coalesced_count_;
                return true;
            }
        }
        return false;
    }

    ModelChange items_[Capacity]{};
    uint16_t slots_[Capacity]{};
    uint64_t peers_[Capacity]{};
    uint16_t head_ = 0;
    uint16_t tail_ = 0;
    uint16_t count_ = 0;
    uint16_t high_watermark_ = 0;
    uint64_t dropped_count_ = 0;
    uint64_t enqueued_count_ = 0;
    uint64_t coalesced_count_ = 0;
};

// Per-source values for Signal K paths reported by more than one source.
// The typed model keeps one value per field (the latest from any source);
// this bounded table keeps each source's latest value for multi-source paths
// so they can be published as Signal K `values`. Entries are keyed by the
// static Signal K path string, so fields that map to the same path share them.
enum class SourceValueKind : uint8_t { Empty, Number, Bool, Position };

struct SourceValueEntry {
    uint64_t last_update_us = 0;
    double a = 0.0; // number, bool (0/1) or latitude
    double b = 0.0; // longitude
    const char* path = nullptr;
    SourceId source_id = 0;
    SourceValueKind kind = SourceValueKind::Empty;
    uint64_t peer = 0;
};

template<size_t Capacity>
class SourceValueTable {
public:
    // Inserts or replaces (path, source); evicts the oldest entry when full.
    void record(const SourceValueEntry& entry) {
        SourceValueEntry* slot = nullptr;
        for (SourceValueEntry& existing : entries_) {
            if (existing.kind != SourceValueKind::Empty && existing.path == entry.path && existing.source_id == entry.source_id && existing.peer == entry.peer) {
                slot = &existing;
                break;
            }
        }
        if (!slot) {
            for (SourceValueEntry& existing : entries_) {
                if (existing.kind == SourceValueKind::Empty) {
                    slot = &existing;
                    break;
                }
            }
        }
        if (!slot) {
            slot = &entries_[0];
            for (SourceValueEntry& existing : entries_) {
                if (existing.last_update_us < slot->last_update_us) slot = &existing;
            }
            ++evicted_count_;
        }
        *slot = entry;
    }

    const SourceValueEntry* find(const char* path, SourceId source_id, uint64_t peer = 0) const {
        for (const SourceValueEntry& entry : entries_) {
            if (entry.kind != SourceValueKind::Empty && entry.path == path && entry.source_id == source_id && entry.peer == peer) return &entry;
        }
        return nullptr;
    }

    void remove(ReceiverId id, const char* path = nullptr) {
        for (auto& entry : entries_)
            if (entry.source_id == id.source && entry.peer == id.peer && (!path || entry.path == path)) entry = {};
    }

    void remove_positions(ReceiverId id) {
        for (auto& entry : entries_)
            if (entry.kind == SourceValueKind::Position && entry.source_id == id.source && entry.peer == id.peer) entry = {};
    }

    size_t count_for(const char* path) const {
        size_t count = 0;
        for (const SourceValueEntry& entry : entries_) {
            if (entry.kind != SourceValueKind::Empty && entry.path == path) ++count;
        }
        return count;
    }

    template<typename Callback>
    void for_each_for(const char* path, Callback callback) const {
        for (const SourceValueEntry& entry : entries_) {
            if (entry.kind != SourceValueKind::Empty && entry.path == path) callback(entry);
        }
    }

    template<typename Callback>
    void for_each_peer(SourceId source, Callback callback) const {
        for (size_t i = 0; i < Capacity; ++i) {
            const auto& entry = entries_[i];
            if (entry.source_id != source || !entry.peer) continue;
            size_t j = 0;
            while (j < i && (entries_[j].source_id != source || entries_[j].peer != entry.peer)) ++j;
            if (j == i) callback(entry.peer);
        }
    }

    uint64_t evicted_count() const { return evicted_count_; }

private:
    SourceValueEntry entries_[Capacity]{};
    uint64_t evicted_count_ = 0;
};

// Notified on every mark_changed, after the model value has been written and
// before the change is queued.
struct IModelMarkObserver {
    virtual ~IModelMarkObserver() = default;
    virtual void on_receiver_marked(ModelField field, ReceiverId id, ReceiverId previous, bool had, uint64_t now) {
        on_model_marked(field, id.source, previous.source, had, now);
    }
    virtual void on_model_marked(ModelField field, SourceId source_id, SourceId previous_source_id,
                                 bool had_value, uint64_t now_us) = 0;
};

template<typename Real, size_t QueueCapacity = DefaultModelChangeQueueCapacity>
class ModelStore {
public:
    using Model = ship_data_model::DataModel<Real>;
    static constexpr size_t FieldCount = static_cast<size_t>(ModelField::Count);
    static constexpr size_t PresenceBytes = (FieldCount + 7u) / 8u;

    void receive_only(SourceId id) { remote_[id / 8] |= 1u << (id % 8); }
    bool remote(SourceId id) const { return (remote_[id / 8] & (1u << (id % 8))) != 0; }
    void set_navigation(NavigationState<Real>* state) { navigation_ = state; }
    NavigationState<Real>* navigation() { return navigation_; }
    void source_overflow() { history_.source_overflow(); }
    const FixHistory& fix_history() const { return history_; }
    NavigationSnapshot snapshot(uint64_t now_us) {
        auto frame = navigation_ ? navigation_->snapshot(now_us, dropped_change_count()) : NavigationSnapshot{};
        frame.source_overflows += history_.overflows();
        return frame;
    }
    Model& model() { return model_; }
    const Model& model() const { return model_; }
    ModelChangeQueue<QueueCapacity>& changes() { return changes_; }
    const ModelChangeQueue<QueueCapacity>& changes() const { return changes_; }
    uint32_t sequence() const { return sequence_; }
    uint64_t marked_change_count() const { return marked_change_count_; }
    uint64_t enqueued_change_count() const { return changes_.enqueued_count(); }
    uint64_t coalesced_change_count() const { return changes_.coalesced_count(); }
    uint64_t dropped_change_count() const { return changes_.dropped_count(); }
    SourceId source_id_for(ModelField field) const {
        const size_t index = static_cast<size_t>(field);
        return index < FieldCount ? latest_source_id_[index] : 0;
    }
    ReceiverId receiver_for(ModelField field) const {
        const size_t i = static_cast<size_t>(field);
        return {source_id_for(field), i < FieldCount ? latest_peer_[i] : 0};
    }
    void disconnect(ReceiverId id, uint64_t now) {
        history_.disconnect(id);
        changes_.disconnect(id);
        source_values_.remove(id);
        for (size_t i = 1; i < FieldCount; ++i) {
            const auto field = static_cast<ModelField>(i);
            if (field == ModelField::AisTargetsObject || !has_value(field) || receiver_for(field) != id) continue;
            disconnected_[i / 8] |= 1u << (i % 8);
            restore_instrument(field);
        }
        release_instances(id);
        if (navigation_) navigation_->release(id, now);
    }
    bool disconnected(ModelField field) const {
        const auto i = static_cast<size_t>(field);
        return i < FieldCount && (disconnected_[i / 8] & (1u << (i % 8)));
    }
    bool has_value(ModelField field) const {
        const size_t index = static_cast<size_t>(field);
        return index < FieldCount && (present_bits_[index >> 3u] & static_cast<uint8_t>(1u << (index & 7u))) != 0;
    }
    size_t pending_change_count() const { return changes_.size(); }
    size_t change_queue_capacity() const { return changes_.capacity(); }
    size_t change_queue_high_watermark() const { return changes_.high_watermark(); }
    uint64_t autopilot_state_last_update_us() const { return autopilot_state_last_update_us_; }
    ReceiverId autopilot_state_receiver() const { return autopilot_state_receiver_; }

    void record_current(ModelField field, ReceiverId id) {
        const size_t field_index = static_cast<size_t>(field);
        if (field_index < FieldCount) {
            disconnected_[field_index / 8] &= ~(1u << (field_index % 8));
            latest_source_id_[field_index] = id.source;
            latest_peer_[field_index] = id.peer;
            present_bits_[field_index >> 3u] |= static_cast<uint8_t>(1u << (field_index & 7u));
        }
    }

    using SourceValues = SourceValueTable<DefaultSourceValueCapacity>;
    SourceValues& source_values() { return source_values_; }
    const SourceValues& source_values() const { return source_values_; }
    // Enumerate peer keys in both current fields and the bounded per-path
    // cache, without allocating another registry for the REST writer.
    template<typename Callback>
    void for_each_peer(SourceId source, Callback callback) const {
        auto current = [&](size_t i) {
            return latest_source_id_[i] == source && latest_peer_[i] && !disconnected(static_cast<ModelField>(i));
        };
        for (size_t i = 1; i < FieldCount; ++i) {
            if (!current(i)) continue;
            size_t j = 1;
            while (j < i && !(current(j) && latest_peer_[j] == latest_peer_[i])) ++j;
            if (j == i) callback(latest_peer_[i]);
        }
        source_values_.for_each_peer(source, [&](uint64_t peer) {
            for (size_t i = 1; i < FieldCount; ++i) if (current(i) && latest_peer_[i] == peer) return;
            callback(peer);
        });
        for (const InstanceOrigin& entry : instance_origins_) {
            const ReceiverId origin = entry.id;
            if (!entry.used || origin.source != source || !origin.peer) continue;
            bool listed = false;
            for (size_t i = 1; i < FieldCount && !listed; ++i) listed = current(i) && latest_peer_[i] == origin.peer;
            source_values_.for_each_peer(source, [&](uint64_t peer) { listed = listed || peer == origin.peer; });
            if (!listed) callback(origin.peer);
        }
    }

    void set_mark_observer(IModelMarkObserver* observer) { mark_observer_ = observer; }

    // A batch can contain multiple devices reporting at the same monotonic
    // time. Only revisions changed by this report belong to its receiver.
    struct GnssReport {
        ship_data_model::GnssFixAccuracyData<Real> accuracy;
        uint8_t mode, pdop, vdop, hdop;
        explicit GnssReport(const Model& model)
            : accuracy(model.gnss.fix_accuracy),
              mode(model.gnss.dop_active_satellites.fix_mode.revision),
              pdop(model.gnss.dop_active_satellites.pdop.revision),
              vdop(model.gnss.dop_active_satellites.vdop.revision),
              hdop(model.gnss.dop_active_satellites.hdop.revision) {}
    };

    void mark_gnss_details(const GnssReport& before, ReceiverId id, uint64_t now) {
        const auto& a = model_.gnss.fix_accuracy;
        const auto& d = model_.gnss.dop_active_satellites;
        auto changed = [&](const auto& stamp, uint8_t revision, ModelField field) {
            if (stamp.valid && stamp.revision != revision) mark_changed(field, id, now);
        };
        changed(a.horizontal_accuracy_m, before.accuracy.horizontal_accuracy_m.revision, ModelField::GnssFixAccuracyHorizontalM);
        changed(a.vertical_accuracy_m, before.accuracy.vertical_accuracy_m.revision, ModelField::GnssFixAccuracyVerticalM);
        changed(a.speed_accuracy_m_s, before.accuracy.speed_accuracy_m_s.revision, ModelField::GnssFixAccuracySpeedMs);
        changed(a.track_accuracy_deg, before.accuracy.track_accuracy_deg.revision, ModelField::GnssFixAccuracyTrackDeg);
        changed(a.time_accuracy_s, before.accuracy.time_accuracy_s.revision, ModelField::GnssFixAccuracyTimeS);
        changed(a.pdop, before.accuracy.pdop.revision, ModelField::GnssFixAccuracyPdop);
        changed(a.vdop, before.accuracy.vdop.revision, ModelField::GnssFixAccuracyVdop);
        changed(d.fix_mode, before.mode, ModelField::GnssDopActiveFixMode);
        changed(d.pdop, before.pdop, ModelField::GnssDopActivePdop);
        changed(d.vdop, before.vdop, ModelField::GnssDopActiveVdop);
    }

    // Call only for a completed sky report. Missing observations are not
    // writes, even when the previous report arrived in this same batch.
    void mark_sky(ReceiverId id, uint64_t now) {
        const auto& sky = model_.gnss.sky_view;
        mark_changed(ModelField::GnssSatellitesInView, id, now);
        if (!sky.observation_count) return;
        const auto& first = sky.observations[0];
        if (first.satellite_id_valid) mark_changed(ModelField::GnssSatellitePrn0, id, now);
        if (first.elevation_valid) mark_changed(ModelField::GnssSatelliteElevationDeg0, id, now);
        if (first.azimuth_valid) mark_changed(ModelField::GnssSatelliteAzimuthDeg0, id, now);
        if (first.cn0_valid) mark_changed(ModelField::GnssSatelliteSnrDb0, id, now);
    }

    using Fix = ship_data_model::GnssData<Real>;
    bool commit_fix(const Fix& before, ReceiverId id, uint64_t now, bool standalone = false) {
        auto& fix = model_.gnss.fix;
        const bool loss = fix.fix_valid.revision != before.fix_valid.revision && !fix.fix_valid.value;
        const bool position = fix.fix_lat_deg.revision != before.fix_lat_deg.revision;
        bool resolves_position = false;
        if (!history_.accept(fix, before, id, now, resolves_position)) {
            fix = before;
            return false;
        }
        if (loss) source_values_.remove_positions(id);
        const bool other = receiver_for(ModelField::GnssFixLatDeg) != id;
        if (resolves_position) {
            if (navigation_) navigation_->resolve_position_utc(id, fix.utc_us.value);
            if (!other && before.fix_lat_deg.valid) fix.position_utc_us = fix.utc_us;
        }
        if (loss && before.fix_lat_deg.valid && other) {
            if (navigation_) navigation_->invalidate(id, Quantity::Position, now);
            if (!remote(id.source)) {
                ModelChange lost{ModelField::GnssFixLatDeg, id.source, model_change_timestamp_ms(now), ++sequence_};
                lost.fix_lost = true;
                changes_.push(lost, UINT16_MAX, id.peer);
            }
            fix = before;
            lose_motion(id, now, true);
            return false;
        }
        if (position && fix.fix_lat_deg.revision == before.fix_lat_deg.revision &&
            (other || !before.fix_lat_deg.valid)) {
            // Complementary fields belong to this receiver even when another
            // source currently owns the typed model's position and date.
            fix.position_utc_us = before.position_utc_us;
            fix.utc_us = before.utc_us;
            fix.date_day = before.date_day;
            fix.date_month = before.date_month;
            fix.date_year = before.date_year;
            fix.timestamp_s = before.timestamp_s;
            fix.fix_alt_hae_m = before.fix_alt_hae_m;
            fix.fix_alt_msl_m = before.fix_alt_msl_m;
        }
        auto changed = [&](const auto& value, const auto& old, ModelField field) {
            if (value.revision != old.revision || value.valid != old.valid) mark_changed(field, id, now, standalone);
        };
        changed(fix.fix_lat_deg, before.fix_lat_deg, ModelField::GnssFixLatDeg);
        changed(fix.fix_lon_deg, before.fix_lon_deg, ModelField::GnssFixLonDeg);
        if (loss) {
            lose_motion(id, now, true);
        } else {
            changed(fix.speed_kn, before.speed_kn, ModelField::GnssSpeedKn);
            changed(fix.track_deg, before.track_deg, ModelField::GnssTrackDeg);
        }
        changed(fix.track_magnetic_deg, before.track_magnetic_deg, ModelField::GnssTrackMagneticDeg);
        changed(fix.gnss_system, before.gnss_system, ModelField::GnssSystemType);
        changed(fix.integrity, before.integrity, ModelField::GnssIntegrityState);
        changed(fix.vertical_speed_m_s, before.vertical_speed_m_s, ModelField::GnssVerticalSpeedMs);
        changed(fix.timestamp_s, before.timestamp_s, ModelField::GnssTimestampS);
        changed(fix.date_day, before.date_day, ModelField::GnssDateDay);
        changed(fix.date_month, before.date_month, ModelField::GnssDateMonth);
        changed(fix.date_year, before.date_year, ModelField::GnssDateYear);
        changed(fix.fix_quality, before.fix_quality, ModelField::GnssFixQuality);
        changed(fix.fix_type, before.fix_type, ModelField::GnssFixType);
        changed(fix.fix_valid, before.fix_valid, ModelField::GnssFixValid);
        changed(fix.fix_alt_msl_m, before.fix_alt_msl_m, ModelField::GnssFixAltitudeMslM);
        changed(fix.fix_alt_hae_m, before.fix_alt_hae_m, ModelField::GnssFixAltitudeHaeM);
        changed(fix.geoidal_separation_m, before.geoidal_separation_m, ModelField::GnssGeoidalSeparationM);
        changed(fix.satellites_used, before.satellites_used, ModelField::GnssSatellitesUsed);
        changed(fix.hdop, before.hdop, ModelField::GnssHdop);
        changed(fix.declination_deg, before.declination_deg, ModelField::GnssDeclinationDeg);
        changed(fix.dgps_age_s, before.dgps_age_s, ModelField::GnssDgpsAgeS);
        changed(fix.dgps_station_id, before.dgps_station_id, ModelField::GnssDgpsStationId);
        return true;
    }

    void lose_motion(ReceiverId id, uint64_t now, bool fix_loss = false) {
        if (remote(id.source) || (fix_loss && navigation_ && navigation_->independent_motion(id))) return;
        // A void VTG at startup has nothing to withdraw. A fix loss already
        // emits its own event and clears dependent measurements in selection.
        auto withdraw = [&](ModelField field, Quantity q, const auto& stamp) {
            const bool current = stamp.valid && has_value(field) && receiver_for(field) == id;
            const bool cached = source_values_.find(instrument_path(field), id.source, id.peer);
            if (!fix_loss && navigation_ && navigation_->latest(id, q).valid)
                navigation_->invalidate(id, q, now);
            if (current || cached) unavailable(field, id, now);
        };
        withdraw(ModelField::GnssSpeedKn, Quantity::SpeedOverGroundKn, model_.gnss.fix.speed_kn);
        withdraw(ModelField::GnssTrackDeg, Quantity::CourseTrueDeg, model_.gnss.fix.track_deg);
    }

    // Keep the previous instrument available for REST even without optional
    // navigation selection. The publisher must still send the losing peer's null.
    void instrument(ModelField field, Quantity q, ship_data_model::Stamped<Real>& stamp,
                    ReceiverId id, uint64_t now, bool lost) {
        const char* path = instrument_path(field);
        const double scale = q == Quantity::ApparentWindKn || q == Quantity::TrueWindKn
                           ? knots_to_mps(1.0) : deg_to_rad(1.0);
        if (!lost) {
            source_values_.record({now, stamp.value * scale, 0, path, id.source, SourceValueKind::Number, id.peer});
            mark_changed(field, id, now);
            return;
        }
        if (navigation_) navigation_->invalidate(id, q, now);
        unavailable(field, id, now);
    }
    void restore_instrument(ModelField field) {
        ship_data_model::Stamped<Real>* stamp = nullptr;
        switch (field) {
        case ModelField::GnssSpeedKn: stamp = &model_.gnss.fix.speed_kn; break;
        case ModelField::GnssTrackDeg: stamp = &model_.gnss.fix.track_deg; break;
        case ModelField::WindApparentDirectionDeg: stamp = &model_.wind.apparent.direction_deg; break;
        case ModelField::WindApparentSpeedKn: stamp = &model_.wind.apparent.speed_kn; break;
        case ModelField::WindTrueAngleDeg: stamp = &model_.wind.true_angle_deg; break;
        case ModelField::WindTrueSpeedKn: stamp = &model_.wind.truewind.speed_kn; break;
        case ModelField::ImuRateOfTurnDegS: stamp = &model_.ins.imu.heading_rate_lowpass_deg_s; break;
        default: return;
        }
        stamp->valid = false;
        const double scale = field == ModelField::GnssSpeedKn || field == ModelField::WindApparentSpeedKn ||
                             field == ModelField::WindTrueSpeedKn
                           ? knots_to_mps(1.0) : deg_to_rad(1.0);
        source_values_.for_each_for(instrument_path(field), [&](const SourceValueEntry& entry) {
            if (!stamp->valid || entry.last_update_us > stamp->last_update_us) {
                stamp->set(static_cast<Real>(entry.a / scale), entry.last_update_us);
                record_current(field, {entry.source_id, entry.peer});
            }
        });
    }
    static const char* instrument_path(ModelField field) {
        using namespace signalk_path;
        switch (field) {
        case ModelField::GnssSpeedKn: return NavigationSpeedOverGround;
        case ModelField::GnssTrackDeg: return NavigationCourseOverGroundTrue;
        case ModelField::WindApparentDirectionDeg: return EnvironmentWindAngleApparent;
        case ModelField::WindApparentSpeedKn: return EnvironmentWindSpeedApparent;
        case ModelField::WindTrueAngleDeg: return EnvironmentWindAngleTrueWater;
        case ModelField::WindTrueSpeedKn: return EnvironmentWindSpeedTrue;
        case ModelField::ImuRateOfTurnDegS: return NavigationRateOfTurn;
        case ModelField::RouteActiveName: return NavigationCourseGreatCircleActiveRouteName;
        case ModelField::RouteWaypointFromId: return NavigationCourseGreatCirclePreviousPointId;
        case ModelField::RouteWaypointToId: return NavigationCourseGreatCircleNextPointId;
        default: return nullptr;
        }
    }

    // `id` says that there is no value any more; clients get null. Only for the
    // fields with an instrument_path().
    void mark_withdrawn(ModelField field, ReceiverId id, uint64_t now) {
        if (!remote(id.source) && instrument_path(field)) unavailable(field, id, now);
    }

    void mark_changed(ModelField field, ReceiverId id, uint64_t now_us, bool standalone = false) {
        const SourceId source_id = id.source;
        ++marked_change_count_;
        if (navigation_) navigation_->record(field, id, now_us, model_, standalone);
        if (remote(source_id)) {
            record_current(field, id);
            return;
        }
        if (field == ModelField::GnssSpeedKn || field == ModelField::GnssTrackDeg) {
            const auto& fix = model_.gnss.fix;
            const bool speed = field == ModelField::GnssSpeedKn;
            const auto& stamp = speed ? fix.speed_kn : fix.track_deg;
            if (stamp.valid)
                source_values_.record({now_us, speed ? knots_to_mps(double(stamp.value)) : deg_to_rad(double(stamp.value)),
                                       0, instrument_path(field), id.source, SourceValueKind::Number, id.peer});
        }
        if (mark_observer_) {
            const size_t index = static_cast<size_t>(field);
            const bool had_value = has_value(field);
            const SourceId previous = index < FieldCount ? latest_source_id_[index] : 0;
            mark_observer_->on_receiver_marked(field, id, {previous, receiver_for(field).peer}, had_value, now_us);
        }
        record_current(field, id);
        if (field == ModelField::AutopilotMode || field == ModelField::AutopilotEnabled) {
            autopilot_state_last_update_us_ = now_us;
            autopilot_state_receiver_ = id;
        }
        ModelChange change{field, source_id, model_change_timestamp_ms(now_us), ++sequence_};
        uint16_t slot = UINT16_MAX;
        if (field == ModelField::AisTargetsObject && model_.ais.targets.last_slot >= 0)
            slot = static_cast<uint16_t>(model_.ais.targets.last_slot);
        if (field == ModelField::GnssFixLatDeg || field == ModelField::GnssFixLonDeg ||
            field == ModelField::GnssFixValid || field == ModelField::GnssFixAltitudeHaeM)
            change.fix_lost = model_.gnss.fix.fix_valid.valid && !model_.gnss.fix.fix_valid.value;
        if (slot < model_.ais.targets.slots())
            change.ais_position = model_.ais.targets.targets[slot].last_position_update_us == now_us;
        changes_.push(change, slot, id.peer);
    }

    // Reports the values of one instance record that were set since the last
    // call. A decoder calls touch() on the table, sets values, then this:
    //   auto& banks = store.model().batteries.banks;
    //   if (auto* battery = banks.touch(instance)) {
    //       battery->voltage_v.set(volts, now);
    //       store.mark_instance(ModelField::ElectricalBatteries, banks.slot(*battery), id, now);
    //   }
    // Values of a receive-only source stay in the model and are not published.
    void mark_instance(ModelField field, size_t slot, ReceiverId id, uint64_t now_us) {
        const auto record = instance_table(model_, field).at(slot);
        if (!record) return;
        using State = ship_data_model::InstanceState;
        bool changed = false, any_valid = false;
        record.for_each_state([&](State& value) {
            if (!value.fresh) return;
            changed = true;
            value.origin = 0; // replaced: its receiver may now be free for another
        });
        const uint8_t origin = changed ? instance_origin(id) : 0;
        changed = origin != 0;
        record.for_each_state([&](State& value) {
            if (value.fresh && !origin) value.clear();
            if (value.fresh) {
                value.fresh = false;
                value.pending = !remote(id.source);
                value.origin = origin;
            }
            any_valid = any_valid || value.valid;
        });
        if (!any_valid) record.reset();
        if (!changed) return;
        ++marked_change_count_;
        if (remote(id.source)) return;
        changes_.push(ModelChange{field, id.source, model_change_timestamp_ms(now_us), ++sequence_},
                      static_cast<uint16_t>(slot), id.peer);
    }

    // Receiver of an instance value; `origin` is InstanceValue::origin.
    ReceiverId instance_receiver(uint8_t origin) const {
        return origin && origin <= InstanceOriginCapacity ? instance_origins_[origin - 1].id : ReceiverId{};
    }
    // Values lost because too many devices reported instances at the same time.
    uint64_t dropped_instance_report_count() const { return dropped_instance_reports_; }

private:
    struct InstanceOrigin {
        ReceiverId id;
        bool used = false;
    };
    static_assert(InstanceOriginCapacity < 255, "InstanceValue::origin is 8 bits wide");

    // Number (from 1) of a receiver. Reuses the number of a receiver that no
    // longer owns any value; returns 0 when every number is in use.
    uint8_t instance_origin(ReceiverId id) {
        size_t unused = InstanceOriginCapacity;
        for (size_t i = 0; i < InstanceOriginCapacity; ++i) {
            const InstanceOrigin& entry = instance_origins_[i];
            if (entry.used && entry.id == id) return static_cast<uint8_t>(i + 1);
            if (unused == InstanceOriginCapacity && !entry.used) unused = i;
        }
        for (size_t i = 0; i < InstanceOriginCapacity && unused == InstanceOriginCapacity; ++i) {
            bool used = false;
            for_each_instance(model_, [&](const MutableInstanceRef<Real>& record, size_t) {
                record.for_each_state([&](ship_data_model::InstanceState& value) { used = used || value.origin == i + 1; });
            });
            if (!used) unused = i;
        }
        if (unused == InstanceOriginCapacity) {
            ++dropped_instance_reports_;
            return 0;
        }
        instance_origins_[unused] = {id, true};
        return static_cast<uint8_t>(unused + 1);
    }

    void release_instances(ReceiverId id) {
        for (size_t i = 0; i < InstanceOriginCapacity; ++i) {
            if (!instance_origins_[i].used || instance_origins_[i].id != id) continue;
            for_each_instance(model_, [&](const MutableInstanceRef<Real>& record, size_t) {
                bool any_valid = false;
                record.for_each_state([&](ship_data_model::InstanceState& value) {
                    if (value.origin == i + 1) value.clear();
                    any_valid = any_valid || value.valid;
                });
                if (!any_valid) record.reset();
            });
            instance_origins_[i] = {};
            return;
        }
    }

    void unavailable(ModelField field, ReceiverId id, uint64_t now) {
        source_values_.remove(id, instrument_path(field));
        if (receiver_for(field) == id) restore_instrument(field);
        ++marked_change_count_;
        ModelChange change{field, id.source, model_change_timestamp_ms(now), ++sequence_};
        change.unavailable = true;
        changes_.push(change, UINT16_MAX, id.peer);
    }

    NavigationState<Real>* navigation_ = nullptr;
    uint8_t remote_[32]{};
    FixHistory history_;
    Model model_{};
    ModelChangeQueue<QueueCapacity> changes_{};
    uint32_t sequence_ = 0;
    uint64_t marked_change_count_ = 0;
    uint64_t autopilot_state_last_update_us_ = 0;
    ReceiverId autopilot_state_receiver_{};
    SourceId latest_source_id_[FieldCount]{};
    uint64_t latest_peer_[FieldCount]{};
    uint8_t present_bits_[PresenceBytes]{};
    uint8_t disconnected_[PresenceBytes]{};
    SourceValues source_values_{};
    InstanceOrigin instance_origins_[InstanceOriginCapacity]{};
    uint64_t dropped_instance_reports_ = 0;
    IModelMarkObserver* mark_observer_ = nullptr;
};

} // namespace signalk_mini
