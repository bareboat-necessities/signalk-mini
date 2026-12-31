// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <ship_data_model.hpp>
#include "types.hpp"

namespace signalk_mini {

// Navigation quantities have different lifetimes, even on the same instrument.
enum class Quantity : uint8_t {
    Position, SpeedOverGroundKn, CourseTrueDeg, SpeedThroughWaterKn,
    HeadingTrueDeg, HeadingMagneticDeg, ApparentWindDeg, ApparentWindKn,
    TrueWindDeg, TrueWindKn, DepthTransducerM, DepthOffsetM, DepthKeelM,
    DepthSurfaceM, HorizontalAccuracyM, FixQuality,
    MagneticVariationDeg, MagneticDeviationDeg, RateOfTurnDegS, RollDeg, PitchDeg,
    VerticalSpeedMs, Hdop, SatellitesUsed, FixType, TrueWindAngleDeg,
    TrueWindDirectionMagneticDeg, Count,
    TrueWindDirectionDeg = TrueWindDeg
};
constexpr size_t quantity_count = static_cast<size_t>(Quantity::Count);
constexpr size_t index_of(Quantity q) { return static_cast<size_t>(q); }

struct Measurement {
    double value = 0; // latitude for Position
    double longitude_deg = 0;
    uint64_t received_us = 0;
    int64_t utc_us = -1; // measurement epoch when known
    uint64_t revision = 0;
    SourceId source = 0;
    bool valid = false;
    bool independent = false; // explicit motion override or standalone VTG
    uint64_t peer = 0;
    bool active_rmc = false; // Position confirmed by an active RMC at this epoch

    ReceiverId receiver() const { return {source, peer}; }

    uint64_t age_us(uint64_t now) const { return now >= received_us ? now - received_us : 0; }
};

enum class LinkState : uint8_t { Unknown, Connected, Disconnected };
struct SourceStatus {
    LinkState connection = LinkState::Unknown;
    uint32_t errors = 0;
    uint64_t last_input_us = 0;
};

struct NavigationSnapshot {
    uint64_t now_us = 0;
    uint64_t event_sequence = 0;
    uint64_t source_overflows = 0, queue_overflows = 0;
    std::array<Measurement, quantity_count> selected{};
    const Measurement& operator[](Quantity q) const { return selected[index_of(q)]; }
    bool changed(Quantity q, const NavigationSnapshot& previous) const {
        const auto& a = (*this)[q];
        const auto& b = previous[q];
        return a.revision != b.revision || a.valid != b.valid || a.independent != b.independent ||
               a.receiver() != b.receiver() || a.utc_us != b.utc_us || a.active_rmc != b.active_rmc;
    }
};

enum class NavigationEventKind : uint8_t { Loss, Selected, Expired, Link, Error, Ais };
struct NavigationEvent {
    uint64_t sequence = 0, time_us = 0;
    NavigationEventKind kind{};
    SourceId source = 0;
    Quantity quantity{};
    int32_t mmsi = 0;
    uint64_t peer = 0;
};

// Optional, single-writer selection state. No allocations in the parser hot path.
template<typename Real>
class NavigationState {
public:
#ifdef ARDUINO
    static constexpr size_t SourceLimit = 4, EventLimit = 16;
#else
    static constexpr size_t SourceLimit = 32, EventLimit = 256;
#endif
    NavigationState() { lifetime_.fill(5000000); }
    void set_freshness(Quantity q, uint64_t us) { lifetime_[index_of(q)] = us; }
    uint64_t longest_freshness() const {
        uint64_t longest = 0;
        for (auto lifetime : lifetime_) if (lifetime > longest) longest = lifetime;
        return longest;
    }
    void set_recovery(uint64_t us) { recovery_ = us; }
    void set_priority(ReceiverId id, int priority) {
        if (auto* s = get(id)) s->priority = priority;
        if (!id.peer)
            for (size_t j = 0; j < used_; ++j)
                if (sources_[j].id.source == id.source) sources_[j].priority = priority;
    }
    // Only a configured override can supply motion alongside another fix.
    void set_independent_motion(ReceiverId id, bool enabled = true) {
        if (auto* s = get(id)) s->independent_motion = enabled;
    }
    bool independent_motion(ReceiverId id) const {
        const auto* s = find(id);
        return s && s->independent_motion;
    }
    void confirm_rmc(ReceiverId id) {
        if (auto* s = get(id)) s->data[index_of(Quantity::Position)].active_rmc = true;
    }
    bool admit(ReceiverId id) { return get(id) != nullptr; }
    void release(ReceiverId id, uint64_t now) {
        for (size_t i = 0; i < used_; ++i) {
            if (sources_[i].id != id) continue;
            connection(id, LinkState::Disconnected, now);
            if (id.peer) sources_[i] = sources_[--used_];
            return;
        }
    }
    void connection(ReceiverId id, LinkState link, uint64_t now) {
        auto* s = get(id);
        if (!s || s->status.connection == link) return;
        s->status.connection = link;
        if (link == LinkState::Disconnected)
            for (auto& v : s->data) v.valid = false;
        emit(NavigationEventKind::Link, id, now);
    }
    void error(ReceiverId id, uint64_t now) {
        if (auto* s = get(id)) ++s->status.errors;
        emit(NavigationEventKind::Error, id, now);
    }
    SourceStatus status(ReceiverId id) const {
        auto* s = find(id);
        return s ? s->status : SourceStatus{};
    }
    Measurement latest(ReceiverId id, Quantity q) const {
        auto* s = find(id);
        return s ? s->data[index_of(q)] : Measurement{};
    }
    // Completing an epoch changes metadata only. Keep receipt and selection
    // priority intact even when another receiver has reported in between.
    void resolve_position_utc(ReceiverId id, int64_t utc) {
        if (auto* s = get(id)) {
            auto& position = s->data[index_of(Quantity::Position)];
            if (position.valid && position.utc_us < 0) position.utc_us = utc;
        }
    }
    void invalidate(ReceiverId id, Quantity q, uint64_t now) {
        if (auto* s = get(id)) {
            s->data[index_of(q)].valid = false;
            s->status.last_input_us = now;
            if (q == Quantity::Position) {
                clear_fix_fields(*s, now);
            }
            emit(NavigationEventKind::Loss, id, now, q);
        }
    }

    void record(ModelField field, ReceiverId id, uint64_t now, const ship_data_model::DataModel<Real>& model, bool standalone = false) {
        const auto& fix = model.gnss.fix;
        auto scalar = [&](Quantity q, const auto& stamp) {
            if (stamp.valid && stamp.last_update_us == now) update(id, q, stamp.value, now, 0, -1, standalone);
        };
        switch (field) {
        case ModelField::GnssFixLatDeg:
            if (fix.fix_lat_deg.valid && fix.fix_lon_deg.valid && fix.fix_lat_deg.last_update_us == now &&
                fix.fix_lon_deg.last_update_us == now)
                update(id, Quantity::Position, fix.fix_lat_deg.value, now, fix.fix_lon_deg.value,
                       fix.position_utc_us.valid ? fix.position_utc_us.value : -1);
            break;
        case ModelField::GnssFixValid:
            if (!fix.fix_valid.value) invalidate(id, Quantity::Position, now);
            break;
        case ModelField::GnssFixAccuracyHorizontalM: scalar(Quantity::HorizontalAccuracyM, model.gnss.fix_accuracy.horizontal_accuracy_m); break;
        case ModelField::GnssFixQuality: scalar(Quantity::FixQuality, fix.fix_quality); break;
        case ModelField::GnssSpeedKn: scalar(Quantity::SpeedOverGroundKn, fix.speed_kn); break;
        case ModelField::GnssTrackDeg: scalar(Quantity::CourseTrueDeg, fix.track_deg); break;
        case ModelField::SeaSpeedKn: scalar(Quantity::SpeedThroughWaterKn, model.sea.speed_kn); break;
        case ModelField::ImuHeadingTrueDeg: scalar(Quantity::HeadingTrueDeg, model.ins.imu.heading_true_deg); break;
        case ModelField::ImuHeadingMagneticDeg: scalar(Quantity::HeadingMagneticDeg, model.ins.imu.heading_magnetic_deg); break;
        case ModelField::GnssDeclinationDeg: scalar(Quantity::MagneticVariationDeg, fix.declination_deg); break;
        case ModelField::ImuMagneticVariationDeg: scalar(Quantity::MagneticVariationDeg, model.ins.imu.magnetic_variation_deg); break;
        case ModelField::ImuMagneticDeviationDeg: scalar(Quantity::MagneticDeviationDeg, model.ins.imu.magnetic_deviation_deg); break;
        case ModelField::ImuRateOfTurnDegS: scalar(Quantity::RateOfTurnDegS, model.ins.imu.heading_rate_lowpass_deg_s); break;
        case ModelField::ImuRollDeg: scalar(Quantity::RollDeg, model.ins.imu.roll_deg); break;
        case ModelField::ImuPitchDeg: scalar(Quantity::PitchDeg, model.ins.imu.pitch_deg); break;
        case ModelField::GnssVerticalSpeedMs: scalar(Quantity::VerticalSpeedMs, fix.vertical_speed_m_s); break;
        case ModelField::GnssHdop: scalar(Quantity::Hdop, fix.hdop); break;
        case ModelField::GnssSatellitesUsed: scalar(Quantity::SatellitesUsed, fix.satellites_used); break;
        case ModelField::GnssFixType: scalar(Quantity::FixType, fix.fix_type); break;
        case ModelField::WindTrueAngleDeg: scalar(Quantity::TrueWindAngleDeg, model.wind.true_angle_deg); break;
        case ModelField::WindTrueDirectionMagneticDeg: scalar(Quantity::TrueWindDirectionMagneticDeg, model.wind.truewind.direction_magnetic_deg); break;
        case ModelField::WindApparentDirectionDeg: scalar(Quantity::ApparentWindDeg, model.wind.apparent.direction_deg); break;
        case ModelField::WindApparentSpeedKn: scalar(Quantity::ApparentWindKn, model.wind.apparent.speed_kn); break;
        case ModelField::WindTrueDirectionDeg: scalar(Quantity::TrueWindDeg, model.wind.truewind.direction_deg); break;
        case ModelField::WindTrueSpeedKn: scalar(Quantity::TrueWindKn, model.wind.truewind.speed_kn); break;
        case ModelField::SeaDepthM: scalar(Quantity::DepthTransducerM, model.sea.depth_m); break;
        case ModelField::SeaDepthOffsetM: scalar(Quantity::DepthOffsetM, model.sea.depth_offset_m); break;
        case ModelField::SeaDepthBelowKeelM: scalar(Quantity::DepthKeelM, model.sea.depth_below_keel_m); break;
        case ModelField::SeaDepthBelowSurfaceM: scalar(Quantity::DepthSurfaceM, model.sea.depth_below_surface_m); break;
        case ModelField::AisTargetsObject: {
            const auto& table = model.ais.targets;
            if (table.last_slot >= 0 && size_t(table.last_slot) < table.slots())
                emit(NavigationEventKind::Ais, id, now, Quantity::Position, table.targets[table.last_slot].mmsi.value);
            break;
        }
        default: break;
        }
    }

    NavigationSnapshot snapshot(uint64_t now, uint64_t dropped = 0) {
        selected_.now_us = now;
        selected_.queue_overflows = dropped;
        // Select angle before speed, keeping the public quantity indices stable.
        for (size_t step = 0; step < quantity_count; ++step) {
            const Quantity q = step == index_of(Quantity::TrueWindKn) ? Quantity::TrueWindAngleDeg :
                               step == index_of(Quantity::TrueWindAngleDeg) ? Quantity::TrueWindKn :
                               static_cast<Quantity>(step);
            const auto i = index_of(q);
            const auto& position = selected_[Quantity::Position];
            const auto& depth = selected_[Quantity::DepthTransducerM];
            auto& current = selected_.selected[i];
            const Receiver* best = nullptr;
            const Receiver* incumbent = nullptr;
            for (size_t j = 0; j < used_; ++j) {
                const auto& s = sources_[j];
                const auto& v = s.data[i];
                if (fix_field(q) && (!position.valid || s.id != position.receiver())) {
                    if (!motion(q) || !(s.independent_motion || (!position.valid && v.independent))) continue;
                }
                if (q == Quantity::DepthOffsetM && (!depth.valid || depth.receiver() != s.id)) continue;
                // A speed alone remains usable if no relative angle is available.
                if (q == Quantity::TrueWindKn && selected_[Quantity::TrueWindAngleDeg].valid &&
                    s.id != selected_[Quantity::TrueWindAngleDeg].receiver()) continue;
                if (q == Quantity::ApparentWindKn && selected_[Quantity::ApparentWindDeg].valid &&
                    s.id != selected_[Quantity::ApparentWindDeg].receiver()) continue;
                if (!v.valid || now < v.received_us || v.age_us(now) > lifetime_[i] ||
                    s.status.connection == LinkState::Disconnected) continue;
                if (current.valid && s.id == current.receiver() && s.since[i] <= current.received_us) incumbent = &s;
                if (!best || s.priority > best->priority ||
                    (s.priority == best->priority && v.revision > best->data[i].revision)) best = &s;
            }
            if (incumbent && best != incumbent && now - best->since[i] < recovery_) best = incumbent;
            if (best) {
                if (!current.valid || current.receiver() != best->id) emit(NavigationEventKind::Selected, best->id, now, q);
                current = best->data[i];
                if (motion(q) && best->independent_motion) current.independent = true;
            } else if (current.valid) {
                emit(NavigationEventKind::Expired, current.receiver(), now, q);
                current.valid = false;
            }
        }
        return selected_;
    }

    // Each reader owns its cursor. Return the number of missed events.
    template<typename Fn>
    uint64_t events_since(uint64_t& cursor, Fn fn) const {
        const uint64_t end = selected_.event_sequence;
        if (cursor >= end) return 0;
        const uint64_t missed = end - cursor > EventLimit ? end - cursor - EventLimit : 0;
        cursor += missed;
        while (cursor < end) {
            fn(events_[cursor % EventLimit]);
            ++cursor;
        }
        return missed;
    }

private:
    struct Receiver {
        ReceiverId id = 0;
        int priority = 0;
        bool independent_motion = false;
        SourceStatus status;
        std::array<Measurement, quantity_count> data{};
        std::array<uint64_t, quantity_count> since{};
    };
    static bool motion(Quantity q) {
        return q == Quantity::SpeedOverGroundKn || q == Quantity::CourseTrueDeg;
    }
    static bool fix_field(Quantity q) {
        return motion(q) || q == Quantity::VerticalSpeedMs || q == Quantity::HorizontalAccuracyM ||
               q == Quantity::FixQuality || q == Quantity::FixType || q == Quantity::Hdop ||
               q == Quantity::SatellitesUsed;
    }
    void clear_fix_fields(Receiver& s, uint64_t now, bool reacquiring = false) {
        for (size_t i = 0; i < quantity_count; ++i) {
            const auto q = static_cast<Quantity>(i);
            if (!fix_field(q)) continue;
            auto& v = s.data[i];
            if (motion(q) && (s.independent_motion ||
                (reacquiring && v.independent && v.age_us(now) <= lifetime_[i]))) continue;
            v.valid = false;
        }
    }
    const Receiver* find(ReceiverId id) const {
        for (size_t i = 0; i < used_; ++i) if (sources_[i].id == id) return &sources_[i];
        return nullptr;
    }
    Receiver* get(ReceiverId id) {
        for (size_t i = 0; i < used_; ++i) if (sources_[i].id == id) return &sources_[i];
        if (used_ == SourceLimit) { ++selected_.source_overflows; return nullptr; }
        auto& source = sources_[used_++];
        source = Receiver{};
        source.id = id;
        if (id.peer) {
            if (const auto* parent = find(id.source)) source.priority = parent->priority;
        }
        return &source;
    }
    void update(ReceiverId id, Quantity q, double value, uint64_t now, double lon = 0, int64_t utc = -1, bool standalone = false) {
        auto* s = get(id);
        if (!s) return;
        const auto i = index_of(q);
        auto& v = s->data[i];
        if (!v.valid || v.age_us(now) > lifetime_[i]) s->since[i] = now;
        if (q == Quantity::Position) {
            if (v.valid && v.age_us(now) > lifetime_[i]) clear_fix_fields(*s, now, true);
            // Standalone VTG now belongs to the acquired fix. Keep its receipt.
            s->data[index_of(Quantity::SpeedOverGroundKn)].independent = false;
            s->data[index_of(Quantity::CourseTrueDeg)].independent = false;
        } else if (standalone && motion(q)) {
            const auto pos = index_of(Quantity::Position);
            const auto& fix = s->data[pos];
            standalone = !fix.valid || fix.age_us(now) > lifetime_[pos];
        }
        v = {value, lon, now, utc, ++revision_, id.source, true, standalone, id.peer};
        s->status.last_input_us = now;
    }
    void emit(NavigationEventKind kind, ReceiverId id, uint64_t now, Quantity q = Quantity::Position, int32_t mmsi = 0) {
        const auto n = ++selected_.event_sequence;
        events_[(n-1) % EventLimit] = {n, now, kind, id.source, q, mmsi, id.peer};
    }
    std::array<Receiver, SourceLimit> sources_{};
    std::array<NavigationEvent, EventLimit> events_{};
    std::array<uint64_t, quantity_count> lifetime_{};
    size_t used_ = 0;
    uint64_t revision_ = 0, recovery_ = 0;
    NavigationSnapshot selected_;
};

} // namespace signalk_mini
