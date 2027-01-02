// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <string.h>

#include "comm_data.hpp"

namespace ship_data_model {

// What a received DSC call means for the model, whatever protocol brought it:
// repeats, acknowledgements, and the distress, urgency and safety alerts.

static constexpr uint64_t DSC_DUPLICATE_WINDOW_US = 10000000ULL;

// Codes of ITU-R M.493, which NMEA 0183 and NMEA 2000 use alike.
enum DscFormatSpecifier : int32_t {
    DSC_FORMAT_GEOGRAPHIC_AREA = 102,
    DSC_FORMAT_DISTRESS = 112,
    DSC_FORMAT_GROUP = 114,
    DSC_FORMAT_ALL_SHIPS = 116,
    DSC_FORMAT_INDIVIDUAL = 120
};

enum DscCategory : int32_t {
    DSC_CATEGORY_ROUTINE = 100,
    DSC_CATEGORY_SAFETY = 108,
    DSC_CATEGORY_URGENCY = 110,
    DSC_CATEGORY_DISTRESS = 112
};

inline DscPriority dsc_priority(const Stamped<int32_t>& format, const Stamped<int32_t>& category) {
    if (format.valid && format.value == DSC_FORMAT_DISTRESS) return DscPriority::distress;
    if (!category.valid) return DscPriority::unknown;
    switch (category.value) {
    case DSC_CATEGORY_DISTRESS: return DscPriority::distress;
    case DSC_CATEGORY_URGENCY: return DscPriority::urgency;
    case DSC_CATEGORY_SAFETY: return DscPriority::safety;
    case DSC_CATEGORY_ROUTINE: return DscPriority::routine;
    default: return DscPriority::unknown;
    }
}

inline DscAddressType dsc_address_type(const Stamped<int32_t>& format) {
    if (!format.valid) return DscAddressType::unknown;
    switch (format.value) {
    case DSC_FORMAT_DISTRESS: return DscAddressType::distress;
    case DSC_FORMAT_INDIVIDUAL: return DscAddressType::individual;
    case DSC_FORMAT_ALL_SHIPS: return DscAddressType::all_ships;
    case DSC_FORMAT_GROUP: return DscAddressType::group;
    case DSC_FORMAT_GEOGRAPHIC_AREA: return DscAddressType::geographic_area;
    default: return DscAddressType::unknown;
    }
}

template<typename T>
bool dsc_same_value(const Stamped<T>& a, const Stamped<T>& b) {
    return a.valid == b.valid && (!a.valid || a.value == b.value);
}

template<typename Real>
bool dsc_is_repeat(const DscCallData<Real>& a, const DscCallData<Real>& b) {
    return b.last_update_us != 0 && strcmp(a.sender_mmsi, b.sender_mmsi) == 0 &&
           dsc_same_value(a.format_specifier, b.format_specifier) && dsc_same_value(a.category, b.category) &&
           dsc_same_value(a.nature_or_first_telecommand, b.nature_or_first_telecommand) &&
           dsc_same_value(a.communication_or_second_telecommand, b.communication_or_second_telecommand) &&
           strcmp(a.position_code, b.position_code) == 0 && dsc_same_value(a.latitude_deg, b.latitude_deg) &&
           dsc_same_value(a.longitude_deg, b.longitude_deg) && dsc_same_value(a.utc_time_s, b.utc_time_s) &&
           strcmp(a.address_or_distress_mmsi, b.address_or_distress_mmsi) == 0 && strcmp(a.field10, b.field10) == 0 &&
           a.end_of_sequence == b.end_of_sequence && a.end_signal_type == b.end_signal_type;
}

template<typename Real>
DscCallData<Real>* find_recent_dsc_duplicate(DscCommData<Real>& comm, const DscCallData<Real>& call, uint64_t now_us) {
    for (auto& candidate : comm.recent_calls) {
        if (now_us >= candidate.last_update_us && now_us - candidate.last_update_us > DSC_DUPLICATE_WINDOW_US) continue;
        if (dsc_is_repeat(call, candidate)) return &candidate;
    }
    return nullptr;
}

template<typename Real>
void push_recent_dsc_call(DscCommData<Real>& comm, const DscCallData<Real>& call, uint64_t now_us) {
    int32_t next = comm.recent_call_next_index.valid ? comm.recent_call_next_index.value : 0;
    if (next < 0 || next >= DSC_CALL_HISTORY_CAPACITY) next = 0;
    comm.recent_calls[static_cast<uint8_t>(next)] = call;

    int32_t count = comm.recent_call_count.valid ? comm.recent_call_count.value : 0;
    if (count < DSC_CALL_HISTORY_CAPACITY) ++count;
    comm.recent_call_count.set(count, now_us);
    comm.recent_call_next_index.set((next + 1) % DSC_CALL_HISTORY_CAPACITY, now_us);
}

template<typename Real, typename Alert>
bool dsc_call_is_about(const DscCallData<Real>& call, const Alert& alert) {
    if (alert.first_seen_us == 0 || strcmp(alert.sender_mmsi, call.sender_mmsi) != 0) return false;
    if (call.category.valid && !dsc_same_value(alert.category, call.category)) return false;
    if (call.nature_or_first_telecommand.valid &&
        !dsc_same_value(alert.nature_or_first_telecommand, call.nature_or_first_telecommand)) return false;
    return !call.latitude_deg.valid || !call.longitude_deg.valid ||
           (dsc_same_value(alert.latitude_deg, call.latitude_deg) && dsc_same_value(alert.longitude_deg, call.longitude_deg));
}

// Returns false for an acknowledgement of an alert that is not the current one.
template<typename Real, typename Alert>
bool raise_dsc_alert(const DscCallData<Real>& call, Alert& alert, const char* text, uint64_t now_us, bool duplicate) {
    const bool same_alert = dsc_call_is_about(call, alert);
    const bool acknowledged = call.end_signal_type == DscEndSignalType::ack;
    if (acknowledged && !same_alert) return false;
    if (!same_alert) {
        alert = Alert{};
        alert.first_seen_us = now_us;
    }

    auto copy = [](auto& out, const char* in) { strncpy(out, in, sizeof(out) - 1); out[sizeof(out) - 1] = '\0'; };
    alert.source = call.source;
    copy(alert.sender_mmsi, call.sender_mmsi);
    copy(alert.address_or_distress_mmsi, call.address_or_distress_mmsi);
    if (call.category.valid) alert.category.set(call.category.value, now_us);
    if (call.nature_or_first_telecommand.valid) alert.nature_or_first_telecommand.set(call.nature_or_first_telecommand.value, now_us);
    if (call.latitude_deg.valid && call.longitude_deg.valid) {
        alert.latitude_deg.set(call.latitude_deg.value, now_us);
        alert.longitude_deg.set(call.longitude_deg.value, now_us);
    }
    if (call.utc_time_s.valid) alert.utc_time_s.set(call.utc_time_s.value, now_us);
    copy(alert.alert_text, text);
    alert.active = true;
    alert.acknowledged = (same_alert && alert.acknowledged) || acknowledged;
    alert.resolved = false;
    alert.duplicate = duplicate;
    alert.repeat_count.set(same_alert && alert.repeat_count.valid ? alert.repeat_count.value + 1 : 1, now_us);
    alert.last_update_us = now_us;
    return true;
}

// Takes model.comm.dsc.latest_call, whose fields the caller has filled, into
// the history, the counters and the alerts.
template<typename Model>
void commit_latest_dsc_call(Model& model, uint64_t now_us) {
    auto& comm = model.comm.dsc;
    auto& call = comm.latest_call;
    auto& alerts = model.notifications.dsc;
    call.priority = dsc_priority(call.format_specifier, call.category);
    call.address_type = dsc_address_type(call.format_specifier);
    call.last_update_us = now_us;
    call.repeat_count.set(1, now_us);

    auto count = [now_us](Stamped<int32_t>& counter) { counter.set(counter.value + 1, now_us); };
    const bool acknowledged = call.end_signal_type == DscEndSignalType::ack;
    auto* const previous = find_recent_dsc_duplicate(comm, call, now_us);

    auto raise = [&](auto& alert, const char* text, Stamped<int32_t>& counter) {
        if (!raise_dsc_alert(call, alert, text, now_us, previous != nullptr)) return false;
        if (!previous && !acknowledged) count(counter);
        return true;
    };
    bool is_alert = true, raised = false;
    if (call.priority == DscPriority::distress) raised = raise(alerts.distress, "DSC distress", comm.distress_count);
    else if (call.priority == DscPriority::urgency) raised = raise(alerts.urgency, "DSC urgency", comm.urgency_count);
    else if (call.priority == DscPriority::safety) raised = raise(alerts.safety, "DSC safety", comm.safety_count);
    else is_alert = false;
    call.orphan_ack = acknowledged && is_alert && !raised;

    if (previous) {
        call.duplicate = true;
        call.repeat_count.set((previous->repeat_count.valid ? previous->repeat_count.value : 1) + 1, now_us);
        if (previous->first_seen_us != 0) call.first_seen_us = previous->first_seen_us;
        *previous = call;
        count(comm.duplicate_count);
        return;
    }
    if (acknowledged && is_alert) count(raised ? comm.acknowledged_count : comm.orphan_ack_count);
    push_recent_dsc_call(comm, call, now_us);
    count(comm.call_count);
}

} // namespace ship_data_model
