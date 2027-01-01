// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "ais_data.hpp"

namespace ship_data_model {

// Updates to the AIS target table shared by every protocol that carries AIS.

struct AisReporter {
    SensorSource source = SensorSource::none;
    uint8_t input_id = 0;
    uint64_t now_us = 0;
};

template<typename Real>
AisTargetData<Real>& ais_touch_target(AisTargetTableData<Real>& table, int32_t mmsi, const AisReporter& by) {
    auto& target = table.touch(mmsi, by.now_us);
    target.input_id = by.input_id;
    target.source.value = by.source;
    return target;
}

template<typename Report, typename Destination>
bool ais_copy_coordinates(const Report& report, Destination& destination, const AisReporter& by) {
    if (!report.latitude_deg.valid || !report.longitude_deg.valid) return false;
    destination.latitude_deg = report.latitude_deg;
    destination.longitude_deg = report.longitude_deg;
    destination.last_position_update_us = by.now_us;
    destination.position_input_id = by.input_id;
    return true;
}

template<typename Report, typename Real>
bool ais_commit_coordinates(const Report& report, AisOwnVesselData<Real>& own, const AisReporter& by) {
    return ais_copy_coordinates(report, own, by);
}

// A locally received field takes over from a value a remote server supplied.
template<typename Report, typename Real>
bool ais_commit_coordinates(const Report& report, AisTargetData<Real>& target, const AisReporter& by) {
    if (!ais_copy_coordinates(report, target, by)) return false;
    target.local(AisField::Position);
    target.position_accuracy = report.position_accuracy;
    target.raim = report.raim;
    return true;
}

// Applies the values present in a class A or B position report. Values the
// report does not have keep what an earlier report said.
template<typename Real>
void ais_apply_position(AisTargetData<Real>& target, const AisPositionReportData<Real>& report, bool class_b, const AisReporter& by) {
    const uint64_t now = by.now_us;
    if (report.message_type.valid) target.last_message_type.set(report.message_type.value, now);
    if (report.repeat_indicator.valid) target.repeat_indicator.set(report.repeat_indicator.value, now);
    if (report.navigation_status.valid) {
        target.local(AisField::Status);
        target.navigation_status.set(report.navigation_status.value, now);
    }
    if (ais_commit_coordinates(report, target, by)) target.stale = false;
    if (report.speed_over_ground_kn.valid) {
        target.local(AisField::Speed);
        target.speed_over_ground_kn.set(report.speed_over_ground_kn.value, now);
    }
    if (report.course_over_ground_deg.valid) {
        target.local(AisField::Course);
        target.course_over_ground_deg.set(report.course_over_ground_deg.value, now);
    }
    if (report.true_heading_deg.valid) {
        target.local(AisField::Heading);
        target.true_heading_deg.set(report.true_heading_deg.value, now);
    }
#ifndef ARDUINO
    target.last_dynamic_update_us = now;
    if (report.rate_of_turn_deg_min.valid) {
        target.local(AisField::Turn);
        target.rate_of_turn_deg_min.set(report.rate_of_turn_deg_min.value, now);
    }
    target.class_known = true;
#endif
    if (report.timestamp_s.valid) target.timestamp_s.set(report.timestamp_s.value, now);
    target.local(AisField::Class);
    target.class_b = class_b;
    target.last_seen_us = now;
}

template<typename Real>
void ais_apply_position(AisOwnVesselData<Real>& own, const AisPositionReportData<Real>& report, bool class_b, const AisReporter& by) {
    const uint64_t now = by.now_us;
    if (report.navigation_status.valid) own.navigation_status.set(report.navigation_status.value, now);
    ais_commit_coordinates(report, own, by);
    if (report.speed_over_ground_kn.valid) own.speed_over_ground_kn.set(report.speed_over_ground_kn.value, now);
    if (report.course_over_ground_deg.valid) own.course_over_ground_deg.set(report.course_over_ground_deg.value, now);
    if (report.true_heading_deg.valid) own.true_heading_deg.set(report.true_heading_deg.value, now);
    if (report.timestamp_s.valid) own.timestamp_s.set(report.timestamp_s.value, now);
    own.position_accuracy = report.position_accuracy;
    own.raim = report.raim;
    own.class_b = class_b;
}

} // namespace ship_data_model
