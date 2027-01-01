// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

// Included inside Nmea0183RxConnector.

enum AisMessageType : int32_t {
    AIS_MESSAGE_TYPE_UNKNOWN = 0,
    AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_SCHEDULED = 1,
    AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_ASSIGNED = 2,
    AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_RESPONSE = 3,
    AIS_MESSAGE_TYPE_BASE_STATION_REPORT = 4,
    AIS_MESSAGE_TYPE_STATIC_AND_VOYAGE_RELATED_DATA = 5,
    AIS_MESSAGE_TYPE_BINARY_ADDRESSED_MESSAGE = 6,
    AIS_MESSAGE_TYPE_BINARY_ACKNOWLEDGE = 7,
    AIS_MESSAGE_TYPE_BINARY_BROADCAST_MESSAGE = 8,
    AIS_MESSAGE_TYPE_SAR_AIRCRAFT_POSITION_REPORT = 9,
    AIS_MESSAGE_TYPE_UTC_DATE_INQUIRY = 10,
    AIS_MESSAGE_TYPE_UTC_DATE_RESPONSE = 11,
    AIS_MESSAGE_TYPE_ADDRESSED_SAFETY_RELATED_MESSAGE = 12,
    AIS_MESSAGE_TYPE_SAFETY_RELATED_ACKNOWLEDGEMENT = 13,
    AIS_MESSAGE_TYPE_SAFETY_RELATED_BROADCAST_MESSAGE = 14,
    AIS_MESSAGE_TYPE_INTERROGATION = 15,
    AIS_MESSAGE_TYPE_ASSIGNMENT_MODE_COMMAND = 16,
    AIS_MESSAGE_TYPE_DGNSS_BINARY_BROADCAST_MESSAGE = 17,
    AIS_MESSAGE_TYPE_STANDARD_CLASS_B_POSITION_REPORT = 18,
    AIS_MESSAGE_TYPE_EXTENDED_CLASS_B_POSITION_REPORT = 19,
    AIS_MESSAGE_TYPE_DATA_LINK_MANAGEMENT = 20,
    AIS_MESSAGE_TYPE_AID_TO_NAVIGATION_REPORT = 21,
    AIS_MESSAGE_TYPE_CHANNEL_MANAGEMENT = 22,
    AIS_MESSAGE_TYPE_GROUP_ASSIGNMENT_COMMAND = 23,
    AIS_MESSAGE_TYPE_STATIC_DATA_REPORT = 24,
    AIS_MESSAGE_TYPE_SINGLE_SLOT_BINARY_MESSAGE = 25,
    AIS_MESSAGE_TYPE_MULTI_SLOT_BINARY_MESSAGE = 26,
    AIS_MESSAGE_TYPE_LONG_RANGE_AIS_BROADCAST_MESSAGE = 27
};

AisMessageType ais_message_type_from_int(int32_t value) const {
    switch (value) {
    case AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_SCHEDULED:
    case AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_ASSIGNED:
    case AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_RESPONSE:
    case AIS_MESSAGE_TYPE_BASE_STATION_REPORT:
    case AIS_MESSAGE_TYPE_STATIC_AND_VOYAGE_RELATED_DATA:
    case AIS_MESSAGE_TYPE_BINARY_ADDRESSED_MESSAGE:
    case AIS_MESSAGE_TYPE_BINARY_ACKNOWLEDGE:
    case AIS_MESSAGE_TYPE_BINARY_BROADCAST_MESSAGE:
    case AIS_MESSAGE_TYPE_SAR_AIRCRAFT_POSITION_REPORT:
    case AIS_MESSAGE_TYPE_UTC_DATE_INQUIRY:
    case AIS_MESSAGE_TYPE_UTC_DATE_RESPONSE:
    case AIS_MESSAGE_TYPE_ADDRESSED_SAFETY_RELATED_MESSAGE:
    case AIS_MESSAGE_TYPE_SAFETY_RELATED_ACKNOWLEDGEMENT:
    case AIS_MESSAGE_TYPE_SAFETY_RELATED_BROADCAST_MESSAGE:
    case AIS_MESSAGE_TYPE_INTERROGATION:
    case AIS_MESSAGE_TYPE_ASSIGNMENT_MODE_COMMAND:
    case AIS_MESSAGE_TYPE_DGNSS_BINARY_BROADCAST_MESSAGE:
    case AIS_MESSAGE_TYPE_STANDARD_CLASS_B_POSITION_REPORT:
    case AIS_MESSAGE_TYPE_EXTENDED_CLASS_B_POSITION_REPORT:
    case AIS_MESSAGE_TYPE_DATA_LINK_MANAGEMENT:
    case AIS_MESSAGE_TYPE_AID_TO_NAVIGATION_REPORT:
    case AIS_MESSAGE_TYPE_CHANNEL_MANAGEMENT:
    case AIS_MESSAGE_TYPE_GROUP_ASSIGNMENT_COMMAND:
    case AIS_MESSAGE_TYPE_STATIC_DATA_REPORT:
    case AIS_MESSAGE_TYPE_SINGLE_SLOT_BINARY_MESSAGE:
    case AIS_MESSAGE_TYPE_MULTI_SLOT_BINARY_MESSAGE:
    case AIS_MESSAGE_TYPE_LONG_RANGE_AIS_BROADCAST_MESSAGE:
        return static_cast<AisMessageType>(value);
    default:
        return AIS_MESSAGE_TYPE_UNKNOWN;
    }
}

bool ais_message_type_is_class_a_position(AisMessageType type) const {
    return type == AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_SCHEDULED ||
           type == AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_ASSIGNED ||
           type == AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_RESPONSE;
}

bool ais_message_type_is_class_b_position(AisMessageType type) const {
    return type == AIS_MESSAGE_TYPE_STANDARD_CLASS_B_POSITION_REPORT ||
           type == AIS_MESSAGE_TYPE_EXTENDED_CLASS_B_POSITION_REPORT;
}

struct AisDecodedHeader {
    AisMessageType message_type = AIS_MESSAGE_TYPE_UNKNOWN;
    int32_t repeat_indicator = 0;
    int32_t mmsi = 0;
};

int ais_sixbit_value(char c) const {
    if (c >= '0' && c <= 'W') return c - '0';
    if (c >= '`' && c <= 'w') return c - '8';
    return -1;
}

bool ais_payload_valid(const char* payload, size_t payload_len) const {
    if (!payload || payload_len == 0) return false;
    for (size_t i = 0; i < payload_len; ++i) {
        if (ais_sixbit_value(payload[i]) < 0) return false;
    }
    return true;
}

uint32_t ais_get_u(const char* payload, size_t payload_len, size_t bit_offset, uint8_t bit_count, bool& ok) const {
    if (!ok || !payload || bit_count > 32u) {
        ok = false;
        return 0;
    }
    const size_t total_bits = payload_len * 6u;
    if (bit_offset + bit_count > total_bits) {
        ok = false;
        return 0;
    }

    uint32_t out = 0;
    for (uint8_t i = 0; i < bit_count; ++i) {
        const size_t bit_index = bit_offset + i;
        const int value = ais_sixbit_value(payload[bit_index / 6u]);
        if (value < 0) {
            ok = false;
            return 0;
        }
        const uint8_t bit = static_cast<uint8_t>((value >> (5u - (bit_index % 6u))) & 1u);
        out = static_cast<uint32_t>((out << 1u) | bit);
    }
    return out;
}

int32_t ais_get_s(const char* payload, size_t payload_len, size_t bit_offset, uint8_t bit_count, bool& ok) const {
    const uint32_t raw = ais_get_u(payload, payload_len, bit_offset, bit_count, ok);
    if (!ok || bit_count == 0u || bit_count >= 32u) return static_cast<int32_t>(raw);
    const uint32_t sign = 1u << (bit_count - 1u);
    if ((raw & sign) == 0u) return static_cast<int32_t>(raw);
    const uint32_t mask = (1u << bit_count) - 1u;
    return -static_cast<int32_t>(((~raw) & mask) + 1u);
}

bool ais_decode_header(const char* payload, size_t payload_len, AisDecodedHeader& out) const {
    bool ok = true;
    const int32_t raw_message_type = static_cast<int32_t>(ais_get_u(payload, payload_len, 0, 6, ok));
    out.message_type = ais_message_type_from_int(raw_message_type);
    out.repeat_indicator = static_cast<int32_t>(ais_get_u(payload, payload_len, 6, 2, ok));
    out.mmsi = static_cast<int32_t>(ais_get_u(payload, payload_len, 8, 30, ok));
    return ok && out.message_type != AIS_MESSAGE_TYPE_UNKNOWN;
}

template<typename Record>
void ais_set_header_record(Record& out, const AisDecodedHeader& header, uint64_t now_us, ship_data_model::SensorSource source) {
    set_source(out.source, source);
    out.message_type.set(header.message_type, now_us);
    out.repeat_indicator.set(header.repeat_indicator, now_us);
    out.mmsi.set(header.mmsi, now_us);
}

char ais_text_char(uint32_t value) const {
    value &= 0x3fu;
    if (value < 32u) return static_cast<char>('@' + value);
    return static_cast<char>(' ' + (value - 32u));
}

void ais_copy_text(char* out, size_t out_size, const char* payload, size_t payload_len, size_t bit_offset, uint8_t char_count) const {
    if (!out || out_size == 0u) return;
    size_t n = char_count;
    if (n + 1u > out_size) n = out_size - 1u;
    bool ok = true;
    for (size_t i = 0; i < n; ++i) {
        out[i] = ais_text_char(ais_get_u(payload, payload_len, bit_offset + i * 6u, 6, ok));
        if (!ok) {
            out[i] = '\0';
            return;
        }
    }
    while (n > 0u && (out[n - 1u] == '@' || out[n - 1u] == ' ')) --n;
    out[n] = '\0';
}

bool ais_position_deg(int32_t raw, bool longitude, ship_data_model::Coordinate& out_deg) const {
    const int32_t unavailable = longitude ? 108600000 : 54600000;
    const int32_t max_abs = longitude ? 108000000 : 54000000;
    if (raw == unavailable || raw > max_abs || raw < -max_abs) return false;
    out_deg = static_cast<ship_data_model::Coordinate>(raw) / 600000.0;
    return true;
}

bool ais_long_range_position_deg(int32_t raw, bool longitude, ship_data_model::Coordinate& out_deg) const {
    const int32_t max_abs = longitude ? 108000 : 54000;
    if (raw > max_abs || raw < -max_abs) return false;
    out_deg = static_cast<ship_data_model::Coordinate>(raw) / 600.0;
    return true;
}

ship_data_model::AisTargetData<Real>* ais_find_or_create_target(ship_data_model::AisTargetTableData<Real>& table,
                                                                 int32_t mmsi,
                                                                 uint64_t now_us,
                                                                 ship_data_model::SensorSource source) {
    auto& target = table.touch(mmsi, now_us);
    target.input_id = input_id_;
    set_source(target.source, source);
    return &target;
}

void ais_update_target_header(ship_data_model::AisTargetTableData<Real>& table,
                              const AisDecodedHeader& header,
                              uint64_t now_us,
                              ship_data_model::SensorSource source) {
    auto* target = ais_find_or_create_target(table, header.mmsi, now_us, source);
    if (!target) return;
    target->last_message_type.set(header.message_type, now_us);
    target->repeat_indicator.set(header.repeat_indicator, now_us);
}

template<typename Report, typename Destination>
bool ais_commit_coordinates(const Report& report, Destination& destination, uint64_t now_us) {
    if (!report.latitude_deg.valid || !report.longitude_deg.valid) return false;
    destination.latitude_deg = report.latitude_deg;
    destination.longitude_deg = report.longitude_deg;
    destination.last_position_update_us = now_us;
    destination.position_input_id = input_id_;
    if constexpr (std::is_same<Destination, ship_data_model::AisTargetData<Real>>::value) {
        destination.local(ship_data_model::AisField::Position);
        destination.position_accuracy = report.position_accuracy;
        destination.raim = report.raim;
    }
    return true;
}

void ais_update_target_from_position(ship_data_model::AisTargetTableData<Real>& table,
                                     const ship_data_model::AisPositionReportData<Real>& pos,
                                     bool class_b,
                                     uint64_t now_us,
                                     ship_data_model::SensorSource source) {
    if (!pos.mmsi.valid) return;
    auto* target = ais_find_or_create_target(table, pos.mmsi.value, now_us, source);
    if (!target) return;
    if (pos.message_type.valid) target->last_message_type.set(pos.message_type.value, now_us);
    if (pos.repeat_indicator.valid) target->repeat_indicator.set(pos.repeat_indicator.value, now_us);
    if (pos.navigation_status.valid) {
        target->local(ship_data_model::AisField::Status);
        target->navigation_status.set(pos.navigation_status.value, now_us);
    }
    if (ais_commit_coordinates(pos, *target, now_us)) target->stale = false;
    if (pos.speed_over_ground_kn.valid) {
        target->local(ship_data_model::AisField::Speed);
        target->speed_over_ground_kn.set(pos.speed_over_ground_kn.value, now_us);
    }
    if (pos.course_over_ground_deg.valid) {
        target->local(ship_data_model::AisField::Course);
        target->course_over_ground_deg.set(pos.course_over_ground_deg.value, now_us);
    }
    if (pos.true_heading_deg.valid) {
        target->local(ship_data_model::AisField::Heading);
        target->true_heading_deg.set(pos.true_heading_deg.value, now_us);
    }
#ifndef ARDUINO
    target->last_dynamic_update_us = now_us;
    if (pos.rate_of_turn_deg_min.valid) {
        target->local(ship_data_model::AisField::Turn);
        target->rate_of_turn_deg_min.set(pos.rate_of_turn_deg_min.value, now_us);
    }
#endif
    if (pos.timestamp_s.valid) target->timestamp_s.set(pos.timestamp_s.value, now_us);
    target->local(ship_data_model::AisField::Class);
#ifndef ARDUINO
    target->class_known = true;
#endif
    target->class_b = class_b;
    target->last_seen_us = now_us;
}

void ais_update_legacy_target_from_position(const ship_data_model::AisPositionReportData<Real>& pos,
                                            ship_data_model::TrackedTargetData<Real>& target,
                                            uint64_t now_us,
                                            ship_data_model::SensorSource source) {
    set_source(target.source, source);
    if (pos.mmsi.valid) target.target_number.set(pos.mmsi.value, now_us);
    target.latitude_deg = pos.latitude_deg;
    target.longitude_deg = pos.longitude_deg;
    if (!pos.latitude_deg.valid || !pos.longitude_deg.valid)
        target.latitude_deg.valid = target.longitude_deg.valid = false;
    if (pos.speed_over_ground_kn.valid) target.speed_kn.set(pos.speed_over_ground_kn.value, now_us);
    if (pos.course_over_ground_deg.valid) {
        target.course_deg.set(pos.course_over_ground_deg.value, now_us);
        target.course_reference = 'T';
    }
    target.last_update_us = now_us;
}

bool ais_parse_position_report(const char* payload,
                               size_t payload_len,
                               const AisDecodedHeader& header,
                               uint64_t now_us,
                               ship_data_model::SensorSource source,
                               ship_data_model::AisPositionReportData<Real>& out,
                               ship_data_model::TrackedTargetData<Real>& legacy_target,
                               ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    out = {}; // an unavailable field must not inherit a previous MMSI's report
    ais_set_header_record(out, header, now_us, source);

    if (ais_message_type_is_class_a_position(header.message_type)) {
        const AisNavigationStatus nav_status = ais_navigation_status_from_int(static_cast<int32_t>(ais_get_u(payload, payload_len, 38, 4, ok)));
        const int32_t rot_raw = ais_get_s(payload, payload_len, 42, 8, ok);
        const int32_t sog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 50, 10, ok));
        const bool accuracy = ais_get_u(payload, payload_len, 60, 1, ok) != 0u;
        const int32_t lon_raw = ais_get_s(payload, payload_len, 61, 28, ok);
        const int32_t lat_raw = ais_get_s(payload, payload_len, 89, 27, ok);
        const int32_t cog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 116, 12, ok));
        const int32_t heading_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 128, 9, ok));
        const int32_t timestamp = static_cast<int32_t>(ais_get_u(payload, payload_len, 137, 6, ok));
        const AisManeuverIndicator maneuver = ais_maneuver_indicator_from_int(static_cast<int32_t>(ais_get_u(payload, payload_len, 143, 2, ok)));
        out.raim = ais_get_u(payload, payload_len, 148, 1, ok) != 0u;
        if (!ok) return false;
        out.navigation_status.set(nav_status, now_us);
        if (rot_raw != AIS_ROT_NOT_AVAILABLE) {
            const float signed_rot = static_cast<float>(rot_raw) / AIS_ROT_SCALE;
            const float rot_deg_min = signed_rot < 0.0f ? -(signed_rot * signed_rot) : signed_rot * signed_rot;
            out.rate_of_turn_deg_min.set(static_cast<Real>(rot_deg_min), now_us);
        }
        if (sog_raw < AIS_SOG_NOT_AVAILABLE) out.speed_over_ground_kn.set(static_cast<Real>(static_cast<float>(sog_raw) * AIS_TENTHS_SCALE), now_us);
        out.position_accuracy = accuracy;
        ship_data_model::Coordinate lon = 0.0;
        ship_data_model::Coordinate lat = 0.0;
        if (ais_position_deg(lon_raw, true, lon) && ais_position_deg(lat_raw, false, lat)) {
            out.longitude_deg.set(lon, now_us);
            out.latitude_deg.set(lat, now_us);
        }
        if (cog_raw < AIS_COG_NOT_AVAILABLE) out.course_over_ground_deg.set(static_cast<Real>(static_cast<float>(cog_raw) * AIS_TENTHS_SCALE), now_us);
        if (heading_raw < AIS_HEADING_NOT_AVAILABLE) out.true_heading_deg.set(static_cast<Real>(heading_raw), now_us);
        if (timestamp < AIS_TIMESTAMP_NOT_AVAILABLE_S) out.timestamp_s.set(timestamp, now_us);
        out.maneuver_indicator.set(maneuver, now_us);
    } else if (ais_message_type_is_class_b_position(header.message_type)) {
        const int32_t sog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 46, 10, ok));
        const bool accuracy = ais_get_u(payload, payload_len, 56, 1, ok) != 0u;
        const int32_t lon_raw = ais_get_s(payload, payload_len, 57, 28, ok);
        const int32_t lat_raw = ais_get_s(payload, payload_len, 85, 27, ok);
        const int32_t cog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 112, 12, ok));
        const int32_t heading_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 124, 9, ok));
        const int32_t timestamp = static_cast<int32_t>(ais_get_u(payload, payload_len, 133, 6, ok));
        out.raim = ais_get_u(payload, payload_len, 147, 1, ok) != 0u;
        if (!ok) return false;
        if (sog_raw < AIS_SOG_NOT_AVAILABLE) out.speed_over_ground_kn.set(static_cast<Real>(static_cast<float>(sog_raw) * AIS_TENTHS_SCALE), now_us);
        out.position_accuracy = accuracy;
        ship_data_model::Coordinate lon = 0.0;
        ship_data_model::Coordinate lat = 0.0;
        if (ais_position_deg(lon_raw, true, lon) && ais_position_deg(lat_raw, false, lat)) {
            out.longitude_deg.set(lon, now_us);
            out.latitude_deg.set(lat, now_us);
        }
        if (cog_raw < AIS_COG_NOT_AVAILABLE) out.course_over_ground_deg.set(static_cast<Real>(static_cast<float>(cog_raw) * AIS_TENTHS_SCALE), now_us);
        if (heading_raw < AIS_HEADING_NOT_AVAILABLE) out.true_heading_deg.set(static_cast<Real>(heading_raw), now_us);
        if (timestamp < AIS_TIMESTAMP_NOT_AVAILABLE_S) out.timestamp_s.set(timestamp, now_us);
    } else {
        return false;
    }
    out.last_update_us = now_us;
    ais_update_legacy_target_from_position(out, legacy_target, now_us, source);
    ais_update_target_from_position(target_table, out, ais_message_type_is_class_b_position(header.message_type), now_us, source);
    return true;
}

bool ais_parse_sar_aircraft_position(const char* payload,
                                     size_t payload_len,
                                     const AisDecodedHeader& header,
                                     uint64_t now_us,
                                     ship_data_model::SensorSource source,
                                     ship_data_model::AisSarAircraftPositionData<Real>& out,
                                     ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    const int32_t altitude = static_cast<int32_t>(ais_get_u(payload, payload_len, 38, 12, ok));
    const int32_t sog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 50, 10, ok));
    const bool accuracy = ais_get_u(payload, payload_len, 60, 1, ok) != 0u;
    const int32_t lon_raw = ais_get_s(payload, payload_len, 61, 28, ok);
    const int32_t lat_raw = ais_get_s(payload, payload_len, 89, 27, ok);
    const int32_t cog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 116, 12, ok));
    const int32_t timestamp = static_cast<int32_t>(ais_get_u(payload, payload_len, 128, 6, ok));
    const bool altitude_sensor = ais_get_u(payload, payload_len, 134, 1, ok) != 0u;
    const bool dte_not_ready = ais_get_u(payload, payload_len, 142, 1, ok) != 0u;
    const bool assigned_mode = ais_get_u(payload, payload_len, 143, 1, ok) != 0u;
    const bool raim = ais_get_u(payload, payload_len, 148, 1, ok) != 0u;
    if (!ok) return false;
    out = {}; // an unavailable field must not inherit a previous MMSI's report
    ais_set_header_record(out, header, now_us, source);
    if (altitude < AIS_ALTITUDE_NOT_AVAILABLE) out.altitude_m.set(altitude, now_us);
    if (sog_raw < AIS_SOG_NOT_AVAILABLE) out.speed_over_ground_kn.set(static_cast<Real>(static_cast<float>(sog_raw) * AIS_TENTHS_SCALE), now_us);
    out.position_accuracy = accuracy;
    ship_data_model::Coordinate lon = 0.0;
    ship_data_model::Coordinate lat = 0.0;
    if (ais_position_deg(lon_raw, true, lon) && ais_position_deg(lat_raw, false, lat)) {
        out.longitude_deg.set(lon, now_us);
        out.latitude_deg.set(lat, now_us);
    }
    if (cog_raw < AIS_COG_NOT_AVAILABLE) out.course_over_ground_deg.set(static_cast<Real>(static_cast<float>(cog_raw) * AIS_TENTHS_SCALE), now_us);
    if (timestamp < AIS_TIMESTAMP_NOT_AVAILABLE_S) out.timestamp_s.set(timestamp, now_us);
    out.altitude_sensor_barometric = altitude_sensor;
    out.dte_ready = !dte_not_ready;
    out.assigned_mode = assigned_mode;
    out.raim = raim;
    out.last_update_us = now_us;

    auto* target = ais_find_or_create_target(target_table, header.mmsi, now_us, source);
    if (target) {
        target->last_message_type.set(header.message_type, now_us);
        target->repeat_indicator.set(header.repeat_indicator, now_us);
        if (ais_commit_coordinates(out, *target, now_us)) target->stale = false;
        if (out.speed_over_ground_kn.valid) {
            target->local(ship_data_model::AisField::Speed);
            target->speed_over_ground_kn.set(out.speed_over_ground_kn.value, now_us);
        }
        if (out.course_over_ground_deg.valid) {
            target->local(ship_data_model::AisField::Course);
            target->course_over_ground_deg.set(out.course_over_ground_deg.value, now_us);
        }
        if (out.timestamp_s.valid) target->timestamp_s.set(out.timestamp_s.value, now_us);
        target->local(ship_data_model::AisField::Special);
        target->sar_aircraft = true;
    }
    return true;
}

bool ais_parse_base_station(const char* payload,
                            size_t payload_len,
                            const AisDecodedHeader& header,
                            uint64_t now_us,
                            ship_data_model::SensorSource source,
                            ship_data_model::AisBaseStationData<Real>& out,
                            ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    const int32_t year = static_cast<int32_t>(ais_get_u(payload, payload_len, 38, 14, ok));
    const int32_t month = static_cast<int32_t>(ais_get_u(payload, payload_len, 52, 4, ok));
    const int32_t day = static_cast<int32_t>(ais_get_u(payload, payload_len, 56, 5, ok));
    const int32_t hour = static_cast<int32_t>(ais_get_u(payload, payload_len, 61, 5, ok));
    const int32_t minute = static_cast<int32_t>(ais_get_u(payload, payload_len, 66, 6, ok));
    const int32_t second = static_cast<int32_t>(ais_get_u(payload, payload_len, 72, 6, ok));
    const bool accuracy = ais_get_u(payload, payload_len, 78, 1, ok) != 0u;
    const int32_t lon_raw = ais_get_s(payload, payload_len, 79, 28, ok);
    const int32_t lat_raw = ais_get_s(payload, payload_len, 107, 27, ok);
    const AisEpfdType epfd = ais_epfd_type_from_int(static_cast<int32_t>(ais_get_u(payload, payload_len, 134, 4, ok)));
    const bool raim = ais_get_u(payload, payload_len, 148, 1, ok) != 0u;
    if (!ok) return false;
    out = {}; // an unavailable field must not inherit a previous MMSI's report
    ais_set_header_record(out, header, now_us, source);
    out.year.set(year, now_us);
    out.month.set(month, now_us);
    out.day.set(day, now_us);
    out.hour.set(hour, now_us);
    out.minute.set(minute, now_us);
    out.second.set(second, now_us);
    out.position_accuracy = accuracy;
    ship_data_model::Coordinate lon = 0.0;
    ship_data_model::Coordinate lat = 0.0;
    if (ais_position_deg(lon_raw, true, lon) && ais_position_deg(lat_raw, false, lat)) {
        out.longitude_deg.set(lon, now_us);
        out.latitude_deg.set(lat, now_us);
    }
    out.epfd_type.set(epfd, now_us);
    out.raim = raim;
    out.last_update_us = now_us;

    auto* target = ais_find_or_create_target(target_table, header.mmsi, now_us, source);
    if (target) {
        target->last_message_type.set(header.message_type, now_us);
        target->repeat_indicator.set(header.repeat_indicator, now_us);
        if (ais_commit_coordinates(out, *target, now_us)) target->stale = false;
        target->local(ship_data_model::AisField::Special);
        target->base_station = true;
    }
    return true;
}

#ifndef ARDUINO
template<typename Report>
void ais_target_dimensions(ship_data_model::AisTargetData<Real>& target, const Report& report, uint64_t now_us) {
    // M.1371 encodes dimensions without a reference point as 0, L, 0, B.
    // Other incomplete pairs cannot replace an independent remote value.
    const bool dimensions_only = !report.dimension_to_bow_m.value && !report.dimension_to_port_m.value &&
                                 report.dimension_to_stern_m.value && report.dimension_to_starboard_m.value;
    auto assign = [&](auto& value, ship_data_model::AisField field, int32_t a, int32_t b) {
        if ((a && b) || dimensions_only) {
            target.local(field);
            value.set(static_cast<Real>(a + b), now_us);
        } else if (!target.remote(field)) value.valid = false;
    };
    assign(target.length_m, ship_data_model::AisField::Length,
           report.dimension_to_bow_m.value, report.dimension_to_stern_m.value);
    assign(target.beam_m, ship_data_model::AisField::Beam,
           report.dimension_to_port_m.value, report.dimension_to_starboard_m.value);
}
#endif

bool ais_parse_static_voyage(const char* payload,
                             size_t payload_len,
                             const AisDecodedHeader& header,
                             uint64_t now_us,
                             ship_data_model::SensorSource source,
                             ship_data_model::AisStaticVoyageData<Real>& out,
                             ship_data_model::TrackedTargetData<Real>& legacy_target,
                             ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    const int32_t ais_version = static_cast<int32_t>(ais_get_u(payload, payload_len, 38, 2, ok));
    const int32_t imo = static_cast<int32_t>(ais_get_u(payload, payload_len, 40, 30, ok));
    const AisShipType ship_type = static_cast<AisShipType>(ais_get_u(payload, payload_len, 232, 8, ok));
    const int32_t bow = static_cast<int32_t>(ais_get_u(payload, payload_len, 240, 9, ok));
    const int32_t stern = static_cast<int32_t>(ais_get_u(payload, payload_len, 249, 9, ok));
    const int32_t port = static_cast<int32_t>(ais_get_u(payload, payload_len, 258, 6, ok));
    const int32_t starboard = static_cast<int32_t>(ais_get_u(payload, payload_len, 264, 6, ok));
    const AisEpfdType epfd = ais_epfd_type_from_int(static_cast<int32_t>(ais_get_u(payload, payload_len, 270, 4, ok)));
    const int32_t eta_month = static_cast<int32_t>(ais_get_u(payload, payload_len, 274, 4, ok));
    const int32_t eta_day = static_cast<int32_t>(ais_get_u(payload, payload_len, 278, 5, ok));
    const int32_t eta_hour = static_cast<int32_t>(ais_get_u(payload, payload_len, 283, 5, ok));
    const int32_t eta_minute = static_cast<int32_t>(ais_get_u(payload, payload_len, 288, 6, ok));
    const int32_t draught_dm = static_cast<int32_t>(ais_get_u(payload, payload_len, 294, 8, ok));
    const bool dte_not_ready = ais_get_u(payload, payload_len, 422, 1, ok) != 0u;
    if (!ok) return false;
    ais_set_header_record(out, header, now_us, source);
    out.ais_version.set(ais_version, now_us);
    out.imo_number.set(imo, now_us);
    ais_copy_text(out.call_sign, sizeof(out.call_sign), payload, payload_len, 70, 7);
    ais_copy_text(out.vessel_name, sizeof(out.vessel_name), payload, payload_len, 112, 20);
    out.ship_type.set(ship_type, now_us);
    out.dimension_to_bow_m.set(bow, now_us);
    out.dimension_to_stern_m.set(stern, now_us);
    out.dimension_to_port_m.set(port, now_us);
    out.dimension_to_starboard_m.set(starboard, now_us);
    out.epfd_type.set(epfd, now_us);
    out.eta_month.set(eta_month, now_us);
    out.eta_day.set(eta_day, now_us);
    out.eta_hour.set(eta_hour, now_us);
    out.eta_minute.set(eta_minute, now_us);
    out.draught_m.set(static_cast<Real>(static_cast<float>(draught_dm) * AIS_TENTHS_SCALE), now_us);
    ais_copy_text(out.destination, sizeof(out.destination), payload, payload_len, 302, 20);
    out.dte_ready = !dte_not_ready;
    out.last_update_us = now_us;
    set_source(legacy_target.source, source);
    legacy_target.target_number.set(header.mmsi, now_us);
    nmea_copy_cstr(legacy_target.target_name, sizeof(legacy_target.target_name), out.vessel_name);
    legacy_target.last_update_us = now_us;

    auto* target = ais_find_or_create_target(target_table, header.mmsi, now_us, source);
    if (target) {
        target->last_message_type.set(header.message_type, now_us);
        target->repeat_indicator.set(header.repeat_indicator, now_us);
        if (out.ship_type.valid) {
            target->local(ship_data_model::AisField::ShipType);
            target->ship_type.set(out.ship_type.value, now_us);
        }
        if (imo > 0) target->imo_number.set(imo, now_us);
        else target->imo_number.valid = false;
#ifndef ARDUINO
        ais_target_dimensions(*target, out, now_us);
#endif
        target->name_input_id = input_id_;
        target->local(ship_data_model::AisField::Name);
        nmea_copy_cstr(target->vessel_name, sizeof(target->vessel_name), out.vessel_name);
        target->local(ship_data_model::AisField::CallSign);
        nmea_copy_cstr(target->call_sign, sizeof(target->call_sign), out.call_sign);
        target->local(ship_data_model::AisField::Destination);
        nmea_copy_cstr(target->destination, sizeof(target->destination), out.destination);
        target->last_static_update_us = now_us;
    }
    return true;
}

bool ais_parse_class_b_static(const char* payload,
                              size_t payload_len,
                              const AisDecodedHeader& header,
                              uint64_t now_us,
                              ship_data_model::SensorSource source,
                              ship_data_model::AisClassBStaticData<Real>& out,
                              ship_data_model::TrackedTargetData<Real>& legacy_target,
                              ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    const AisStaticDataPart part = ais_static_data_part_from_int(static_cast<int32_t>(ais_get_u(payload, payload_len, 38, 2, ok)));
    if (!ok) return false;
    ais_set_header_record(out, header, now_us, source);
    out.part_number.set(part, now_us);
    if (part == AIS_STATIC_DATA_PART_A) {
        ais_copy_text(out.vessel_name, sizeof(out.vessel_name), payload, payload_len, 40, 20);
        nmea_copy_cstr(legacy_target.target_name, sizeof(legacy_target.target_name), out.vessel_name);
    } else if (part == AIS_STATIC_DATA_PART_B) {
        const AisShipType ship_type = static_cast<AisShipType>(ais_get_u(payload, payload_len, 40, 8, ok));
        const int32_t bow = static_cast<int32_t>(ais_get_u(payload, payload_len, 132, 9, ok));
        const int32_t stern = static_cast<int32_t>(ais_get_u(payload, payload_len, 141, 9, ok));
        const int32_t port = static_cast<int32_t>(ais_get_u(payload, payload_len, 150, 6, ok));
        const int32_t starboard = static_cast<int32_t>(ais_get_u(payload, payload_len, 156, 6, ok));
        if (!ok) return false;
        out.ship_type.set(ship_type, now_us);
        ais_copy_text(out.vendor_id, sizeof(out.vendor_id), payload, payload_len, 48, 7);
        ais_copy_text(out.call_sign, sizeof(out.call_sign), payload, payload_len, 90, 7);
        out.dimension_to_bow_m.set(bow, now_us);
        out.dimension_to_stern_m.set(stern, now_us);
        out.dimension_to_port_m.set(port, now_us);
        out.dimension_to_starboard_m.set(starboard, now_us);
    }
    legacy_target.target_number.set(header.mmsi, now_us);
    set_source(legacy_target.source, source);
    legacy_target.last_update_us = now_us;
    out.last_update_us = now_us;

    auto* target = ais_find_or_create_target(target_table, header.mmsi, now_us, source);
    if (target) {
        target->last_message_type.set(header.message_type, now_us);
        target->repeat_indicator.set(header.repeat_indicator, now_us);
#ifndef ARDUINO
        // Auxiliary craft use these 30 bits for the mother ship MMSI.
        if (part == AIS_STATIC_DATA_PART_B && header.mmsi / 10000000 != 98)
            ais_target_dimensions(*target, out, now_us);
#endif
        if (part == AIS_STATIC_DATA_PART_B && out.ship_type.valid) {
            target->local(ship_data_model::AisField::ShipType);
            target->ship_type.set(out.ship_type.value, now_us);
        }
        if (part == AIS_STATIC_DATA_PART_A && out.vessel_name[0]) {
            target->name_input_id = input_id_;
            target->local(ship_data_model::AisField::Name);
            nmea_copy_cstr(target->vessel_name, sizeof(target->vessel_name), out.vessel_name);
        }
        if (part == AIS_STATIC_DATA_PART_B && out.call_sign[0]) {
            target->local(ship_data_model::AisField::CallSign);
            nmea_copy_cstr(target->call_sign, sizeof(target->call_sign), out.call_sign);
        }
        target->local(ship_data_model::AisField::Class);
#ifndef ARDUINO
        target->class_known = true;
#endif
        target->class_b = true;
        target->last_static_update_us = now_us;
    }
    return true;
}

bool ais_parse_aid_to_navigation(const char* payload,
                                 size_t payload_len,
                                 const AisDecodedHeader& header,
                                 uint64_t now_us,
                                 ship_data_model::SensorSource source,
                                 ship_data_model::AisAidToNavigationData<Real>& out,
                                 ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    const AisAidType aid_type = static_cast<AisAidType>(ais_get_u(payload, payload_len, 38, 5, ok));
    const bool accuracy = ais_get_u(payload, payload_len, 163, 1, ok) != 0u;
    const int32_t lon_raw = ais_get_s(payload, payload_len, 164, 28, ok);
    const int32_t lat_raw = ais_get_s(payload, payload_len, 192, 27, ok);
    const int32_t bow = static_cast<int32_t>(ais_get_u(payload, payload_len, 219, 9, ok));
    const int32_t stern = static_cast<int32_t>(ais_get_u(payload, payload_len, 228, 9, ok));
    const int32_t port = static_cast<int32_t>(ais_get_u(payload, payload_len, 237, 6, ok));
    const int32_t starboard = static_cast<int32_t>(ais_get_u(payload, payload_len, 243, 6, ok));
    const AisEpfdType epfd = ais_epfd_type_from_int(static_cast<int32_t>(ais_get_u(payload, payload_len, 249, 4, ok)));
    const int32_t timestamp = static_cast<int32_t>(ais_get_u(payload, payload_len, 253, 6, ok));
    const bool off_position = ais_get_u(payload, payload_len, 259, 1, ok) != 0u;
    const bool raim = ais_get_u(payload, payload_len, 268, 1, ok) != 0u;
    const bool virtual_aid = ais_get_u(payload, payload_len, 269, 1, ok) != 0u;
    const bool assigned_mode = ais_get_u(payload, payload_len, 270, 1, ok) != 0u;
    if (!ok) return false;
    out = {}; // an unavailable field must not inherit a previous MMSI's report
    ais_set_header_record(out, header, now_us, source);
    out.aid_type.set(aid_type, now_us);
    ais_copy_text(out.name, sizeof(out.name), payload, payload_len, 43, 20);
    out.position_accuracy = accuracy;
    ship_data_model::Coordinate lon = 0.0;
    ship_data_model::Coordinate lat = 0.0;
    if (ais_position_deg(lon_raw, true, lon) && ais_position_deg(lat_raw, false, lat)) {
        out.longitude_deg.set(lon, now_us);
        out.latitude_deg.set(lat, now_us);
    }
    out.dimension_to_bow_m.set(bow, now_us);
    out.dimension_to_stern_m.set(stern, now_us);
    out.dimension_to_port_m.set(port, now_us);
    out.dimension_to_starboard_m.set(starboard, now_us);
    out.epfd_type.set(epfd, now_us);
    if (timestamp < AIS_TIMESTAMP_NOT_AVAILABLE_S) out.timestamp_s.set(timestamp, now_us);
    out.off_position = off_position;
    out.raim = raim;
    out.virtual_aid = virtual_aid;
    out.assigned_mode = assigned_mode;
    out.last_update_us = now_us;

    auto* target = ais_find_or_create_target(target_table, header.mmsi, now_us, source);
    if (target) {
        target->last_message_type.set(header.message_type, now_us);
        target->repeat_indicator.set(header.repeat_indicator, now_us);
        target->aid_type.set(aid_type, now_us);
        if (ais_commit_coordinates(out, *target, now_us)) target->stale = false;
        target->name_input_id = input_id_;
        target->local(ship_data_model::AisField::Name);
        nmea_copy_cstr(target->vessel_name, sizeof(target->vessel_name), out.name);
        target->local(ship_data_model::AisField::Special);
        target->aid_to_navigation = true;
#ifndef ARDUINO
        target->virtual_aid.set(virtual_aid, now_us);
#endif
        target->last_static_update_us = now_us;
    }
    return true;
}

bool ais_parse_long_range_broadcast(const char* payload,
                                    size_t payload_len,
                                    const AisDecodedHeader& header,
                                    uint64_t now_us,
                                    ship_data_model::SensorSource source,
                                    ship_data_model::AisLongRangeBroadcastData<Real>& out,
                                    ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    const bool accuracy = ais_get_u(payload, payload_len, 38, 1, ok) != 0u;
    const bool raim = ais_get_u(payload, payload_len, 39, 1, ok) != 0u;
    const AisNavigationStatus nav_status = ais_navigation_status_from_int(static_cast<int32_t>(ais_get_u(payload, payload_len, 40, 4, ok)));
    const int32_t lon_raw = ais_get_s(payload, payload_len, 44, 18, ok);
    const int32_t lat_raw = ais_get_s(payload, payload_len, 62, 17, ok);
    const int32_t sog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 79, 6, ok));
    const int32_t cog_raw = static_cast<int32_t>(ais_get_u(payload, payload_len, 85, 9, ok));
    const bool gnss_status = ais_get_u(payload, payload_len, 94, 1, ok) != 0u;
    if (!ok) return false;
    out = {}; // an unavailable field must not inherit a previous MMSI's report
    ais_set_header_record(out, header, now_us, source);
    out.navigation_status.set(nav_status, now_us);
    out.position_accuracy = accuracy;
    out.raim = raim;
    ship_data_model::Coordinate lon = 0.0;
    ship_data_model::Coordinate lat = 0.0;
    if (ais_long_range_position_deg(lon_raw, true, lon) && ais_long_range_position_deg(lat_raw, false, lat)) {
        out.longitude_deg.set(lon, now_us);
        out.latitude_deg.set(lat, now_us);
    }
    if (sog_raw < AIS_LONG_RANGE_SOG_NOT_AVAILABLE) out.speed_over_ground_kn.set(static_cast<Real>(sog_raw), now_us);
    if (cog_raw < AIS_LONG_RANGE_COG_NOT_AVAILABLE) out.course_over_ground_deg.set(static_cast<Real>(cog_raw), now_us);
    out.gnss_position_status = gnss_status;
    out.last_update_us = now_us;

    auto* target = ais_find_or_create_target(target_table, header.mmsi, now_us, source);
    if (target) {
        target->last_message_type.set(header.message_type, now_us);
        target->repeat_indicator.set(header.repeat_indicator, now_us);
        target->local(ship_data_model::AisField::Status);
        target->navigation_status.set(nav_status, now_us);
        if (ais_commit_coordinates(out, *target, now_us)) target->stale = false;
        if (out.speed_over_ground_kn.valid) {
            target->local(ship_data_model::AisField::Speed);
            target->speed_over_ground_kn.set(out.speed_over_ground_kn.value, now_us);
        }
        if (out.course_over_ground_deg.valid) {
            target->local(ship_data_model::AisField::Course);
            target->course_over_ground_deg.set(out.course_over_ground_deg.value, now_us);
        }
    }
    return true;
}

bool ais_parse_safety_text(const char* payload,
                           size_t payload_len,
                           const AisDecodedHeader& header,
                           uint64_t now_us,
                           ship_data_model::SensorSource source,
                           ship_data_model::AisSafetyTextData<Real>& out,
                           ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    ais_set_header_record(out, header, now_us, source);
    if (header.message_type == AIS_MESSAGE_TYPE_ADDRESSED_SAFETY_RELATED_MESSAGE) {
        const int32_t sequence = static_cast<int32_t>(ais_get_u(payload, payload_len, 38, 2, ok));
        const int32_t destination = static_cast<int32_t>(ais_get_u(payload, payload_len, 40, 30, ok));
        const bool retransmit = ais_get_u(payload, payload_len, 70, 1, ok) != 0u;
        if (!ok) return false;
        out.sequence_number.set(sequence, now_us);
        out.destination_mmsi.set(destination, now_us);
        out.retransmit = retransmit;
        ais_copy_text(out.text, sizeof(out.text), payload, payload_len, 72, static_cast<uint8_t>((payload_len * 6u - 72u) / 6u));
    } else if (header.message_type == AIS_MESSAGE_TYPE_SAFETY_RELATED_BROADCAST_MESSAGE) {
        ais_copy_text(out.text, sizeof(out.text), payload, payload_len, 40, static_cast<uint8_t>((payload_len * 6u - 40u) / 6u));
    } else {
        return false;
    }
    ais_update_target_header(target_table, header, now_us, source);
#ifndef ARDUINO
    auto& target = target_table.targets[target_table.find(header.mmsi)];
    nmea_copy_cstr(target.safety_text, sizeof(target.safety_text), out.text);
    target.safety_us = now_us;
    target.safety_input_id = input_id_;
    target.safety_destination = header.message_type == AIS_MESSAGE_TYPE_ADDRESSED_SAFETY_RELATED_MESSAGE
        ? out.destination_mmsi.value : 0;
#endif
    out.last_update_us = now_us;
    return true;
}

bool ais_parse_binary_envelope(const char* payload,
                               size_t payload_len,
                               const AisDecodedHeader& header,
                               uint64_t now_us,
                               ship_data_model::SensorSource source,
                               ship_data_model::AisBinaryEnvelopeData<Real>& out,
                               ship_data_model::AisTargetTableData<Real>& target_table) {
    bool ok = true;
    ais_set_header_record(out, header, now_us, source);
    ais_update_target_header(target_table, header, now_us, source);
    const int32_t total_bits = static_cast<int32_t>(payload_len * 6u);

    if (header.message_type == AIS_MESSAGE_TYPE_BINARY_ADDRESSED_MESSAGE) {
        const int32_t sequence = static_cast<int32_t>(ais_get_u(payload, payload_len, 38, 2, ok));
        const int32_t destination = static_cast<int32_t>(ais_get_u(payload, payload_len, 40, 30, ok));
        const bool retransmit = ais_get_u(payload, payload_len, 70, 1, ok) != 0u;
        const int32_t dac = static_cast<int32_t>(ais_get_u(payload, payload_len, 72, 10, ok));
        const int32_t function_id = static_cast<int32_t>(ais_get_u(payload, payload_len, 82, 6, ok));
        if (!ok) return false;
        out.addressed = true;
        out.sequence_number.set(sequence, now_us);
        out.destination_mmsi.set(destination, now_us);
        out.retransmit = retransmit;
        out.dac.set(dac, now_us);
        out.function_id.set(function_id, now_us);
        out.payload_bit_count.set(total_bits > 88 ? total_bits - 88 : 0, now_us);
    } else if (header.message_type == AIS_MESSAGE_TYPE_BINARY_BROADCAST_MESSAGE) {
        const int32_t dac = static_cast<int32_t>(ais_get_u(payload, payload_len, 40, 10, ok));
        const int32_t function_id = static_cast<int32_t>(ais_get_u(payload, payload_len, 50, 6, ok));
        if (!ok) return false;
        out.addressed = false;
        out.dac.set(dac, now_us);
        out.function_id.set(function_id, now_us);
        out.payload_bit_count.set(total_bits > 56 ? total_bits - 56 : 0, now_us);
    } else if (header.message_type == AIS_MESSAGE_TYPE_SINGLE_SLOT_BINARY_MESSAGE) {
        const bool addressed = ais_get_u(payload, payload_len, 38, 1, ok) != 0u;
        const bool structured = ais_get_u(payload, payload_len, 39, 1, ok) != 0u;
        size_t offset = 40;
        out.addressed = addressed;
        out.structured = structured;
        if (addressed) {
            out.destination_mmsi.set(static_cast<int32_t>(ais_get_u(payload, payload_len, offset, 30, ok)), now_us);
            offset += 30;
        }
        if (structured) {
            out.dac.set(static_cast<int32_t>(ais_get_u(payload, payload_len, offset, 10, ok)), now_us);
            out.function_id.set(static_cast<int32_t>(ais_get_u(payload, payload_len, offset + 10, 6, ok)), now_us);
            offset += 16;
        }
        if (!ok) return false;
        out.payload_bit_count.set(total_bits > static_cast<int32_t>(offset) ? total_bits - static_cast<int32_t>(offset) : 0, now_us);
    } else if (header.message_type == AIS_MESSAGE_TYPE_MULTI_SLOT_BINARY_MESSAGE) {
        const bool addressed = ais_get_u(payload, payload_len, 38, 1, ok) != 0u;
        const bool structured = ais_get_u(payload, payload_len, 39, 1, ok) != 0u;
        size_t offset = 40;
        out.addressed = addressed;
        out.structured = structured;
        if (addressed) {
            out.destination_mmsi.set(static_cast<int32_t>(ais_get_u(payload, payload_len, offset, 30, ok)), now_us);
            offset += 30;
        }
        if (structured) {
            out.dac.set(static_cast<int32_t>(ais_get_u(payload, payload_len, offset, 10, ok)), now_us);
            out.function_id.set(static_cast<int32_t>(ais_get_u(payload, payload_len, offset + 10, 6, ok)), now_us);
            offset += 16;
        }
        if (!ok) return false;
        out.payload_bit_count.set(total_bits > static_cast<int32_t>(offset + 20u) ? total_bits - static_cast<int32_t>(offset + 20u) : 0, now_us);
    } else {
        return false;
    }
    out.last_update_us = now_us;
    return true;
}

bool apply_ais_vdm_vdo(const NmeaSentence& sentence,
                       ship_data_model::AisData<Real>& ais,
                       uint64_t now_us,
                       ship_data_model::SensorSource source) {
    if (sentence.field_count < 6) {
        last_error_ = "short AIS";
        return false;
    }

    int32_t fill_bits = 0;
    if (!parse_int32(sentence.field(5), fill_bits) || fill_bits < 0 || fill_bits > 5) {
        last_error_ = "bad AIS fill bits";
        return false;
    }

    const char* payload = nullptr;
    size_t payload_len = 0;
    if (sentence.fragment.is_fragmented) {
        if (!state_.ais_message.complete) return true;
        payload = state_.ais_message.text;
        payload_len = strlen(state_.ais_message.text);
    } else {
        payload = sentence.field(4).data;
        payload_len = sentence.field(4).length;
    }

    if (!ais_payload_valid(payload, payload_len)) {
        last_error_ = "bad AIS payload";
        return false;
    }
    const size_t payload_bits = payload_len * 6u;
    if (payload_bits <= static_cast<size_t>(fill_bits) || payload_bits - static_cast<size_t>(fill_bits) < 38u) {
        last_error_ = "short AIS payload";
        return false;
    }

    AisDecodedHeader header;
    if (!ais_decode_header(payload, payload_len, header)) {
        last_error_ = "bad AIS header";
        return false;
    }

    bool parsed = false;
    switch (header.message_type) {
    case AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_SCHEDULED:
    case AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_ASSIGNED:
    case AIS_MESSAGE_TYPE_POSITION_REPORT_CLASS_A_RESPONSE:
        parsed = ais_parse_position_report(payload, payload_len, header, now_us, source, ais.position_report, ais.tracked_target, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_BASE_STATION_REPORT:
    case AIS_MESSAGE_TYPE_UTC_DATE_RESPONSE:
        parsed = ais_parse_base_station(payload, payload_len, header, now_us, source, ais.base_station, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_STATIC_AND_VOYAGE_RELATED_DATA:
        parsed = ais_parse_static_voyage(payload, payload_len, header, now_us, source, ais.static_voyage, ais.tracked_target, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_BINARY_ADDRESSED_MESSAGE:
    case AIS_MESSAGE_TYPE_BINARY_BROADCAST_MESSAGE:
    case AIS_MESSAGE_TYPE_SINGLE_SLOT_BINARY_MESSAGE:
    case AIS_MESSAGE_TYPE_MULTI_SLOT_BINARY_MESSAGE:
        parsed = ais_parse_binary_envelope(payload, payload_len, header, now_us, source, ais.binary_envelope, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_SAR_AIRCRAFT_POSITION_REPORT:
        parsed = ais_parse_sar_aircraft_position(payload, payload_len, header, now_us, source, ais.sar_aircraft_position, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_ADDRESSED_SAFETY_RELATED_MESSAGE:
    case AIS_MESSAGE_TYPE_SAFETY_RELATED_BROADCAST_MESSAGE:
        parsed = ais_parse_safety_text(payload, payload_len, header, now_us, source, ais.safety_text, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_STANDARD_CLASS_B_POSITION_REPORT:
    case AIS_MESSAGE_TYPE_EXTENDED_CLASS_B_POSITION_REPORT:
        parsed = ais_parse_position_report(payload, payload_len, header, now_us, source, ais.class_b_position_report, ais.tracked_target, ais.targets);
        if (parsed && header.message_type == AIS_MESSAGE_TYPE_EXTENDED_CLASS_B_POSITION_REPORT) {
            set_source(ais.class_b_static.source, source);
            ais.class_b_static.message_type.set(header.message_type, now_us);
            ais.class_b_static.repeat_indicator.set(header.repeat_indicator, now_us);
            ais.class_b_static.mmsi.set(header.mmsi, now_us);
            ais_copy_text(ais.class_b_static.vessel_name, sizeof(ais.class_b_static.vessel_name), payload, payload_len, 143, 20);
            ais.class_b_static.last_update_us = now_us;
            auto* target = ais_find_or_create_target(ais.targets, header.mmsi, now_us, source);
            if (target) {
                target->name_input_id = input_id_;
                target->local(ship_data_model::AisField::Name);
                nmea_copy_cstr(target->vessel_name, sizeof(target->vessel_name), ais.class_b_static.vessel_name);
                target->local(ship_data_model::AisField::Class);
#ifndef ARDUINO
                target->class_known = true;
#endif
                target->class_b = true;
                target->last_static_update_us = now_us;
            }
        }
        break;
    case AIS_MESSAGE_TYPE_AID_TO_NAVIGATION_REPORT:
        parsed = ais_parse_aid_to_navigation(payload, payload_len, header, now_us, source, ais.aid_to_navigation, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_STATIC_DATA_REPORT:
        parsed = ais_parse_class_b_static(payload, payload_len, header, now_us, source, ais.class_b_static, ais.tracked_target, ais.targets);
        break;
    case AIS_MESSAGE_TYPE_LONG_RANGE_AIS_BROADCAST_MESSAGE:
        parsed = ais_parse_long_range_broadcast(payload, payload_len, header, now_us, source, ais.long_range_broadcast, ais.targets);
        break;
    default:
        last_error_ = "unsupported AIS message type";
        return false;
    }

    if (!parsed) {
        last_error_ = "bad AIS message fields";
        return false;
    }
    return true;
}
