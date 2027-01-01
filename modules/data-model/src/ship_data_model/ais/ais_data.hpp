// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "../core_data_types.hpp"

#if !defined(ARDUINO) && !defined(SIGNALK_MINI_FIXED_AIS)
#include <unordered_map>
#include <vector>
#endif

namespace ship_data_model {

#if defined(ARDUINO) || defined(SIGNALK_MINI_FIXED_AIS)
inline constexpr size_t AIS_TARGET_TABLE_CAPACITY = 16;
#else
#ifndef SIGNALK_MINI_AIS_CAPACITY
#define SIGNALK_MINI_AIS_CAPACITY 4096
#endif
inline constexpr size_t AIS_TARGET_TABLE_CAPACITY = SIGNALK_MINI_AIS_CAPACITY;
static_assert(AIS_TARGET_TABLE_CAPACITY > 0 && AIS_TARGET_TABLE_CAPACITY <= 64000, "Unsupported AIS snapshot size");
#endif
enum class AisEvent { Updated, Stale, Expired, Evicted };
static const uint8_t AIS_AREA_NOTICE_SUBAREA_CAPACITY = 4;
static const uint8_t AIS_DGNSS_PAYLOAD_PREFIX_BYTES = 32;

template<typename Real = float>
struct AisMessageHeaderData {
    Setting<SensorSource> source;
    Stamped<int32_t> message_type;
    Stamped<int32_t> repeat_indicator;
    Stamped<int32_t> mmsi;
};

template<typename Real = float>
struct TrackedTargetData {
    Setting<SensorSource> source;
    Stamped<int32_t> target_number;
    Stamped<Coordinate> latitude_deg;
    Stamped<Coordinate> longitude_deg;
    Stamped<Real> utc_time_s;
    Stamped<Real> distance_nmi;
    Stamped<Real> bearing_deg;
    char bearing_reference = 0;
    Stamped<Real> speed_kn;
    Stamped<Real> course_deg;
    char course_reference = 0;
    Stamped<Real> cpa_distance_nmi;
    Stamped<Real> tcpa_min;
    char distance_units = 0;
    char target_name[24] = {0};
    char target_status = 0;
    char reference_target = 0;
    Stamped<int32_t> label_target_number[8];
    char label[8][24] = {{0}};
    Stamped<int32_t> label_count;
    uint64_t last_update_us = 0;
};

enum class AisField : uint8_t {
    Position, Speed, Course, Heading, Turn, Status, Name, CallSign, Destination,
    ShipType, Length, Beam, Class, Special, Count
};

template<typename Real = float>
struct AisTargetData {
    // A remote update can replace just one member of a local position report.
    // Keep per-field ownership and timestamp watermarks, including after nulls.
#ifndef ARDUINO
    static constexpr size_t fields = static_cast<size_t>(AisField::Count);
    static_assert(fields <= 16, "AIS ownership mask overflow");
    int64_t utc_us[fields]{};
    uint8_t remote_id[fields]{};
    uint16_t remote_mask = 0;
    Stamped<Real> rate_of_turn_deg_min, length_m, beam_m;
    Stamped<Real> draught_m, altitude_m;
    Stamped<Real> antenna_from_bow_m, antenna_from_starboard_m;
    Stamped<int32_t> eta_month, eta_day, eta_hour, eta_minute;
    bool class_known = false, special_known = false;
    Stamped<bool> virtual_aid;
    char safety_text[96]{};
    uint64_t safety_us = 0;
    uint8_t safety_input_id = 0;
    int32_t safety_destination = 0; // zero for broadcast
    uint64_t last_dynamic_update_us = 0;
#endif
    bool remote(AisField field) const {
#ifndef ARDUINO
        return (remote_mask & (1u << static_cast<unsigned>(field))) != 0;
#else
        (void)field;
        return false;
#endif
    }
    bool local_speed() const { return speed_over_ground_kn.valid && !remote(AisField::Speed); }
    bool local_course() const { return course_over_ground_deg.valid && !remote(AisField::Course); }
    bool local_heading() const { return true_heading_deg.valid && !remote(AisField::Heading); }
    void local(AisField field) {
#ifndef ARDUINO
        remote_mask &= ~(1u << static_cast<unsigned>(field));
#else
        (void)field;
#endif
    }

    uint8_t input_id = 0;
    uint8_t position_input_id = 0;
    uint8_t name_input_id = 0;
    Setting<SensorSource> source;
    bool occupied = false;
    Stamped<int32_t> mmsi;
    Stamped<int32_t> last_message_type;
    Stamped<int32_t> repeat_indicator;
    Stamped<int32_t> navigation_status;
    Stamped<Coordinate> latitude_deg;
    Stamped<Coordinate> longitude_deg;
    Stamped<Real> speed_over_ground_kn;
    Stamped<Real> course_over_ground_deg;
    Stamped<Real> true_heading_deg;
    Stamped<int32_t> timestamp_s;
    Stamped<int32_t> ship_type;
    Stamped<int32_t> imo_number;
    Stamped<int32_t> aid_type;
    char vessel_name[24] = {0};
    char call_sign[8] = {0};
    char destination[24] = {0};
    bool position_accuracy = false;
    bool raim = false;
    bool class_b = false;
    bool base_station = false;
    bool aid_to_navigation = false;
    bool sar_aircraft = false;
    bool stale = false;
    uint64_t first_seen_us = 0;
    uint64_t last_seen_us = 0;
    uint64_t last_position_update_us = 0;
    uint64_t last_static_update_us = 0;
};

template<typename Real = float, size_t MaxTargets = AIS_TARGET_TABLE_CAPACITY>
struct AisTargetTableData {
    using Target = AisTargetData<Real>;
    using Observer = void (*)(void*, AisEvent, int32_t, uint64_t);
    Observer observer = nullptr;
    void* context = nullptr;
    int32_t last_slot = -1;
    uint32_t sequence = 0;
#if defined(ARDUINO) || defined(SIGNALK_MINI_FIXED_AIS)
    Target targets[MaxTargets]{};
    size_t slots() const { return MaxTargets; }
    int32_t find(int32_t mmsi) const {
        for (size_t i = 0; i < slots(); ++i)
            if (targets[i].occupied && targets[i].mmsi.value == mmsi) return static_cast<int32_t>(i);
        return -1;
    }
#else
    // Grow on demand. Keep the first slots addressable for direct model writers.
    std::vector<Target> targets = std::vector<Target>(MaxTargets < 4 ? MaxTargets : 4);
    std::unordered_map<int32_t, size_t> by_mmsi;
    size_t slots() const { return targets.size(); }
    int32_t find(int32_t mmsi) const {
        auto it = by_mmsi.find(mmsi);
        return it == by_mmsi.end() ? -1 : static_cast<int32_t>(it->second);
    }
#endif
    void notify(AisEvent event, int32_t mmsi, uint64_t now) {
        if (observer) observer(context, event, mmsi, now);
    }
    void release(size_t slot) {
#if !defined(ARDUINO) && !defined(SIGNALK_MINI_FIXED_AIS)
        by_mmsi.erase(targets[slot].mmsi.value);
#endif
        targets[slot] = Target{};
    }
    Target& touch(int32_t mmsi, uint64_t now) {
        const int32_t existing = find(mmsi);
        size_t slot = existing >= 0 ? static_cast<size_t>(existing) : slots();
        if (existing < 0) {
            if (static_cast<size_t>(target_count.value) < slots()) {
                slot = 0;
                while (slot < slots() && targets[slot].occupied) ++slot;
            }
#if !defined(ARDUINO) && !defined(SIGNALK_MINI_FIXED_AIS)
            if (slot == slots() && slots() < MaxTargets) targets.emplace_back();
#endif
            if (slot == slots()) {
                slot = 0;
                for (size_t i = 1; i < slots(); ++i)
                    if (targets[i].last_seen_us < targets[slot].last_seen_us) slot = i;
                notify(AisEvent::Evicted, targets[slot].mmsi.value, now);
                release(slot);
                replacement_count.set(replacement_count.value + 1, now);
                overflow_count.set(overflow_count.value + 1, now);
            } else {
                target_count.set(target_count.value + 1, now);
            }
#if !defined(ARDUINO) && !defined(SIGNALK_MINI_FIXED_AIS)
            by_mmsi[mmsi] = slot;
#endif
            targets[slot].occupied = true;
            targets[slot].first_seen_us = now;
            targets[slot].mmsi.set(mmsi, now);
        }
        last_slot = static_cast<int32_t>(slot);
        ++sequence;
        target_count.set(target_count.value, now);
        targets[slot].last_seen_us = now;
        return targets[slot];
    }
    Stamped<int32_t> target_count;
    Stamped<int32_t> replacement_count;
    Stamped<int32_t> overflow_count;
};

template<typename Real = float>
struct AisOwnVesselData : AisMessageHeaderData<Real> {
    uint8_t position_input_id = 0;
    bool valid = false;
    Stamped<int32_t> navigation_status;
    Stamped<Coordinate> latitude_deg;
    Stamped<Coordinate> longitude_deg;
    Stamped<Real> speed_over_ground_kn;
    Stamped<Real> course_over_ground_deg;
    Stamped<Real> true_heading_deg;
    Stamped<int32_t> timestamp_s;
    Stamped<int32_t> ship_type;
    Stamped<int32_t> imo_number;
    Stamped<int32_t> aid_type;
    char vessel_name[24] = {0};
    char call_sign[8] = {0};
    char destination[24] = {0};
    bool position_accuracy = false;
    bool raim = false;
    bool class_b = false;
    bool base_station = false;
    bool aid_to_navigation = false;
    bool sar_aircraft = false;
    uint64_t first_seen_us = 0;
    uint64_t last_seen_us = 0;
    uint64_t last_position_update_us = 0;
    uint64_t last_static_update_us = 0;
};

template<typename Real = float>
struct AisPositionReportData : AisMessageHeaderData<Real> {
    Stamped<int32_t> navigation_status;
    Stamped<Real> rate_of_turn_deg_min;
    Stamped<Real> speed_over_ground_kn;
    bool position_accuracy = false;
    Stamped<Coordinate> longitude_deg;
    Stamped<Coordinate> latitude_deg;
    Stamped<Real> course_over_ground_deg;
    Stamped<Real> true_heading_deg;
    Stamped<int32_t> timestamp_s;
    Stamped<int32_t> maneuver_indicator;
    bool raim = false;
    bool cs_unit = false;
    bool display = false;
    bool dsc = false;
    bool band = false;
    bool accepts_message_22 = false;
    bool assigned_mode = false;
    bool dte_ready = false;
    Stamped<int32_t> radio_status;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisSarAircraftPositionData : AisMessageHeaderData<Real> {
    Stamped<int32_t> altitude_m;
    Stamped<Real> speed_over_ground_kn;
    bool position_accuracy = false;
    Stamped<Coordinate> longitude_deg;
    Stamped<Coordinate> latitude_deg;
    Stamped<Real> course_over_ground_deg;
    Stamped<int32_t> timestamp_s;
    bool altitude_sensor_barometric = false;
    bool dte_ready = false;
    bool assigned_mode = false;
    bool raim = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisBaseStationData : AisMessageHeaderData<Real> {
    Stamped<int32_t> year;
    Stamped<int32_t> month;
    Stamped<int32_t> day;
    Stamped<int32_t> hour;
    Stamped<int32_t> minute;
    Stamped<int32_t> second;
    bool position_accuracy = false;
    Stamped<Coordinate> longitude_deg;
    Stamped<Coordinate> latitude_deg;
    Stamped<int32_t> epfd_type;
    bool raim = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisStaticVoyageData : AisMessageHeaderData<Real> {
    Stamped<int32_t> ais_version;
    Stamped<int32_t> imo_number;
    char call_sign[8] = {0};
    char vessel_name[24] = {0};
    Stamped<int32_t> ship_type;
    Stamped<int32_t> dimension_to_bow_m;
    Stamped<int32_t> dimension_to_stern_m;
    Stamped<int32_t> dimension_to_port_m;
    Stamped<int32_t> dimension_to_starboard_m;
    Stamped<int32_t> epfd_type;
    Stamped<int32_t> eta_month;
    Stamped<int32_t> eta_day;
    Stamped<int32_t> eta_hour;
    Stamped<int32_t> eta_minute;
    Stamped<Real> draught_m;
    char destination[24] = {0};
    bool dte_ready = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisClassBStaticData : AisMessageHeaderData<Real> {
    Stamped<int32_t> part_number;
    char vendor_id[8] = {0};
    char call_sign[8] = {0};
    char vessel_name[24] = {0};
    Stamped<int32_t> ship_type;
    Stamped<int32_t> dimension_to_bow_m;
    Stamped<int32_t> dimension_to_stern_m;
    Stamped<int32_t> dimension_to_port_m;
    Stamped<int32_t> dimension_to_starboard_m;
    Stamped<int32_t> epfd_type;
    bool dte_ready = false;
    bool assigned_mode = false;
    Stamped<int32_t> merge_mmsi;
    bool part_a_received = false;
    bool part_b_received = false;
    bool complete = false;
    uint64_t part_a_update_us = 0;
    uint64_t part_b_update_us = 0;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisAidToNavigationData : AisMessageHeaderData<Real> {
    Stamped<int32_t> aid_type;
    char name[40] = {0};
    char name_extension[16] = {0};
    Stamped<int32_t> name_extension_char_count;
    bool position_accuracy = false;
    Stamped<Coordinate> longitude_deg;
    Stamped<Coordinate> latitude_deg;
    Stamped<int32_t> dimension_to_bow_m;
    Stamped<int32_t> dimension_to_stern_m;
    Stamped<int32_t> dimension_to_port_m;
    Stamped<int32_t> dimension_to_starboard_m;
    Stamped<int32_t> epfd_type;
    Stamped<int32_t> timestamp_s;
    bool off_position = false;
    bool raim = false;
    bool virtual_aid = false;
    bool assigned_mode = false;
    bool name_extension_available = false;
    bool name_extension_valid = false;
    bool name_extension_truncated = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisLongRangeBroadcastData : AisMessageHeaderData<Real> {
    Stamped<int32_t> navigation_status;
    bool position_accuracy = false;
    bool raim = false;
    Stamped<Coordinate> longitude_deg;
    Stamped<Coordinate> latitude_deg;
    Stamped<Real> speed_over_ground_kn;
    Stamped<Real> course_over_ground_deg;
    bool gnss_position_status = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisSafetyTextData : AisMessageHeaderData<Real> {
    Stamped<int32_t> destination_mmsi;
    Stamped<int32_t> sequence_number;
    bool retransmit = false;
    char text[96] = {0};
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisBinaryEnvelopeData : AisMessageHeaderData<Real> {
    Stamped<int32_t> destination_mmsi;
    Stamped<int32_t> sequence_number;
    Stamped<int32_t> dac;
    Stamped<int32_t> function_id;
    Stamped<int32_t> payload_bit_count;
    bool addressed = false;
    bool structured = false;
    bool retransmit = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisBinaryApplicationData : AisMessageHeaderData<Real> {
    Stamped<int32_t> dac;
    Stamped<int32_t> function_id;
    Stamped<int32_t> payload_bit_count;
    Stamped<int32_t> payload_start_bit;
    Stamped<int32_t> first_payload_bits;
    Stamped<int32_t> decoded_field_count;
    Stamped<int32_t> quantity;
    Stamped<int32_t> cargo_code;
    Stamped<int32_t> cargo_subcode;
    Stamped<int32_t> cargo_amount;
    Stamped<int32_t> cargo_unit;
    Stamped<int32_t> link_id;
    Stamped<int32_t> notice_type;
    Stamped<int32_t> month;
    Stamped<int32_t> day;
    Stamped<int32_t> hour;
    Stamped<int32_t> minute;
    Stamped<int32_t> duration_min;
    Stamped<int32_t> subarea_count;
    Stamped<int32_t> subarea_shape[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<int32_t> subarea_scale_factor[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<Coordinate> subarea_longitude_deg[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<Coordinate> subarea_latitude_deg[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<int32_t> subarea_precision[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<int32_t> subarea_radius_m[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<int32_t> subarea_dimension_e_m[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<int32_t> subarea_dimension_n_m[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<int32_t> subarea_orientation_deg[AIS_AREA_NOTICE_SUBAREA_CAPACITY];
    Stamped<Coordinate> longitude_deg;
    Stamped<Coordinate> latitude_deg;
    Stamped<int32_t> wind_speed_kn;
    Stamped<int32_t> wind_gust_kn;
    Stamped<int32_t> wind_direction_deg;
    Stamped<int32_t> wind_gust_direction_deg;
    Stamped<Real> air_temperature_c;
    Stamped<int32_t> relative_humidity_pct;
    Stamped<Real> dew_point_c;
    Stamped<int32_t> air_pressure_hpa;
    Stamped<int32_t> air_pressure_tendency;
    Stamped<Real> horizontal_visibility_nmi;
    Stamped<Real> water_level_m;
    Stamped<int32_t> water_level_trend;
    Stamped<Real> surface_current_speed_kn;
    Stamped<int32_t> surface_current_direction_deg;
    Stamped<Real> wave_height_m;
    Stamped<int32_t> wave_period_s;
    Stamped<int32_t> wave_direction_deg;
    Stamped<Real> swell_height_m;
    Stamped<int32_t> swell_period_s;
    Stamped<int32_t> swell_direction_deg;
    Stamped<int32_t> sea_state;
    Stamped<Real> water_temperature_c;
    Stamped<int32_t> precipitation_type;
    Stamped<Real> salinity_ppt;
    Stamped<int32_t> ice_mm;
    char text[96] = {0};
    char application_label[32] = {0};
    bool known_application = false;
    bool addressed = false;
    bool structured = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisAcknowledgementData : AisMessageHeaderData<Real> {
    Stamped<int32_t> acknowledgement_count;
    Stamped<int32_t> destination_mmsi[4];
    Stamped<int32_t> sequence_number[4];
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisUtcInquiryData : AisMessageHeaderData<Real> {
    Stamped<int32_t> destination_mmsi;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisInterrogationData : AisMessageHeaderData<Real> {
    Stamped<int32_t> first_destination_mmsi;
    Stamped<int32_t> first_message_type;
    Stamped<int32_t> first_slot_offset;
    Stamped<int32_t> second_message_type;
    Stamped<int32_t> second_slot_offset;
    Stamped<int32_t> second_destination_mmsi;
    Stamped<int32_t> third_message_type;
    Stamped<int32_t> third_slot_offset;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisAssignmentCommandData : AisMessageHeaderData<Real> {
    Stamped<int32_t> assignment_count;
    Stamped<int32_t> destination_mmsi[2];
    Stamped<int32_t> offset[2];
    Stamped<int32_t> increment[2];
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisDataLinkManagementData : AisMessageHeaderData<Real> {
    Stamped<int32_t> reservation_count;
    Stamped<int32_t> slot_offset[4];
    Stamped<int32_t> slot_count[4];
    Stamped<int32_t> timeout_min[4];
    Stamped<int32_t> increment[4];
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisDgnssBroadcastData : AisMessageHeaderData<Real> {
    Stamped<Coordinate> longitude_deg;
    Stamped<Coordinate> latitude_deg;
    Stamped<int32_t> payload_bit_count;
    Stamped<int32_t> payload_start_bit;
    Stamped<int32_t> payload_byte_count;
    Stamped<int32_t> first_payload_bits;
    Stamped<int32_t> payload_prefix_byte_count;
    uint8_t payload_prefix[AIS_DGNSS_PAYLOAD_PREFIX_BYTES] = {0};
    bool payload_truncated = false;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisChannelManagementData : AisMessageHeaderData<Real> {
    Stamped<int32_t> channel_a;
    Stamped<int32_t> channel_b;
    Stamped<int32_t> txrx_mode;
    bool high_power = false;
    bool addressed = false;
    Stamped<Coordinate> northeast_lon_deg;
    Stamped<Coordinate> northeast_lat_deg;
    Stamped<Coordinate> southwest_lon_deg;
    Stamped<Coordinate> southwest_lat_deg;
    Stamped<int32_t> first_destination_mmsi;
    Stamped<int32_t> second_destination_mmsi;
    bool bandwidth_a_12_5khz = false;
    bool bandwidth_b_12_5khz = false;
    Stamped<int32_t> transitional_zone_size_nmi;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisGroupAssignmentCommandData : AisMessageHeaderData<Real> {
    Stamped<Coordinate> northeast_lon_deg;
    Stamped<Coordinate> northeast_lat_deg;
    Stamped<Coordinate> southwest_lon_deg;
    Stamped<Coordinate> southwest_lat_deg;
    Stamped<int32_t> station_type;
    Stamped<int32_t> ship_type;
    Stamped<int32_t> txrx_mode;
    Stamped<int32_t> report_interval;
    Stamped<int32_t> quiet_time_min;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisDataLinkStatusData {
    Setting<SensorSource> source;
    char station_id[24] = {0};
    char slot_status[16] = {0};
    char status_text[48] = {0};
    Stamped<int32_t> field_count;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisAddressedSafetyData {
    Setting<SensorSource> source;
    Stamped<int32_t> total_messages;
    Stamped<int32_t> message_number;
    char sequential_message_id[16] = {0};
    char destination_mmsi[16] = {0};
    char retransmit_flag = 0;
    char safety_text[72] = {0};
    Stamped<int32_t> field_count;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct AisData {
    TrackedTargetData<Real> tracked_target;
    AisOwnVesselData<Real> own_vessel;
    AisTargetTableData<Real> targets;
    AisPositionReportData<Real> position_report;
    AisPositionReportData<Real> class_b_position_report;
    AisSarAircraftPositionData<Real> sar_aircraft_position;
    AisBaseStationData<Real> base_station;
    AisStaticVoyageData<Real> static_voyage;
    AisClassBStaticData<Real> class_b_static;
    AisAidToNavigationData<Real> aid_to_navigation;
    AisLongRangeBroadcastData<Real> long_range_broadcast;
    AisSafetyTextData<Real> safety_text;
    AisBinaryEnvelopeData<Real> binary_envelope;
    AisBinaryApplicationData<Real> binary_application;
    AisAcknowledgementData<Real> acknowledgement;
    AisUtcInquiryData<Real> utc_inquiry;
    AisInterrogationData<Real> interrogation;
    AisAssignmentCommandData<Real> assignment_command;
    AisDataLinkManagementData<Real> data_link_management;
    AisDgnssBroadcastData<Real> dgnss_broadcast;
    AisChannelManagementData<Real> channel_management;
    AisGroupAssignmentCommandData<Real> group_assignment;
    AisDataLinkStatusData<Real> data_link_status;
    AisAddressedSafetyData<Real> addressed_safety;
};

template<typename Real, size_t MaxTargets>
int32_t ais_find_target_index(const AisTargetTableData<Real, MaxTargets>& table, int32_t mmsi) {
    return table.find(mmsi);
}

template<typename Real, size_t MaxTargets>
bool ais_clear_target(AisTargetTableData<Real, MaxTargets>& table, int32_t mmsi, uint64_t now_us) {
    const int32_t index = ais_find_target_index(table, mmsi);
    if (index < 0) return false;
    table.release(static_cast<size_t>(index));
    const int32_t count = table.target_count.valid ? table.target_count.value : 0;
    if (count > 0) table.target_count.set(count - 1, now_us);
    return true;
}

template<typename Real, size_t MaxTargets>
void ais_clear_targets(AisTargetTableData<Real, MaxTargets>& table) {
    const auto observer = table.observer;
    auto* context = table.context;
    table = AisTargetTableData<Real, MaxTargets>{};
    table.observer = observer;
    table.context = context;
}

template<typename Real, size_t MaxTargets>
int32_t ais_expire_targets_older_than(AisTargetTableData<Real, MaxTargets>& table,
                                     uint64_t cutoff_us,
                                     uint64_t now_us) {
    int32_t expired = 0;
    int32_t remaining = 0;
    for (size_t i = 0; i < table.slots(); ++i) {
        auto& target = table.targets[i];
        if (!target.occupied) continue;
        if (target.last_seen_us < cutoff_us) {
            table.notify(AisEvent::Expired, target.mmsi.value, now_us);
            table.release(i);
            ++expired;
        } else {
            ++remaining;
        }
    }
    table.target_count.set(remaining, now_us);
    return expired;
}

template<typename Real, size_t MaxTargets>
int32_t ais_mark_targets_stale_older_than(AisTargetTableData<Real, MaxTargets>& table,
                                         uint64_t cutoff_us,
                                         uint64_t now_us) {
    int32_t marked = 0;
    for (size_t i = 0; i < table.slots(); ++i) {
        auto& target = table.targets[i];
        if (!target.occupied || target.stale) continue;
        if ((target.last_position_update_us ? target.last_position_update_us : target.last_seen_us) < cutoff_us) {
            target.stale = true;
            table.notify(AisEvent::Stale, target.mmsi.value, now_us);
            ++marked;
        }
    }
    return marked;
}

template<typename Real>
int32_t ais_find_target_index(const AisTargetTableData<Real>& table, int32_t mmsi) {
    return ais_find_target_index<Real, AIS_TARGET_TABLE_CAPACITY>(table, mmsi);
}

template<typename Real>
bool ais_clear_target(AisTargetTableData<Real>& table, int32_t mmsi, uint64_t now_us) {
    return ais_clear_target<Real, AIS_TARGET_TABLE_CAPACITY>(table, mmsi, now_us);
}

template<typename Real>
void ais_clear_targets(AisTargetTableData<Real>& table) {
    ais_clear_targets<Real, AIS_TARGET_TABLE_CAPACITY>(table);
}

template<typename Real>
int32_t ais_expire_targets_older_than(AisTargetTableData<Real>& table, uint64_t cutoff_us, uint64_t now_us) {
    return ais_expire_targets_older_than<Real, AIS_TARGET_TABLE_CAPACITY>(table, cutoff_us, now_us);
}

template<typename Real>
int32_t ais_mark_targets_stale_older_than(AisTargetTableData<Real>& table, uint64_t cutoff_us, uint64_t now_us) {
    return ais_mark_targets_stale_older_than<Real, AIS_TARGET_TABLE_CAPACITY>(table, cutoff_us, now_us);
}

} // namespace ship_data_model
