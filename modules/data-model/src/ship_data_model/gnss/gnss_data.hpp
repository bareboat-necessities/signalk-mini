// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include "../core_data_types.hpp"

namespace ship_data_model {

#if defined(ARDUINO)
inline constexpr size_t DefaultGnssSkyViewCapacity = 24;
#else
inline constexpr size_t DefaultGnssSkyViewCapacity = 64;
#endif

inline constexpr int64_t DayUs = 86400000000LL;

inline int days_in_month(int year, int month) {
    constexpr int lengths[] = {31,28,31,30,31,30,31,31,30,31,30,31};
    if (month < 1 || month > 12) return 0;
    return lengths[month - 1] + (month == 2 && year % 4 == 0 && (year % 100 != 0 || year % 400 == 0));
}

inline bool valid_date(int year, int month, int day) {
    return year >= 1970 && year <= 9999 && day >= 1 && day <= days_in_month(year, month);
}

inline int64_t midnight_us(int year, int month, int day) {
    const int y = year - 1;
    int days = (year - 1970) * 365 + y / 4 - y / 100 + y / 400 - 477 + day - 1;
    for (int m = 1; m < month; ++m) days += days_in_month(year, m);
    return days * DayUs;
}

template<typename Real = float>
struct GnssSatelliteObservation {
    int16_t satellite_id = -1;
    int16_t system_id = -1;
    int16_t signal_id = -1;

    Real elevation_deg{};
    Real azimuth_true_deg{};
    Real cn0_db_hz{};

    bool satellite_id_valid = false;
    bool elevation_valid = false;
    bool azimuth_valid = false;
    bool cn0_valid = false;
    bool used = false;
    bool healthy = false;
    bool differential_corrections = false;
};

template<typename Real = float, size_t Capacity = DefaultGnssSkyViewCapacity>
struct GnssSkyViewData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};

    Stamped<int32_t> satellites_in_view;
    Stamped<int32_t> satellites_used;
    GnssSatelliteObservation<Real> observations[Capacity]{};
    uint16_t observation_count = 0;
    bool complete = false;
    uint32_t sequence = 0;
    uint64_t last_update_us = 0;

    static constexpr size_t capacity() { return Capacity; }

    void clear_observations() {
        for (size_t i = 0; i < Capacity; ++i) observations[i] = GnssSatelliteObservation<Real>{};
        observation_count = 0;
        complete = false;
    }
};

// Values match the NMEA 2000 codes.
enum class GnssSystem : uint8_t {
    gps, glonass, gps_glonass, gps_sbas, gps_sbas_glonass, chayka, integrated, surveyed, galileo
};
enum class GnssIntegrity : uint8_t { unchecked, safe, caution, unsafe };

template<typename Real = float>
struct GnssData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    RangeSetting<Real> rate_hz;

    Stamped<double> timestamp_s; // UTC seconds since midnight, independent of Real
    Stamped<int64_t> utc_us;     // Unix microseconds, only when the date is known
    Stamped<int64_t> position_utc_us; // epoch of the coordinate pair
    Stamped<int32_t> date_day;
    Stamped<int32_t> date_month;
    Stamped<int32_t> date_year;
    void set_time(double seconds, uint64_t now, int year = 0, int month = 0, int day = 0) {
        const bool dated = valid_date(year, month, day);
        int64_t us = static_cast<int64_t>(seconds * 1e6 + (seconds < 0 ? -0.5 : 0.5));
        if (us < 0) {
            us += DayUs;
            if (dated && --day == 0) {
                if (--month == 0) { month = 12; --year; }
                day = days_in_month(year, month);
            }
        } else if (us >= DayUs) {
            us -= DayUs;
            if (dated && ++day > days_in_month(year, month)) {
                day = 1;
                if (++month > 12) { month = 1; ++year; }
            }
        }
        timestamp_s.set(us / 1e6, now);
        if (dated) {
            date_year.set(year, now);
            date_month.set(month, now);
            date_day.set(day, now);
            utc_us.set(midnight_us(year, month, day) + us, now);
        } else {
            date_year.valid = date_month.valid = date_day.valid = utc_us.valid = false;
        }
    }

    void lose_fix(uint64_t now) {
        fix_valid.set(false, now);
        fix_quality.set(0, now);
        fix_lat_deg.valid = fix_lon_deg.valid = fix_alt_hae_m.valid = position_utc_us.valid = false;
        last_update_us = now;
    }

    Stamped<int32_t> local_zone_hours;
    Stamped<int32_t> local_zone_minutes;
    Stamped<Real> track_deg;
    Stamped<Real> track_magnetic_deg;
    Stamped<Real> speed_kn;
    Stamped<Real> vertical_speed_m_s;

    Stamped<Coordinate> fix_lat_deg;
    Stamped<Coordinate> fix_lon_deg;
    Stamped<Real> fix_alt_msl_m;
    Stamped<Real> fix_alt_hae_m;
    Stamped<int32_t> fix_quality;
    Stamped<int32_t> fix_type;
    Stamped<bool> fix_valid;
    char fix_mode_indicator[8] = {0};
    char navigational_status = 0;
    char mode_indicator = 0;
    Stamped<int32_t> system_id;
    Stamped<int32_t> signal_id;
    Stamped<GnssSystem> gnss_system;
    Stamped<GnssIntegrity> integrity;
    Stamped<int32_t> satellites_used;
    Stamped<Real> hdop;
    Stamped<Real> geoidal_separation_m;
    Stamped<Real> dgps_age_s;
    Stamped<int32_t> dgps_station_id;
    bool has_fix_json = false;

    Stamped<Real> leeway_ground_deg;
    Stamped<Real> compass_error_deg;
    Stamped<Real> declination_deg;
    Setting<int32_t> alignment_counter;

    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssAlmanacData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    Stamped<int32_t> total_messages;
    Stamped<int32_t> message_number;
    Stamped<int32_t> satellite_prn;
    Stamped<int32_t> gnss_week;
    Stamped<int32_t> sv_health;
    Stamped<Real> eccentricity;
    Stamped<Real> reference_time_s;
    Stamped<Real> inclination_rad;
    Stamped<Real> right_ascension_rate_rad_s;
    Stamped<Real> sqrt_semi_major_axis;
    Stamped<Real> argument_of_perigee_rad;
    Stamped<Real> longitude_ascension_node_rad;
    Stamped<Real> mean_anomaly_rad;
    Stamped<Real> clock_f0_s;
    Stamped<Real> clock_f1_s_s;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssFaultDetectionData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    Stamped<Real> utc_time_s;
    Stamped<Real> expected_error_lat_m;
    Stamped<Real> expected_error_lon_m;
    Stamped<Real> expected_error_alt_m;
    Stamped<int32_t> failed_satellite_prn;
    Stamped<Real> missed_detection_probability;
    Stamped<Real> failed_satellite_bias_m;
    Stamped<Real> failed_satellite_bias_stddev_m;
    Stamped<int32_t> system_id;
    Stamped<int32_t> signal_id;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssFixAccuracyData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    Stamped<Real> utc_time_s;
    char mode_indicator = 0;
    char status = 0;
    Stamped<Real> horizontal_accuracy_m;
    Stamped<Real> vertical_accuracy_m;
    Stamped<Real> speed_accuracy_m_s;
    Stamped<Real> track_accuracy_deg;
    Stamped<Real> time_accuracy_s;
    Stamped<Real> semi_major_accuracy_m;
    Stamped<Real> semi_minor_accuracy_m;
    Stamped<Real> semi_major_orientation_deg;
    Stamped<Real> gdop;
    Stamped<Real> pdop;
    Stamped<Real> tdop;
    Stamped<Real> hdop;
    Stamped<Real> vdop;
    Stamped<Real> north_dop;
    Stamped<Real> east_dop;
    Stamped<int32_t> system_id;
    Stamped<int32_t> signal_id;
    Stamped<int32_t> field_count;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssRangeResidualData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    Stamped<Real> utc_time_s;
    Stamped<int32_t> mode;
    Stamped<Real> satellite_residual_m[12];
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssNoiseStatisticsData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    Stamped<Real> utc_time_s;
    Stamped<Real> rms_range_stddev_m;
    Stamped<Real> semi_major_stddev_m;
    Stamped<Real> semi_minor_stddev_m;
    Stamped<Real> semi_major_orientation_deg;
    Stamped<Real> latitude_error_stddev_m;
    Stamped<Real> longitude_error_stddev_m;
    Stamped<Real> altitude_error_stddev_m;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssDopActiveSatellitesData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    char selection_mode = 0;
    Stamped<int32_t> fix_mode;
    Stamped<int32_t> satellite_prn[12];
    Stamped<Real> gdop;
    Stamped<Real> pdop;
    Stamped<Real> tdop;
    Stamped<Real> hdop;
    Stamped<Real> vdop;
    Stamped<Real> north_dop;
    Stamped<Real> east_dop;
    Stamped<int32_t> system_id;
    Stamped<int32_t> signal_id;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssSatellitesInViewData {
    Setting<SensorSource> source;
    char talker_id[3] = {0};
    Stamped<int32_t> total_messages;
    Stamped<int32_t> message_number;
    Stamped<int32_t> satellites_in_view;
    Stamped<int32_t> satellite_prn[4];
    Stamped<Real> elevation_deg[4];
    Stamped<Real> azimuth_true_deg[4];
    Stamped<Real> snr_db[4];
    Stamped<int32_t> system_id;
    Stamped<int32_t> signal_id;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct GnssModelData {
    GnssData<Real> fix;
    GnssAlmanacData<Real> almanac;
    GnssFaultDetectionData<Real> fault_detection;
    GnssFixAccuracyData<Real> fix_accuracy;
    GnssRangeResidualData<Real> range_residual;
    GnssNoiseStatisticsData<Real> noise_statistics;
    GnssDopActiveSatellitesData<Real> dop_active_satellites;
    GnssSatellitesInViewData<Real> satellites_in_view;
    GnssSkyViewData<Real> sky_view;
};

} // namespace ship_data_model
