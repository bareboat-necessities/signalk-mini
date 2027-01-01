// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "../core_data_types.hpp"

namespace ship_data_model {

template<typename Real = float>
struct WindSensorData {
    Setting<SensorSource> source;
    Stamped<Real> direction_deg;
    Stamped<Real> direction_magnetic_deg;
    Stamped<Real> filtered_direction_deg;
    Stamped<Real> speed_kn;
    Stamped<Real> speed_m_s;
    Stamped<Real> filtered_speed_kn;
    RangeSetting<Real> filter_constant_0_1;
    Stamped<Real> filter_factor_0_1;
    uint64_t last_update_us = 0;
};

template<typename Real = float>
struct WindData {
    WindSensorData<Real> apparent;
    WindSensorData<Real> truewind;
    Stamped<Real> true_angle_deg; // signed angle relative to the bow
    Stamped<Real> speed_over_ground_kn; // wind relative to the ground, not to the water
    WindSensorData<Real> surface;
};

// Values match the NMEA 2000 codes.
enum class WaterSpeedReference : uint8_t { paddle_wheel, pitot_tube, doppler, correlation, electromagnetic };

template<typename Real = float>
struct SeaData {
    Setting<SensorSource> source;
    Setting<SensorSource> leeway_source;
    Setting<SensorSource> depth_source;
    Stamped<Real> speed_kn;
    Stamped<Real> longitudinal_water_speed_kn;
    Stamped<Real> transverse_water_speed_kn;
    char water_speed_status = 0;
    Stamped<WaterSpeedReference> water_speed_reference;
    Stamped<Real> longitudinal_ground_speed_kn;
    Stamped<Real> transverse_ground_speed_kn;
    char ground_speed_status = 0;
    Stamped<Real> speed_parallel_to_wind_kn;
    Stamped<Real> speed_parallel_to_wind_m_s;
    Stamped<Real> leeway_deg;
    Stamped<Real> current_speed_kn;
    Stamped<Real> current_direction_deg;
    Stamped<Real> current_direction_magnetic_deg;
    Stamped<Real> depth_m;
    Stamped<Real> depth_below_keel_m;
    Stamped<Real> depth_below_surface_m;
    Stamped<Real> depth_offset_m;
    Stamped<Real> transducer_to_keel_m;
    Stamped<Real> temperature_c;
    uint64_t last_update_us = 0;
};

} // namespace ship_data_model
