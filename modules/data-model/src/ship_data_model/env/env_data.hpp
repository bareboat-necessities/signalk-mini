// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "../core_data_types.hpp"
#include "../instance_table.hpp"

namespace ship_data_model {

#if defined(ARDUINO)
inline constexpr size_t EnvironmentZoneCapacity = 6;
#else
inline constexpr size_t EnvironmentZoneCapacity = 16;
#endif

// Where a numbered environment sensor is. Outside air and sea water have single
// values in EnvData and SeaData.
enum class EnvironmentZone : uint8_t {
    inside, engine_room, main_cabin, refrigerator, freezer, heating,
    water, steam, compressed_air, hydraulic, filter
};

template<typename Real = float>
struct ZoneEnvData : InstanceRecord<EnvironmentZone> {
    InstanceValue<Real> temperature_k;
    InstanceValue<Real> set_temperature_k;
    InstanceValue<Real> relative_humidity_ratio;
    InstanceValue<Real> pressure_pa;

    // Named rooms have one Signal K path, whatever the sensor instance is.
    static uint8_t key(EnvironmentZone zone, uint8_t instance) {
        return zone >= EnvironmentZone::engine_room && zone <= EnvironmentZone::heating ? 0 : instance;
    }
};

template<typename Real = float>
struct EnvData {
    Setting<SensorSource> source;
    Stamped<Real> barometric_pressure_inhg;
    Stamped<Real> barometric_pressure_bar;
    Stamped<Real> air_temperature_c;
    Stamped<Real> relative_humidity_percent;
    Stamped<Real> absolute_humidity_percent;
    Stamped<Real> dew_point_c;
    Stamped<Real> apparent_wind_chill_c;
    Stamped<Real> theoretical_wind_chill_c;
    Stamped<Real> heat_index_c;
    InstanceTable<ZoneEnvData<Real>, EnvironmentZoneCapacity> zones;
    uint64_t last_update_us = 0;
};

} // namespace ship_data_model
