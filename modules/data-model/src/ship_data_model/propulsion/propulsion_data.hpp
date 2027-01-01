// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "../core_data_types.hpp"
#include "../instance_table.hpp"

namespace ship_data_model {

#if defined(ARDUINO)
inline constexpr size_t EngineCapacity = 2;
#else
inline constexpr size_t EngineCapacity = 8;
#endif

template<typename Real = float>
struct RevolutionsData {
    Setting<SensorSource> source;
    char source_type = 0;
    Stamped<int32_t> number;
    Stamped<Real> speed_rpm;
    Stamped<Real> propeller_pitch_percent;
    char status = 0;
    uint64_t last_update_us = 0;
};

// Values match the NMEA 2000 codes.
enum class TransmissionGear : uint8_t { forward, neutral, reverse };

template<typename Real = float>
struct TransmissionData {
    InstanceValue<TransmissionGear> gear;
    InstanceValue<Real> oil_pressure_pa;
    InstanceValue<Real> oil_temperature_k;
    InstanceValue<uint8_t> status; // NMEA 2000 discrete status bits
};

template<typename Real = float>
struct EngineTripData {
    InstanceValue<Real> fuel_used_m3;
    InstanceValue<Real> average_fuel_rate_m3_s;
    InstanceValue<Real> economy_fuel_rate_m3_s;
    InstanceValue<Real> instantaneous_economy_m3_s;
};

// Instance 0 is the only engine or the port engine, 1 is starboard.
template<typename Real = float>
struct EngineData : InstanceRecord<> {
    InstanceValue<Real> speed_hz;
    InstanceValue<Real> boost_pressure_pa;
    InstanceValue<Real> trim_ratio;
    InstanceValue<Real> oil_pressure_pa;
    InstanceValue<Real> oil_temperature_k;
    InstanceValue<Real> temperature_k;
    InstanceValue<Real> coolant_pressure_pa;
    InstanceValue<Real> exhaust_temperature_k;
    InstanceValue<Real> alternator_voltage_v;
    InstanceValue<Real> fuel_rate_m3_s;
    InstanceValue<Real> fuel_pressure_pa;
    InstanceValue<Real> run_time_s;
    InstanceValue<Real> load_ratio;
    InstanceValue<Real> torque_ratio;
    InstanceValue<uint16_t> status_1; // NMEA 2000 discrete status bits
    InstanceValue<uint16_t> status_2;
    TransmissionData<Real> transmission;
    EngineTripData<Real> trip;
};

template<typename Real = float>
struct PropulsionData {
    RevolutionsData<Real> revolutions; // NMEA 0183 RPM and SeaTalk
    InstanceTable<EngineData<Real>, EngineCapacity> engines;
};

} // namespace ship_data_model
