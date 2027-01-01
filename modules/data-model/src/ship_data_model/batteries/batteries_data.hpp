// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "../instance_table.hpp"

namespace ship_data_model {

#if defined(ARDUINO)
inline constexpr size_t BatteryCapacity = 4;
#else
inline constexpr size_t BatteryCapacity = 16;
#endif

// Values match the NMEA 2000 codes.
enum class BatteryType : uint8_t { flooded, gel, agm };
enum class BatteryChemistry : uint8_t { lead, lithium, nicd, zno, nimh };

template<typename Real = float>
struct BatteryData : InstanceRecord<> {
    InstanceValue<Real> voltage_v;
    InstanceValue<Real> current_a; // positive while charging
    InstanceValue<Real> temperature_k;
    InstanceValue<Real> state_of_charge_ratio;
    InstanceValue<Real> state_of_health_ratio;
    InstanceValue<Real> time_remaining_s;
    InstanceValue<Real> ripple_voltage_v;
    InstanceValue<Real> nominal_voltage_v;
    InstanceValue<Real> nominal_capacity_c; // coulomb
    InstanceValue<BatteryType> type;
    InstanceValue<BatteryChemistry> chemistry;
};

template<typename Real = float>
struct BatteriesData {
    InstanceTable<BatteryData<Real>, BatteryCapacity> banks;
};

} // namespace ship_data_model
