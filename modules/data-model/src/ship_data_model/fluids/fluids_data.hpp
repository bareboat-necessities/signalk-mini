// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "../instance_table.hpp"

namespace ship_data_model {

#if defined(ARDUINO)
inline constexpr size_t TankCapacity = 6;
#else
inline constexpr size_t TankCapacity = 16;
#endif

// The first six values match the NMEA 2000 codes.
enum class TankType : uint8_t {
    fuel, fresh_water, waste_water, live_well, lubrication, black_water, bait_well
};

template<typename Real = float>
struct TankData : InstanceRecord<TankType> {
    InstanceValue<Real> level_ratio;
    InstanceValue<Real> capacity_m3;
    InstanceValue<Real> temperature_k;
};

template<typename Real = float>
struct FluidsData {
    InstanceTable<TankData<Real>, TankCapacity> tanks;
};

} // namespace ship_data_model
