// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "../instance_table.hpp"

namespace ship_data_model {

#if defined(ARDUINO)
inline constexpr size_t ChargerCapacity = 2;
inline constexpr size_t InverterCapacity = 2;
inline constexpr size_t ConverterCapacity = 2;
inline constexpr size_t AcBusCapacity = 1;
inline constexpr size_t DcSourceCapacity = 2;
inline constexpr size_t SwitchBankCapacity = 2;
#else
inline constexpr size_t ChargerCapacity = 8;
inline constexpr size_t InverterCapacity = 8;
inline constexpr size_t ConverterCapacity = 8;
inline constexpr size_t AcBusCapacity = 8;
inline constexpr size_t DcSourceCapacity = 8;
inline constexpr size_t SwitchBankCapacity = 8;
#endif
inline constexpr size_t AcPhaseCount = 3;
inline constexpr size_t SwitchesPerBank = 28;

// Values match the NMEA 2000 codes.
enum class ChargerState : uint8_t {
    not_charging, bulk, absorption, overcharge, equalise,
    float_charge, no_float, constant_vi, disabled, fault
};
enum class ChargerMode : uint8_t { standalone, primary, secondary, echo };
enum class InverterState : uint8_t { invert, ac_passthru, load_sense, fault, disabled };
enum class ConverterState : uint8_t {
    off, low_power, fault, bulk, absorption, float_charge,
    storage, equalize, pass_through, inverting, assisting
};
enum class ConditionState : uint8_t { good, warning, error };

template<typename Real = float>
struct ChargerData : InstanceRecord<> {
    InstanceValue<ChargerState> operating_state;
    InstanceValue<ChargerMode> mode;
    InstanceValue<bool> enabled;
    InstanceValue<bool> equalization_pending;
    InstanceValue<Real> equalization_time_remaining_s;
};

template<typename Real = float>
struct AcPhaseData {
    InstanceValue<Real> voltage_v; // line to neutral
    InstanceValue<Real> current_a;
    InstanceValue<Real> frequency_hz;
    InstanceValue<Real> breaker_current_a;
    InstanceValue<Real> real_power_w;
    InstanceValue<Real> reactive_power_var;
    InstanceValue<Real> power_factor;
};

template<typename Real = float>
struct InverterData : InstanceRecord<> {
    InstanceValue<InverterState> operating_state;
    InstanceValue<bool> enabled;
    AcPhaseData<Real> ac[AcPhaseCount];
};

// A combined charger and inverter.
struct ConverterData : InstanceRecord<> {
    InstanceValue<ConverterState> operating_state;
    InstanceValue<ConditionState> temperature;
    InstanceValue<ConditionState> overload;
    InstanceValue<ConditionState> low_dc_voltage;
    InstanceValue<ConditionState> ripple;
};

// An AC input or bus, such as shore power or a generator.
template<typename Real = float>
struct AcBusData : InstanceRecord<> {
    AcPhaseData<Real> phase[AcPhaseCount];
};

template<typename Real = float>
struct DcSourceData : InstanceRecord<> {
    InstanceValue<Real> voltage_v;
    InstanceValue<Real> current_a;
};

// Bit 0 is switch 1. A bit in `on` counts only when it is also set in `known`.
struct SwitchStates {
    uint32_t known = 0;
    uint32_t on = 0;
};

struct SwitchBankData : InstanceRecord<> {
    InstanceValue<SwitchStates> states;
};

template<typename Real = float>
struct ElectricalData {
    InstanceTable<ChargerData<Real>, ChargerCapacity> chargers;
    InstanceTable<InverterData<Real>, InverterCapacity> inverters;
    InstanceTable<ConverterData, ConverterCapacity> converters;
    InstanceTable<AcBusData<Real>, AcBusCapacity> ac_buses;
    InstanceTable<DcSourceData<Real>, DcSourceCapacity> dc_sources;
    InstanceTable<SwitchBankData, SwitchBankCapacity> switch_banks;
};

} // namespace ship_data_model
