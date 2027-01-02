// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <ship_data_model.hpp>
#include "types.hpp"

namespace signalk_mini {

// Describes the numbered devices of the ship data model (engines, batteries,
// tanks...): the Signal K prefix of each record and the path of each value
// under it. Paths follow SignalK/n2k-signalk.
//
// fields(record, f) calls f(group, name, value) for every value. The path under
// the record is "group.name", or "name" for an empty group. A null name marks a
// value that is kept in the model but has no Signal K path. Keep values that
// share a group, or a part of one, next to each other.
template<typename Record>
struct InstanceSchema;

static constexpr ModelField FirstInstanceField = ModelField::PropulsionEngines;
static constexpr ModelField LastInstanceField = ModelField::DeviceAlerts;

inline bool is_instance_field(ModelField field) {
    return field >= FirstInstanceField && field <= LastInstanceField;
}

inline const char* instance_text(ship_data_model::TransmissionGear value) {
    using E = ship_data_model::TransmissionGear;
    switch (value) {
    case E::forward: return "Forward";
    case E::neutral: return "Neutral";
    case E::reverse: return "Reverse";
    }
    return nullptr;
}

inline const char* instance_text(ship_data_model::BatteryType value) {
    using E = ship_data_model::BatteryType;
    switch (value) {
    case E::flooded: return "flooded";
    case E::gel: return "gel";
    case E::agm: return "agm";
    }
    return nullptr;
}

inline const char* instance_text(ship_data_model::BatteryChemistry value) {
    using E = ship_data_model::BatteryChemistry;
    switch (value) {
    case E::lead: return "pb (lead)";
    case E::lithium: return "li";
    case E::nicd: return "nicd";
    case E::zno: return "zno";
    case E::nimh: return "nimh";
    }
    return nullptr;
}

inline const char* instance_text(ship_data_model::ChargerState value) {
    using E = ship_data_model::ChargerState;
    switch (value) {
    case E::not_charging: return "not charging";
    case E::bulk: return "bulk";
    case E::absorption: return "absorption";
    case E::overcharge: return "overcharge";
    case E::equalise: return "equalise";
    case E::float_charge: return "float";
    case E::no_float: return "no float";
    case E::constant_vi: return "constant vi";
    case E::disabled: return "disabled";
    case E::fault: return "fault";
    }
    return nullptr;
}

inline const char* instance_text(ship_data_model::ChargerMode value) {
    using E = ship_data_model::ChargerMode;
    switch (value) {
    case E::standalone: return "standalone";
    case E::primary: return "primary";
    case E::secondary: return "secondary";
    case E::echo: return "echo";
    }
    return nullptr;
}

inline const char* instance_text(ship_data_model::ConverterState value) {
    using E = ship_data_model::ConverterState;
    switch (value) {
    case E::off: return "off";
    case E::low_power: return "low power mode";
    case E::fault: return "fault";
    case E::bulk: return "bulk";
    case E::absorption: return "absorption";
    case E::float_charge: return "float";
    case E::storage: return "storage";
    case E::equalize: return "equalize";
    case E::pass_through: return "pass thru";
    case E::inverting: return "inverting";
    case E::assisting: return "assisting";
    }
    return nullptr;
}

inline const char* instance_text(ship_data_model::ConditionState value) {
    using E = ship_data_model::ConditionState;
    switch (value) {
    case E::good: return "good";
    case E::warning: return "warning";
    case E::error: return "error";
    }
    return nullptr;
}

// The Signal K alarm states.
inline const char* instance_text(ship_data_model::AlertSeverity value) {
    using E = ship_data_model::AlertSeverity;
    switch (value) {
    case E::caution: return "alert";
    case E::warning: return "warn";
    case E::alarm: return "alarm";
    case E::emergency: return "emergency";
    }
    return nullptr;
}

inline const char* instance_text(ship_data_model::InverterState value) {
    using E = ship_data_model::InverterState;
    switch (value) {
    case E::invert: return "invert";
    case E::ac_passthru: return "ac passthru";
    case E::load_sense: return "load sense";
    case E::fault: return "fault";
    case E::disabled: return "disabled";
    }
    return nullptr;
}

inline const char* tank_segment(ship_data_model::TankType type) {
    using E = ship_data_model::TankType;
    switch (type) {
    case E::fuel: return "fuel";
    case E::fresh_water: return "freshWater";
    case E::waste_water: return "wasteWater";
    case E::live_well: return "liveWell";
    case E::lubrication: return "lubrication";
    case E::black_water: return "blackWater";
    case E::bait_well: return "baitWell";
    }
    return "unknown";
}

// A trailing dot means that the instance follows.
inline const char* zone_prefix(ship_data_model::EnvironmentZone zone) {
    using E = ship_data_model::EnvironmentZone;
    switch (zone) {
    case E::inside: return "environment.inside.";
    case E::engine_room: return "environment.inside.engineRoom";
    case E::main_cabin: return "environment.inside.mainCabin";
    case E::refrigerator: return "environment.inside.refrigerator";
    case E::freezer: return "environment.inside.freezer";
    case E::heating: return "environment.inside.heating";
    case E::water: return "water.";
    case E::steam: return "steam.";
    case E::compressed_air: return "compressedAir.";
    case E::hydraulic: return "hydraulic.";
    case E::filter: return "filter.";
    }
    return "environment.inside.";
}

template<typename Real>
struct InstanceSchema<ship_data_model::EngineData<Real>> {
    static int prefix(const ship_data_model::EngineData<Real>& r, char* dst, size_t size) {
        if (r.instance == 0) return snprintf(dst, size, "propulsion.port");
        if (r.instance == 1) return snprintf(dst, size, "propulsion.starboard");
        return snprintf(dst, size, "propulsion.%u", static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "revolutions", r.speed_hz);
        f("", "boostPressure", r.boost_pressure_pa);
        f("drive", "trimState", r.trim_ratio);
        f("", "oilPressure", r.oil_pressure_pa);
        f("", "oilTemperature", r.oil_temperature_k);
        f("", "temperature", r.temperature_k);
        f("", "coolantPressure", r.coolant_pressure_pa);
        f("", "exhaustTemperature", r.exhaust_temperature_k);
        f("", "alternatorVoltage", r.alternator_voltage_v);
        f("fuel", "rate", r.fuel_rate_m3_s);
        f("fuel", "pressure", r.fuel_pressure_pa);
        f("", "runTime", r.run_time_s);
        f("", "engineLoad", r.load_ratio);
        f("", "engineTorque", r.torque_ratio);
        f("", nullptr, r.status_1);
        f("", nullptr, r.status_2);
        f("transmission", "gear", r.transmission.gear);
        f("transmission", "oilPressure", r.transmission.oil_pressure_pa);
        f("transmission", "oilTemperature", r.transmission.oil_temperature_k);
        f("", nullptr, r.transmission.status);
        f("trip", "fuelUsed", r.trip.fuel_used_m3);
        f("trip.fuelRate", "average", r.trip.average_fuel_rate_m3_s);
        f("trip.fuelRate", "economy", r.trip.economy_fuel_rate_m3_s);
        f("trip.fuelRate", "instantaneousEconomy", r.trip.instantaneous_economy_m3_s);
    }
};

template<typename Real>
struct InstanceSchema<ship_data_model::BatteryData<Real>> {
    static int prefix(const ship_data_model::BatteryData<Real>& r, char* dst, size_t size) {
        return snprintf(dst, size, "electrical.batteries.%u", static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "voltage", r.voltage_v);
        f("", "current", r.current_a);
        f("", "temperature", r.temperature_k);
        f("capacity", "stateOfCharge", r.state_of_charge_ratio);
        f("capacity", "stateOfHealth", r.state_of_health_ratio);
        f("capacity", "timeRemaining", r.time_remaining_s);
        f("capacity", "nominal", r.nominal_capacity_c);
        f("", nullptr, r.ripple_voltage_v);
        f("", "nominalVoltage", r.nominal_voltage_v);
        f("", "batteryType", r.type);
        f("", "chemistry", r.chemistry);
    }
};

template<typename Real>
struct InstanceSchema<ship_data_model::ChargerData<Real>> {
    static int prefix(const ship_data_model::ChargerData<Real>& r, char* dst, size_t size) {
        return snprintf(dst, size, "electrical.chargers.%u", static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "operatingState", r.operating_state);
        f("", "chargeMode", r.mode);
        f("", "enabled", r.enabled);
        f("", "equalizationPending", r.equalization_pending);
        f("", "equalizationTimeRemaining", r.equalization_time_remaining_s);
    }
};

template<typename Phase, typename F>
void ac_phase_fields(const char* group, const char* breaker_group, Phase& phase, F&& f) {
    f(group, "lineNeutralVoltage", phase.voltage_v);
    f(group, "current", phase.current_a);
    f(group, "frequency", phase.frequency_hz);
    f(breaker_group, "ratedCurrent", phase.breaker_current_a);
    f(group, "realPower", phase.real_power_w);
    f(group, "reactivePower", phase.reactive_power_var);
    f(group, "powerFactor", phase.power_factor);
}

template<typename Real>
struct InstanceSchema<ship_data_model::InverterData<Real>> {
    static int prefix(const ship_data_model::InverterData<Real>& r, char* dst, size_t size) {
        return snprintf(dst, size, "electrical.inverters.%u", static_cast<unsigned>(r.instance));
    }
    // A single-phase inverter reports under "ac"; only extra phases are named.
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "operatingState", r.operating_state);
        f("", "enabled", r.enabled);
        ac_phase_fields("ac", "ac.breaker", r.ac[0], f);
        ac_phase_fields("ac.phase.B", "ac.phase.B.breaker", r.ac[1], f);
        ac_phase_fields("ac.phase.C", "ac.phase.C.breaker", r.ac[2], f);
    }
};

// n2k-signalk puts the address of the device in front of the connection number,
// but devices may take another address at any time.
template<>
struct InstanceSchema<ship_data_model::ConverterData> {
    static int prefix(const ship_data_model::ConverterData& r, char* dst, size_t size) {
        return snprintf(dst, size, "electrical.converters.%u", static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "operatingState", r.operating_state);
        f("", "temperatureState", r.temperature);
        f("", "overloadState", r.overload);
        f("", "lowDCVoltageState", r.low_dc_voltage);
        f("", "rippleState", r.ripple);
    }
};

template<>
struct InstanceSchema<ship_data_model::DeviceAlertData> {
    static int prefix(const ship_data_model::DeviceAlertData& r, char* dst, size_t size) {
        static constexpr const char* Severities[] = {"caution", "warning", "alarm", "emergencyalarm"};
        static constexpr const char* Categories[] = {"navigational", "technical", "other"};
        return snprintf(dst, size, "notifications.nmea.%s.%s.%u", Severities[static_cast<size_t>(r.kind.severity)],
                        Categories[static_cast<size_t>(r.kind.category)], static_cast<unsigned>(r.kind.system));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        char id[8];
        snprintf(id, sizeof(id), "%u", static_cast<unsigned>(r.kind.id));
        f("", static_cast<const char*>(id), r.report);
    }
};

template<typename Real>
struct InstanceSchema<ship_data_model::AcBusData<Real>> {
    static int prefix(const ship_data_model::AcBusData<Real>& r, char* dst, size_t size) {
        return snprintf(dst, size, "electrical.ac.%u", static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        ac_phase_fields("phase.A", "phase.A.breaker", r.phase[0], f);
        ac_phase_fields("phase.B", "phase.B.breaker", r.phase[1], f);
        ac_phase_fields("phase.C", "phase.C.breaker", r.phase[2], f);
    }
};

template<typename Real>
struct InstanceSchema<ship_data_model::DcSourceData<Real>> {
    static int prefix(const ship_data_model::DcSourceData<Real>& r, char* dst, size_t size) {
        return snprintf(dst, size, "electrical.dc.%u", static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "voltage", r.voltage_v);
        f("", "current", r.current_a);
    }
};

// One value holds the whole bank; it expands to "<switch>.state" and
// "<switch>.order" when published.
template<>
struct InstanceSchema<ship_data_model::SwitchBankData> {
    static int prefix(const ship_data_model::SwitchBankData& r, char* dst, size_t size) {
        return snprintf(dst, size, "electrical.switches.bank.%u", static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "", r.states);
    }
};

template<typename Real>
struct InstanceSchema<ship_data_model::TankData<Real>> {
    static int prefix(const ship_data_model::TankData<Real>& r, char* dst, size_t size) {
        return snprintf(dst, size, "tanks.%s.%u", tank_segment(r.kind), static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "currentLevel", r.level_ratio);
        f("", "capacity", r.capacity_m3);
        f("", "temperature", r.temperature_k);
    }
};

template<typename Real>
struct InstanceSchema<ship_data_model::ZoneEnvData<Real>> {
    static int prefix(const ship_data_model::ZoneEnvData<Real>& r, char* dst, size_t size) {
        const char* text = zone_prefix(r.kind);
        size_t len = 0;
        while (text[len]) ++len;
        if (text[len - 1] != '.') return snprintf(dst, size, "%s", text);
        return snprintf(dst, size, "%s%u", text, static_cast<unsigned>(r.instance));
    }
    template<typename Self, typename F>
    static void fields(Self& r, F&& f) {
        f("", "temperature", r.temperature_k);
        f("", nullptr, r.set_temperature_k);
        f("", "relativeHumidity", r.relative_humidity_ratio);
        f("", "pressure", r.pressure_pa);
    }
};

static constexpr size_t InstanceSlotCount =
    ship_data_model::EngineCapacity + ship_data_model::BatteryCapacity + ship_data_model::ChargerCapacity +
    ship_data_model::InverterCapacity + ship_data_model::ConverterCapacity + ship_data_model::AcBusCapacity + ship_data_model::DcSourceCapacity +
    ship_data_model::SwitchBankCapacity + ship_data_model::TankCapacity + ship_data_model::EnvironmentZoneCapacity +
    ship_data_model::DeviceAlertCapacity;

} // namespace signalk_mini
