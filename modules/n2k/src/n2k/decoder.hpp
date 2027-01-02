// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include <type_traits>

#include <ship_data_model.hpp>

#include "message.hpp"

namespace n2k {

// The instance tables of the data model.
enum class Table : uint8_t {
    Engines, Batteries, Chargers, Inverters, Converters, AcBuses, DcSources, SwitchBanks, Tanks, Zones, Alerts
};

// What one message changed besides the plain values of the model, whose
// `revision` tells that.
struct Decoded {
    struct Record {
        Table table;
        size_t slot;
    };
    bool known = false;       // the PGN is supported
    Record records[2] = {};   // one message never touches more
    uint8_t record_count = 0;
    bool arrival = false;     // the waypoint arrival flags
    bool route_name = false;  // these three may have become empty
    bool from_waypoint = false;
    bool to_waypoint = false;
    bool pilot_state = false;
    bool alert_ended = false; // the record is an alert of another device
    bool dsc = false;
    bool sky = false;
    bool ais_target = false;
    bool ais_own_vessel = false;
    bool ais_safety = false;
};

// Writes NMEA 2000 messages into the ship data model. Units and the choice of
// fields follow n2k-signalk, the mapping of the Node Signal K server. A value a
// device does not have never replaces one that another message gave.
template<typename Real = float>
class Decoder {
public:
    using Model = ship_data_model::DataModel<Real>;

    // PGNs that carry only a part of a position fix, and no fix status.
    static bool is_partial_fix(uint32_t pgn) {
        return pgn == 128259 || pgn == 129025 || pgn == 129026 || pgn == 129539 || pgn == 130577;
    }
    static bool is_fix(uint32_t pgn) { return pgn == 129029 || is_partial_fix(pgn); }

    Decoded decode(const Message& message, Model& model, const ship_data_model::AisReporter& by) {
        Context c{Fields(message), model, by, by.now_us, message.source, {}};
        c.result.known = navigation(message.pgn, c) || machinery(message.pgn, c) || environment(message.pgn, c) || ais(message.pgn, c) ||
                         notifications(message.pgn, c) || autopilot(message.pgn, c) || truck_engine(message.pgn, c);
        return c.result;
    }

private:
    template<typename T>
    using Stamped = ship_data_model::Stamped<T>;
    template<typename T>
    using Value = ship_data_model::InstanceValue<T>;

    struct Context {
        Fields in;
        Model& model;
        const ship_data_model::AisReporter& by;
        uint64_t now;
        uint8_t source;
        Decoded result;
    };

    static constexpr double Degrees = 57.295779513082320877;
    static constexpr double Knots = 3600.0 / 1852.0;     // from m/s
    static constexpr double Nmi = 1.0 / 1852.0;          // from m
    static constexpr double Angle = 0.0001 * Degrees;    // from the usual 0.0001 rad
    static constexpr double DeciLitrePerHour = 0.0001 / 3600.0; // to m3/s
    static constexpr double ZeroCelsius = 273.15;

    // Each of these sets a value only if the message has it.
    template<typename Target>
    static bool number(Context& c, size_t start, unsigned count, double resolution, Target& out, double offset = 0) {
        double value;
        if (!c.in.number(start, count, resolution, value)) return false;
        out.set(static_cast<decltype(out.value)>(value + offset), c.now);
        return true;
    }
    template<typename Target>
    static bool signed_number(Context& c, size_t start, unsigned count, double resolution, Target& out) {
        double value;
        if (!c.in.signed_number(start, count, resolution, value)) return false;
        out.set(static_cast<decltype(out.value)>(value), c.now);
        return true;
    }
    template<typename Target, typename T>
    static bool lookup(Context& c, size_t start, unsigned count, T last, Target& out) {
        T value;
        if (!c.in.lookup(start, count, last, value)) return false;
        out.set(value, c.now);
        return true;
    }
    static void on_off(Context& c, size_t start, Value<bool>& out) { lookup(c, start, 2, true, out); }

    template<typename Section>
    static void stamp(Context& c, Section& section) {
        section.source.value = c.by.source;
        section.last_update_us = c.now;
    }

    // Finds the record of a device, or a free one. Returns nullptr if the
    // message names no instance or the table is full.
    template<typename InstanceTable>
    static typename InstanceTable::Record* record(Context& c, Table id, InstanceTable& table, uint32_t instance,
                                                  typename InstanceTable::Kind kind = {}) {
        auto* found = table.touch(static_cast<uint8_t>(instance), kind);
        if (found && c.result.record_count < 2) c.result.records[c.result.record_count++] = {id, table.slot(*found)};
        return found;
    }
    template<typename InstanceTable>
    static typename InstanceTable::Record* record_at(Context& c, Table id, InstanceTable& table, size_t start) {
        uint32_t instance;
        return c.in.integer(start, 8, instance) ? record(c, id, table, instance) : nullptr;
    }

    static bool date(Context& c, size_t start, int& year, int& month, int& day) {
        uint32_t days;
        if (!c.in.integer(start, 16, days)) return false;
        for (year = 1970;; ++year) {
            const uint32_t length = 337 + static_cast<uint32_t>(ship_data_model::days_in_month(year, 2));
            if (days < length) break;
            days -= length;
        }
        for (month = 1; days >= static_cast<uint32_t>(ship_data_model::days_in_month(year, month)); ++month)
            days -= static_cast<uint32_t>(ship_data_model::days_in_month(year, month));
        day = static_cast<int>(days) + 1;
        return true;
    }

    static bool coordinates(Context& c, size_t lat_start, size_t lon_start, unsigned count, double resolution,
                            double& lat, double& lon) {
        return c.in.signed_number(lat_start, count, resolution, lat) && c.in.signed_number(lon_start, count, resolution, lon) &&
               lat >= -90 && lat <= 90 && lon >= -180 && lon <= 180;
    }

    static double signed_angle(double degrees) { return degrees > 180 ? degrees - 360 : degrees; }

    // Date and time of day. Returns false if the message has no time.
    static bool set_time(Context& c, size_t date_start, size_t time_start) {
        double seconds;
        if (!c.in.number(time_start, 32, 0.0001, seconds) || seconds >= 86401) return false;
        int year = 0, month = 0, day = 0;
        if (!date(c, date_start, year, month, day)) year = month = day = 0;
        c.model.gnss.fix.set_time(seconds, c.now, year, month, day);
        return true;
    }

    bool navigation(uint32_t pgn, Context& c) {
        auto& m = c.model;
        auto& fix = m.gnss.fix;
        auto& imu = m.ins.imu;
        double value;
        switch (pgn) {
        case 126992: // system time
            if (set_time(c, 16, 32)) stamp(c, fix);
            return true;

        case 127237: { // heading and track control
            uint32_t reference;
            auto& command = m.route.heading_steering_command;
            if (c.in.integer(14, 2, reference) && reference <= 1 &&
                number(c, 40, 16, Angle, reference == 0 ? command.heading_true_deg : command.heading_magnetic_deg)) stamp(c, command);
            return true;
        }

        case 127245: { // rudder
            uint32_t instance = 0;
            c.in.integer(0, 8, instance);
            auto& rudder = m.steering.rudder;
            // The model has one rudder. Keep the first of two.
            if (instance > rudder.instance.value && !rudder.angle_deg.stale(c.now, 5000000)) return true;
            if (signed_number(c, 32, 16, Angle, rudder.angle_deg)) {
                rudder.instance.value = static_cast<uint8_t>(instance);
                stamp(c, rudder);
            }
            return true;
        }

        case 127250: { // vessel heading
            uint32_t reference;
            if (c.in.integer(56, 2, reference) && c.in.number(8, 16, Angle, value)) {
                if (reference == 0) {
                    imu.heading_true_deg.set(static_cast<Real>(value), c.now);
                    imu.heading_deg.set(static_cast<Real>(value), c.now);
                } else if (reference == 1) {
                    imu.heading_magnetic_deg.set(static_cast<Real>(value), c.now);
                }
            }
            signed_number(c, 24, 16, Angle, imu.magnetic_deviation_deg);
            signed_number(c, 40, 16, Angle, imu.magnetic_variation_deg);
            imu.last_update_us = c.now;
            return true;
        }

        case 127251: // rate of turn
            signed_number(c, 8, 32, 3.125e-08 * Degrees, imu.heading_rate_lowpass_deg_s);
            imu.last_update_us = c.now;
            return true;

        case 127252: // heave
            signed_number(c, 8, 16, 0.01, imu.heave_m);
            imu.last_update_us = c.now;
            return true;

        case 127257: // attitude
            signed_number(c, 8, 16, Angle, imu.yaw_deg);
            signed_number(c, 24, 16, Angle, imu.pitch_deg);
            signed_number(c, 40, 16, Angle, imu.roll_deg);
            imu.last_update_us = c.now;
            return true;

        case 127258: // magnetic variation
            signed_number(c, 32, 16, Angle, imu.magnetic_variation_deg);
            imu.last_update_us = c.now;
            return true;

        case 128259: // speed
            number(c, 8, 16, 0.01 * Knots, m.sea.speed_kn);
            number(c, 24, 16, 0.01 * Knots, fix.speed_kn);
            lookup(c, 40, 8, ship_data_model::WaterSpeedReference::electromagnetic, m.sea.water_speed_reference);
            stamp(c, m.sea);
            return true;

        case 128267: { // water depth
            double depth, offset;
            const bool has_depth = c.in.number(8, 32, 0.01, depth);
            if (has_depth) m.sea.depth_m.set(static_cast<Real>(depth), c.now);
            // A positive offset is from the transducer up to the surface, a
            // negative one down to the keel.
            if (c.in.signed_number(40, 16, 0.001, offset) && offset != 0) {
                if (offset > 0) {
                    m.sea.depth_offset_m.set(static_cast<Real>(offset), c.now);
                    if (has_depth) m.sea.depth_below_surface_m.set(static_cast<Real>(depth + offset), c.now);
                } else {
                    m.sea.transducer_to_keel_m.set(static_cast<Real>(-offset), c.now);
                    if (has_depth) m.sea.depth_below_keel_m.set(static_cast<Real>(depth + offset), c.now);
                }
            }
            m.sea.depth_source.value = c.by.source;
            m.sea.last_update_us = c.now;
            return true;
        }

        case 128275: // distance log
            number(c, 48, 32, Nmi, m.route.log.total_distance_nmi);
            number(c, 80, 32, Nmi, m.route.log.trip_distance_nmi);
            stamp(c, m.route.log);
            return true;

        case 129025: { // position, rapid update
            double lat, lon;
            if (coordinates(c, 0, 32, 32, 1e-7, lat, lon)) set_position(c, lat, lon);
            return true;
        }

        case 129026: // course and speed over ground, rapid update
            motion(c, 8, 16, 32);
            return true;

        case 129029: gnss_position(c); return true;

        case 129283: { // cross-track error, unless navigation has ended
            bool ended;
            if (c.in.on_off(14, ended) && !ended && signed_number(c, 16, 32, 0.01 * Nmi, m.route.apb.xte_nmi)) stamp(c, m.route.apb);
            return true;
        }

        case 129284: navigation_data(c); return true;

        case 129285: active_route(c); return true;

        case 129291: // set and drift, rapid update
            current(c, 8, 16, 32);
            return true;

        case 129539: { // dilution of precision
            uint32_t mode;
            if (c.in.integer(11, 3, mode) && (mode == 1 || mode == 2)) fix.fix_type.set(static_cast<int32_t>(mode + 1), c.now);
            auto& dop = m.gnss.dop_active_satellites;
            signed_number(c, 16, 16, 0.01, fix.hdop);
            signed_number(c, 32, 16, 0.01, dop.vdop);
            signed_number(c, 48, 16, 0.01, dop.tdop);
            stamp(c, dop);
            return true;
        }

        case 129540: satellites(c); return true;

        case 130306: wind(c); return true;

        case 130577: // direction data
            motion(c, 4, 16, 32);
            if (number(c, 64, 16, 0.01 * Knots, m.sea.speed_kn)) stamp(c, m.sea);
            current(c, 4, 80, 96);
            return true;

        case 130576: // trim tabs
            signed_number(c, 0, 8, 0.01, m.steering.trim_tabs.port_ratio);
            signed_number(c, 8, 8, 0.01, m.steering.trim_tabs.starboard_ratio);
            m.steering.trim_tabs.source.value = c.by.source;
            return true;

        default: return false;
        }
    }

    static void set_position(Context& c, double lat, double lon) {
        auto& fix = c.model.gnss.fix;
        fix.fix_lat_deg.set(lat, c.now);
        fix.fix_lon_deg.set(lon, c.now);
        fix.fix_valid.set(true, c.now);
        stamp(c, fix);
    }

    static void motion(Context& c, size_t reference_start, size_t course_start, size_t speed_start) {
        auto& fix = c.model.gnss.fix;
        uint32_t reference;
        if (c.in.integer(reference_start, 2, reference) && reference <= 1)
            number(c, course_start, 16, Angle, reference == 0 ? fix.track_deg : fix.track_magnetic_deg);
        number(c, speed_start, 16, 0.01 * Knots, fix.speed_kn);
        stamp(c, fix);
    }

    static void current(Context& c, size_t reference_start, size_t set_start, size_t drift_start) {
        auto& sea = c.model.sea;
        uint32_t reference;
        if (c.in.integer(reference_start, 2, reference) && reference <= 1)
            number(c, set_start, 16, Angle, reference == 0 ? sea.current_direction_deg : sea.current_direction_magnetic_deg);
        number(c, drift_start, 16, 0.01 * Knots, sea.current_speed_kn);
        sea.last_update_us = c.now;
    }

    static void gnss_position(Context& c) {
        auto& fix = c.model.gnss.fix;
        set_time(c, 8, 24);
        uint32_t method = 0;
        const bool has_method = c.in.integer(252, 4, method);
        stamp(c, fix);
        if (has_method && method == 0) {
            fix.lose_fix(c.now);
            return;
        }
        double lat, lon;
        if (coordinates(c, 56, 120, 64, 1e-16, lat, lon)) set_position(c, lat, lon);
        if (has_method && method <= 8) fix.fix_quality.set(static_cast<int32_t>(method), c.now); // the codes of GGA
        signed_number(c, 184, 64, 1e-6, fix.fix_alt_msl_m);
        lookup(c, 248, 4, ship_data_model::GnssSystem::galileo, fix.gnss_system);
        lookup(c, 256, 2, ship_data_model::GnssIntegrity::caution, fix.integrity);
        uint64_t integrity;
        if (c.in.raw(256, 2, integrity) && integrity == 3) // here the last code has a meaning
            fix.integrity.set(ship_data_model::GnssIntegrity::unsafe, c.now);
        number(c, 264, 8, 1, fix.satellites_used);
        signed_number(c, 272, 16, 0.01, fix.hdop);
        signed_number(c, 288, 16, 0.01, c.model.gnss.dop_active_satellites.pdop);
        signed_number(c, 304, 32, 0.01, fix.geoidal_separation_m);
        uint32_t stations;
        if (c.in.integer(336, 8, stations) && stations) {
            number(c, 348, 12, 1, fix.dgps_station_id);
            number(c, 360, 16, 0.01, fix.dgps_age_s);
        }
    }

    static void satellites(Context& c) {
        constexpr size_t First = 24, Size = 96;
        auto& sky = c.model.gnss.sky_view;
        uint32_t count;
        if (!c.in.integer(16, 8, count)) return;
        sky.clear_observations();
        int32_t used = 0;
        for (size_t i = 0; i < count; ++i) {
            const size_t start = First + i * Size;
            uint32_t id, status = 0;
            if (!c.in.integer(start, 8, id)) continue;
            c.in.integer(start + 88, 4, status);
            const bool in_use = status == 2 || status == 5;
            used += in_use ? 1 : 0;
            if (sky.observation_count == sky.capacity()) continue;
            auto& seen = sky.observations[sky.observation_count++];
            seen.satellite_id = static_cast<int16_t>(id);
            seen.satellite_id_valid = true;
            seen.used = in_use;
            seen.differential_corrections = status >= 3 && status <= 5;
            auto read = [&](bool found, double value, Real& out, bool& valid) {
                if (found) out = static_cast<Real>(value);
                valid = found;
            };
            double value = 0;
            bool found = c.in.signed_number(start + 8, 16, Angle, value);
            read(found, value, seen.elevation_deg, seen.elevation_valid);
            found = c.in.number(start + 24, 16, Angle, value);
            read(found, value, seen.azimuth_true_deg, seen.azimuth_valid);
            found = c.in.signed_number(start + 40, 16, 0.01, value);
            read(found, value, seen.cn0_db_hz, seen.cn0_valid);
        }
        sky.satellites_in_view.set(static_cast<int32_t>(count), c.now);
        sky.satellites_used.set(used, c.now);
        sky.complete = true;
        ++sky.sequence;
        stamp(c, sky);
        c.result.sky = true;
    }

    static void navigation_data(Context& c) {
        auto& route = c.model.route;
        auto& waypoint = route.waypoint;
        number(c, 8, 32, 0.01 * Nmi, waypoint.distance_nmi);
        uint32_t reference;
        if (c.in.integer(40, 2, reference) && reference <= 1) {
            number(c, 112, 16, Angle, reference == 0 ? waypoint.bearing_true_deg : waypoint.bearing_magnetic_deg);
            if (reference == 0) number(c, 96, 16, Angle, route.apb.origin_to_destination_bearing_deg);
        }
        bool passed, entered;
        if (c.in.on_off(42, passed) && c.in.on_off(44, entered)) {
            route.waypoint_arrival.perpendicular_passed.value = passed;
            route.waypoint_arrival.arrival_circle_entered.value = entered;
            stamp(c, route.waypoint_arrival);
            c.result.arrival = true;
        }
        int year, month, day;
        const auto& utc = c.model.gnss.fix.utc_us;
        if (number(c, 48, 32, 0.0001, waypoint.destination_utc_time_s) && date(c, 80, year, month, day) && utc.valid &&
            !utc.stale(c.now, 10000000)) {
            const double arrival = ship_data_model::midnight_us(year, month, day) / 1e6 + waypoint.destination_utc_time_s.value;
            const double remaining = arrival - (utc.value + static_cast<double>(c.now - utc.last_update_us)) / 1e6;
            if (remaining >= 0) waypoint.destination_time_remaining_s.set(static_cast<Real>(remaining), c.now);
        }
        double lat, lon;
        if (coordinates(c, 192, 224, 32, 1e-7, lat, lon)) {
            waypoint.latitude_deg.set(lat, c.now);
            waypoint.longitude_deg.set(lon, c.now);
        }
        if (signed_number(c, 256, 16, 0.01 * Knots, route.rmb.closing_velocity_kn)) stamp(c, route.rmb);
        stamp(c, waypoint);
    }

    // Waypoints follow each other as in n2k-signalk: where the leg starts, where
    // it ends, and the ones after that.
    static void active_route(Context& c) {
        auto& route = c.model.route;
        uint32_t count = 0;
        c.in.integer(16, 16, count);
        size_t at = 9;
        auto read = [&](auto& out, bool& changed) {
            char name[sizeof(out)];
            if (!c.in.variable_text(at, name, sizeof(name))) name[0] = '\0';
            if (!skip_text(c, at)) return false;
            changed = name[0] || out[0]; // an empty name only says something if there was one
            copy(out, name);
            return true;
        };
        if (!read(route.active.name, c.result.route_name)) return;
        stamp(c, route.active);
        ++at;
        for (uint32_t i = 0; i < count && i < 2; ++i) {
            at += 2;
            if (!(i == 0 ? read(route.waypoint.from_waypoint_id, c.result.from_waypoint)
                         : read(route.waypoint.to_waypoint_id, c.result.to_waypoint))) return;
            at += 8;
            stamp(c, route.waypoint);
        }
    }

    // Moves on to the byte after a variable text.
    static bool skip_text(Context& c, size_t& at) {
        uint64_t length;
        if (!c.in.raw(at * 8, 8, length) || length < 2 || at + length > c.in.size()) return false;
        at += static_cast<size_t>(length);
        return true;
    }

    static void wind(Context& c) {
        auto& w = c.model.wind;
        uint32_t reference;
        if (!c.in.integer(40, 3, reference)) reference = 2; // as Signal K does
        double speed = 0, angle = 0;
        const bool has_speed = c.in.number(8, 16, 0.01 * Knots, speed);
        const bool has_angle = c.in.number(24, 16, Angle, angle);
        auto set = [&](bool present, double value, Stamped<Real>& out) {
            if (present) out.set(static_cast<Real>(value), c.now);
        };
        switch (reference) {
        case 0: // ground, from true north
            set(has_angle, angle, w.truewind.direction_deg);
            set(has_speed, speed, w.speed_over_ground_kn);
            break;
        case 1: // ground, from magnetic north
            set(has_angle, angle, w.truewind.direction_magnetic_deg);
            set(has_speed, speed, w.speed_over_ground_kn);
            break;
        case 2:
            set(has_angle, signed_angle(angle), w.apparent.direction_deg);
            set(has_speed, speed, w.apparent.speed_kn);
            stamp(c, w.apparent);
            return;
        case 3: // from the bow, over ground
        case 4: // from the bow, through the water
            set(has_angle, signed_angle(angle), w.true_angle_deg);
            set(has_speed, speed, w.truewind.speed_kn);
            break;
        default: return;
        }
        stamp(c, w.truewind);
    }

    bool machinery(uint32_t pgn, Context& c) {
        auto& m = c.model;
        switch (pgn) {
        case 127488: // engine, rapid update
            if (auto* engine = record_at(c, Table::Engines, m.propulsion.engines, 0)) {
                number(c, 8, 16, 0.25 / 60, engine->speed_hz);
                number(c, 24, 16, 100, engine->boost_pressure_pa);
                signed_number(c, 40, 8, 0.01, engine->trim_ratio);
            }
            return true;

        case 127489: // engine, dynamic
            if (auto* engine = record_at(c, Table::Engines, m.propulsion.engines, 0)) {
                number(c, 8, 16, 100, engine->oil_pressure_pa);
                number(c, 24, 16, 0.1, engine->oil_temperature_k);
                number(c, 40, 16, 0.01, engine->temperature_k);
                signed_number(c, 56, 16, 0.01, engine->alternator_voltage_v);
                signed_number(c, 72, 16, DeciLitrePerHour, engine->fuel_rate_m3_s);
                number(c, 88, 32, 1, engine->run_time_s);
                number(c, 120, 16, 100, engine->coolant_pressure_pa);
                number(c, 136, 16, 1000, engine->fuel_pressure_pa);
                status(c, 160, 16, engine->status_1);
                status(c, 176, 16, engine->status_2);
                signed_number(c, 192, 8, 0.01, engine->load_ratio);
                signed_number(c, 200, 8, 0.01, engine->torque_ratio);
            }
            return true;

        case 127493: // transmission
            if (auto* engine = record_at(c, Table::Engines, m.propulsion.engines, 0)) {
                lookup(c, 8, 2, ship_data_model::TransmissionGear::reverse, engine->transmission.gear);
                number(c, 16, 16, 100, engine->transmission.oil_pressure_pa);
                number(c, 32, 16, 0.1, engine->transmission.oil_temperature_k);
                status(c, 48, 8, engine->transmission.status);
            }
            return true;

        case 127497: // engine trip
            if (auto* engine = record_at(c, Table::Engines, m.propulsion.engines, 0)) {
                number(c, 8, 16, 0.001, engine->trip.fuel_used_m3);
                signed_number(c, 24, 16, DeciLitrePerHour, engine->trip.average_fuel_rate_m3_s);
                signed_number(c, 40, 16, DeciLitrePerHour, engine->trip.economy_fuel_rate_m3_s);
                signed_number(c, 56, 16, DeciLitrePerHour, engine->trip.instantaneous_economy_m3_s);
            }
            return true;

        case 127501: // switch bank
            if (auto* bank = record_at(c, Table::SwitchBanks, m.electrical.switch_banks, 0)) {
                ship_data_model::SwitchStates states;
                for (unsigned i = 0; i < ship_data_model::SwitchesPerBank; ++i) {
                    bool on;
                    if (!c.in.on_off(8 + 2 * i, on)) continue;
                    states.known |= 1u << i;
                    if (on) states.on |= 1u << i;
                }
                if (states.known) bank->states.set(states, c.now);
            }
            return true;

        case 127503: // AC input
            if (auto* bus = record_at(c, Table::AcBuses, m.electrical.ac_buses, 0)) ac_lines(c, bus->phase);
            return true;
        case 127504: // AC output
            if (auto* inverter = record_at(c, Table::Inverters, m.electrical.inverters, 0)) ac_lines(c, inverter->ac);
            return true;

        case 127505: { // fluid level
            uint32_t instance, type;
            if (!c.in.integer(0, 4, instance) || !c.in.integer(4, 4, type) || type > 6) return true;
            if (type == 6) type = 0; // gasoline, which Signal K does not tell from other fuel
            if (auto* tank = record(c, Table::Tanks, m.fluids.tanks, instance, static_cast<ship_data_model::TankType>(type))) {
                signed_number(c, 8, 16, 0.00004, tank->level_ratio);
                number(c, 24, 32, 0.0001, tank->capacity_m3);
            }
            return true;
        }

        case 127506: { // DC detailed status
            uint32_t type; // the other types are alternators, solar cells and so on
            if (c.in.integer(16, 8, type) && type != 0) return true;
            if (auto* battery = record_at(c, Table::Batteries, m.batteries.banks, 8)) {
                number(c, 24, 8, 0.01, battery->state_of_charge_ratio);
                number(c, 32, 8, 0.01, battery->state_of_health_ratio);
                number(c, 40, 16, 60, battery->time_remaining_s);
                number(c, 56, 16, 0.001, battery->ripple_voltage_v);
            }
            return true;
        }

        case 127507: // charger status
            if (auto* charger = record_at(c, Table::Chargers, m.electrical.chargers, 0)) {
                lookup(c, 16, 4, ship_data_model::ChargerState::fault, charger->operating_state);
                lookup(c, 20, 4, ship_data_model::ChargerMode::echo, charger->mode);
                on_off(c, 24, charger->enabled);
                on_off(c, 26, charger->equalization_pending);
                number(c, 32, 16, 60, charger->equalization_time_remaining_s);
            }
            return true;

        case 127508: // battery status
            if (auto* battery = record_at(c, Table::Batteries, m.batteries.banks, 0)) {
                signed_number(c, 8, 16, 0.01, battery->voltage_v);
                signed_number(c, 24, 16, 0.1, battery->current_a);
                number(c, 40, 16, 0.01, battery->temperature_k);
            }
            return true;

        case 127509: // inverter status
            if (auto* inverter = record_at(c, Table::Inverters, m.electrical.inverters, 0)) {
                lookup(c, 24, 4, ship_data_model::InverterState::disabled, inverter->operating_state);
                on_off(c, 28, inverter->enabled);
            }
            return true;

        case 127510: // charger configuration
            if (auto* charger = record_at(c, Table::Chargers, m.electrical.chargers, 0)) {
                on_off(c, 16, charger->enabled);
                lookup(c, 36, 4, ship_data_model::ChargerMode::echo, charger->mode);
            }
            return true;

        case 127511: // inverter configuration
            if (auto* inverter = record_at(c, Table::Inverters, m.electrical.inverters, 0)) on_off(c, 24, inverter->enabled);
            return true;

        case 127513: // battery configuration
            if (auto* battery = record_at(c, Table::Batteries, m.batteries.banks, 0)) {
                static constexpr uint8_t Volts[] = {6, 12, 24, 32, 36, 42, 48};
                uint32_t volts;
                lookup(c, 8, 4, ship_data_model::BatteryType::agm, battery->type);
                if (c.in.integer(16, 4, volts) && volts < sizeof(Volts))
                    battery->nominal_voltage_v.set(static_cast<Real>(Volts[volts]), c.now);
                lookup(c, 20, 4, ship_data_model::BatteryChemistry::nimh, battery->chemistry);
                number(c, 24, 16, 3600, battery->nominal_capacity_c);
            }
            return true;

        case 127750: // converter status
            if (auto* converter = record_at(c, Table::Converters, m.electrical.converters, 8)) {
                using Condition = ship_data_model::ConditionState;
                lookup(c, 16, 8, ship_data_model::ConverterState::assisting, converter->operating_state);
                lookup(c, 24, 2, Condition::error, converter->temperature);
                lookup(c, 26, 2, Condition::error, converter->overload);
                lookup(c, 28, 2, Condition::error, converter->low_dc_voltage);
                lookup(c, 30, 2, Condition::error, converter->ripple);
            }
            return true;

        case 127751: // DC voltage and current
            if (auto* dc = record_at(c, Table::DcSources, m.electrical.dc_sources, 8)) {
                number(c, 16, 16, 0.1, dc->voltage_v);
                signed_number(c, 32, 24, 0.01, dc->current_a);
            }
            return true;

        default: return false;
        }
    }

    // A bit field is "not available" as a whole only with all bits set.
    template<typename T>
    static void status(Context& c, size_t start, unsigned count, Value<T>& out) {
        uint64_t bits;
        if (c.in.raw(start, count, bits) && bits != (uint64_t{1} << count) - 1) out.set(static_cast<T>(bits), c.now);
    }

    static void ac_lines(Context& c, ship_data_model::AcPhaseData<Real> (&phases)[ship_data_model::AcPhaseCount]) {
        uint32_t count;
        if (!c.in.integer(8, 8, count)) return;
        for (size_t i = 0; i < count && i < ship_data_model::AcPhaseCount; ++i) {
            const size_t start = 16 + i * 144;
            uint32_t line;
            if (!c.in.integer(start, 2, line)) line = 0;
            auto& phase = phases[line];
            number(c, start + 8, 16, 0.01, phase.voltage_v);
            number(c, start + 24, 16, 0.1, phase.current_a);
            number(c, start + 40, 16, 0.01, phase.frequency_hz);
            number(c, start + 56, 16, 0.1, phase.breaker_current_a);
            number(c, start + 72, 32, 1, phase.real_power_w);
            number(c, start + 104, 32, 1, phase.reactive_power_var);
            signed_number(c, start + 136, 8, 0.01, phase.power_factor);
        }
    }

    bool environment(uint32_t pgn, Context& c) {
        auto& env = c.model.env;
        uint32_t source, instance = 0;
        double value;
        switch (pgn) {
        case 130310: // outside conditions
            number(c, 8, 16, 0.01, c.model.sea.temperature_c, -ZeroCelsius);
            number(c, 24, 16, 0.01, env.air_temperature_c, -ZeroCelsius);
            number(c, 40, 16, 0.001, env.barometric_pressure_bar);
            stamp(c, env);
            return true;

        case 130311: // the same by source, for devices without instances
            if (c.in.integer(8, 6, source) && c.in.number(16, 16, 0.01, value)) temperature(c, source, 0, value);
            if (c.in.signed_number(32, 16, 0.00004, value)) {
                uint64_t place = 1;
                c.in.raw(14, 2, place);
                humidity(c, place == 0, 0, value);
            }
            number(c, 48, 16, 0.001, env.barometric_pressure_bar);
            stamp(c, env);
            return true;

        case 130312: // temperature
        case 130316: { // temperature, extended range
            const bool extended = pgn == 130316;
            if (!c.in.integer(16, 8, source)) return true;
            c.in.integer(8, 8, instance);
            double set_point;
            const bool has_set_point = extended ? c.in.number(48, 16, 0.1, set_point) : c.in.number(40, 16, 0.01, set_point);
            if (extended ? c.in.number(24, 24, 0.001, value) : c.in.number(24, 16, 0.01, value))
                temperature(c, source, instance, value, has_set_point ? &set_point : nullptr);
            return true;
        }

        case 130313: // humidity
            if (!c.in.integer(16, 8, source) || source > 1 || !c.in.signed_number(24, 16, 0.00004, value)) return true;
            c.in.integer(8, 8, instance);
            humidity(c, source == 0, instance, value);
            return true;

        case 130314: // pressure
            if (!c.in.integer(16, 8, source) || !c.in.signed_number(24, 32, 0.1, value)) return true;
            c.in.integer(8, 8, instance);
            pressure(c, source, instance, value);
            return true;

        default: return false;
        }
    }

    static typename ship_data_model::ZoneEnvData<Real>* zone(Context& c, ship_data_model::EnvironmentZone kind, uint32_t instance) {
        return record(c, Table::Zones, c.model.env.zones, instance, kind);
    }

    static void temperature(Context& c, uint32_t source, uint32_t instance, double kelvin, const double* set_point = nullptr) {
        using Zone = ship_data_model::EnvironmentZone;
        using Tank = ship_data_model::TankType;
        auto& env = c.model.env;
        auto outside = [&](Stamped<Real>& out) {
            out.set(static_cast<Real>(kelvin - ZeroCelsius), c.now);
            stamp(c, env);
        };
        auto inside = [&](Zone kind) {
            auto* room = zone(c, kind, instance);
            if (!room) return;
            room->temperature_k.set(static_cast<Real>(kelvin), c.now);
            if (set_point) room->set_temperature_k.set(static_cast<Real>(*set_point), c.now);
        };
        auto tank = [&](Tank type) {
            if (auto* found = record(c, Table::Tanks, c.model.fluids.tanks, instance, type))
                found->temperature_k.set(static_cast<Real>(kelvin), c.now);
        };
        switch (source) {
        case 0: outside(c.model.sea.temperature_c); break;
        case 1: outside(env.air_temperature_c); break;
        case 2: inside(Zone::inside); break;
        case 3: inside(Zone::engine_room); break;
        case 4: inside(Zone::main_cabin); break;
        case 5: tank(Tank::live_well); break;
        case 6: tank(Tank::bait_well); break;
        case 7: inside(Zone::refrigerator); break;
        case 8: inside(Zone::heating); break;
        case 9: outside(env.dew_point_c); break;
        case 10: outside(env.apparent_wind_chill_c); break;
        case 11: outside(env.theoretical_wind_chill_c); break;
        case 12: outside(env.heat_index_c); break;
        case 13: inside(Zone::freezer); break;
        case 14: // exhaust gas, numbered like the engine
            if (auto* engine = record(c, Table::Engines, c.model.propulsion.engines, instance))
                engine->exhaust_temperature_k.set(static_cast<Real>(kelvin), c.now);
            break;
        default: break;
        }
    }

    static void humidity(Context& c, bool inside, uint32_t instance, double ratio) {
        if (!inside) {
            c.model.env.relative_humidity_percent.set(static_cast<Real>(ratio * 100), c.now);
            stamp(c, c.model.env);
        } else if (auto* room = zone(c, ship_data_model::EnvironmentZone::inside, instance)) {
            room->relative_humidity_ratio.set(static_cast<Real>(ratio), c.now);
        }
    }

    static void pressure(Context& c, uint32_t source, uint32_t instance, double pressure_pa) {
        using Zone = ship_data_model::EnvironmentZone;
        if (source == 0) {
            c.model.env.barometric_pressure_bar.set(static_cast<Real>(pressure_pa / 100000), c.now);
            stamp(c, c.model.env);
        } else if (source <= 5) { // water, steam, compressed air, hydraulic, filter
            const auto kind = static_cast<Zone>(static_cast<uint32_t>(Zone::water) + source - 1);
            if (auto* system = zone(c, kind, instance)) system->pressure_pa.set(static_cast<Real>(pressure_pa), c.now);
        } else if (source == 7 || source == 8) { // oil, fuel
            if (auto* engine = record(c, Table::Engines, c.model.propulsion.engines, instance))
                (source == 7 ? engine->oil_pressure_pa : engine->fuel_pressure_pa).set(static_cast<Real>(pressure_pa), c.now);
        }
    }

    bool notifications(uint32_t pgn, Context& c) {
        switch (pgn) {
        case 126983: alert(c); return true;
        case 126985: alert_text(c); return true;
        case 129808: dsc_call(c); return true;
        default: return false;
        }
    }

    // What both alert messages start with.
    static bool alert_key(Context& c, ship_data_model::DeviceAlertKey& key) {
        using Severity = ship_data_model::AlertSeverity;
        uint64_t type, category, system;
        uint32_t id;
        if (!c.in.raw(0, 4, type) || !c.in.raw(4, 4, category) || !c.in.raw(8, 8, system) || !c.in.integer(24, 16, id)) return false;
        key.severity = type == 1 ? Severity::emergency : type == 2 ? Severity::alarm : type == 5 ? Severity::warning : Severity::caution;
        key.category = category <= 1 ? static_cast<ship_data_model::AlertCategory>(category) : ship_data_model::AlertCategory::other;
        key.system = static_cast<uint8_t>(system);
        key.id = static_cast<uint16_t>(id);
        return true;
    }

    static void set_alert(Context& c, ship_data_model::DeviceAlertData& alert, const ship_data_model::DeviceAlertReport& report) {
        alert.report.set(report, c.now);
        c.result.records[c.result.record_count++] = {Table::Alerts, c.model.notifications.device_alerts.slot(alert)};
    }

    static void alert(Context& c) {
        using State = ship_data_model::AlertState;
        ship_data_model::DeviceAlertKey key;
        if (!alert_key(c, key)) return;
        uint64_t state, cause = 0;
        if (!c.in.raw(216, 8, state) || state >= 0xfd) return; // it does not say
        c.in.raw(104, 16, cause);
        const bool active = state > 1; // 0 is disabled, 1 is normal
        ship_data_model::DeviceAlertData* silent = nullptr;
        auto* alert = ship_data_model::touch_device_alert(c.model.notifications.device_alerts, key, active, c.now, &silent);
        if (silent) {
            auto report = silent->report.value;
            report.state = State::normal;
            set_alert(c, *silent, report);
            c.result.alert_ended = true;
        }
        if (!alert) return;
        auto report = alert->report.value;
        // One of two tanks that is fine again does not end the alert of the other.
        if (!active && report.state == State::active && report.cause != cause) return;
        report.severity = key.severity;
        report.state = active ? State::active : State::normal;
        report.silenced = c.in.flag(128) || state == 3;
        report.acknowledged = c.in.flag(129) || state == 4;
        report.cause = static_cast<uint16_t>(cause);
        // The text may have been sent before we listened, and the alert must
        // not wait for it.
        if (!report.text[0]) snprintf(report.text, sizeof(report.text), "NMEA 2000 alert %u", static_cast<unsigned>(key.id));
        set_alert(c, *alert, report);
    }

    static void alert_text(Context& c) {
        ship_data_model::DeviceAlertKey key;
        if (!alert_key(c, key)) return;
        ship_data_model::DeviceAlertReport texts;
        size_t at = 17;
        if (!c.in.variable_text(at, texts.text, sizeof(texts.text))) return;
        if (skip_text(c, at) && !c.in.variable_text(at, texts.location, sizeof(texts.location))) texts.location[0] = '\0';
        auto* alert = ship_data_model::touch_device_alert(c.model.notifications.device_alerts, key, false, c.now);
        if (!alert) return;
        auto report = alert->report.value;
        if (strcmp(report.text, texts.text) == 0 && strcmp(report.location, texts.location) == 0) return;
        copy(report.text, texts.text);
        copy(report.location, texts.location);
        set_alert(c, *alert, report);
    }

    // Digital selective calling of a VHF radio.
    static void dsc_call(Context& c) {
        auto& call = c.model.comm.dsc.latest_call;
        uint32_t format;
        // A call that is cut short must not take the place of a real one.
        if (!c.in.integer(0, 8, format) || c.in.size() < 21) return;
        call = {};
        stamp(c, call);
        call.first_seen_us = c.now;
        call.format_specifier.set(static_cast<int32_t>(format), c.now);
        number(c, 8, 8, 1, call.category);
        dsc_address(c, 2, call.sender_mmsi);
        number(c, 56, 8, 1, call.nature_or_first_telecommand);
        number(c, 64, 8, 1, call.communication_or_second_telecommand);
        size_t at = 21;
        if (skip_text(c, at)) { // a telephone number
            double lat, lon, seconds;
            if (coordinates(c, at * 8, at * 8 + 32, 32, 1e-7, lat, lon)) {
                call.latitude_deg.set(lat, c.now);
                call.longitude_deg.set(lon, c.now);
            }
            if (c.in.number(at * 8 + 64, 32, 0.0001, seconds) && seconds < 86401) call.utc_time_s.set(static_cast<Real>(seconds), c.now);
            dsc_address(c, at + 12, call.address_or_distress_mmsi);
            uint64_t end;
            if (c.in.raw(at * 8 + 136, 8, end)) { // 117 asks for an acknowledgement
                if (end == 122) call.end_signal_type = ship_data_model::DscEndSignalType::ack;
                if (end == 127) call.end_signal_type = ship_data_model::DscEndSignalType::end_of_sequence;
            }
        }
        ship_data_model::commit_latest_dsc_call(c.model, c.now);
        c.result.dsc = true;
    }

    // Ten digits, two in a byte. An MMSI has nine and a 0 after them.
    static void dsc_address(Context& c, size_t start_byte, char (&out)[16]) {
        char digits[11];
        for (size_t i = 0; i < 5; ++i) {
            uint64_t pair;
            if (!c.in.raw((start_byte + i) * 8, 8, pair) || pair > 99) return;
            digits[2 * i] = static_cast<char>('0' + pair / 10);
            digits[2 * i + 1] = static_cast<char>('0' + pair % 10);
        }
        digits[digits[9] == '0' ? 9 : 10] = '\0';
        if (strspn(digits, "0") != strlen(digits)) copy(out, digits);
    }

    // Messages of the makers of autopilots.
    bool autopilot(uint32_t pgn, Context& c) {
        using Mode = ship_data_model::AutopilotMode;
        constexpr uint64_t Raymarine = 1851, Simrad = 1857;
        uint64_t manufacturer, industry, mode, detail;
        if ((pgn < 65280 || pgn > 65535) && pgn != 126720) return false;
        if (!c.in.raw(0, 11, manufacturer) || !c.in.raw(13, 3, industry) || industry != 4) return false;
        auto& pilot = c.model.autopilot.controller;
        auto& imu = c.model.ins.imu;
        auto& command = c.model.route.heading_steering_command;
        auto wind = [&](size_t start) {
            double angle;
            if (c.in.number(start, 16, Angle, angle)) pilot.wind_angle_command_deg.set(static_cast<Real>(signed_angle(angle)), c.now);
        };
        auto state = [&](bool enabled, Mode steering = Mode::compass) {
            pilot.enabled.value = enabled;
            if (enabled) pilot.mode.value = steering;
            c.result.pilot_state = true;
        };
        if (manufacturer == Raymarine) {
            switch (pgn) {
            case 65345: wind(16); return true;
            case 65359: // the heading the pilot measures
                number(c, 24, 16, Angle, imu.heading_true_deg);
                number(c, 40, 16, Angle, imu.heading_magnetic_deg);
                imu.last_update_us = c.now;
                return true;
            case 65360: { // the heading it steers
                const bool is_true = number(c, 24, 16, Angle, command.heading_true_deg);
                const bool magnetic = number(c, 40, 16, Angle, command.heading_magnetic_deg);
                if (is_true || magnetic) stamp(c, command);
                return true;
            }
            case 65379:
                if (!c.in.raw(16, 16, mode)) return true;
                if (mode == 0 && c.in.raw(32, 16, detail)) detail == 1 ? state(true, Mode::wind) : state(false);
                else if (mode == 64) state(true);
                else if (mode == 256) state(true, Mode::wind);
                else if (mode == 384 || mode == 385) state(true, Mode::nav);
                return true;
            case 126720: // from a SeaTalk 1 pilot behind a converter
                if (!c.in.raw(16, 24, detail) || detail != 0x8481f0) return false;
                if (!c.in.raw(64, 8, mode) || !c.in.raw(72, 8, detail)) return true;
                if ((mode == 0 || mode == 64 || mode == 68 || mode == 72) && detail == 0) state(false);
                else if (mode == 66 && (detail == 0 || detail == 4)) state(true);
                else if (mode == 70 && detail <= 12 && detail % 4 == 0) state(true, Mode::wind);
                else if (mode == 74 && detail == 0) state(true, Mode::nav);
                return true;
            default: return false;
            }
        }
        if (manufacturer == Simrad) {
            switch (pgn) {
            case 65305:
                if (!c.in.raw(24, 8, detail) || detail != 10) return false;
                if (!c.in.raw(32, 16, mode)) return true;
                if (mode & 1u << 6) state(true, Mode::nav);
                else if (mode & 1u << 10) state(true, Mode::wind);
                else if (mode & (1u << 4 | 1u << 8)) state(true); // heading, or no drift
                else if (mode & 1u << 3) state(false);
                return true;
            case 65341:
                if (!c.in.raw(32, 8, mode)) return true;
                if (mode == 3) wind(48);
                else if ((mode == 2 || mode == 10 || mode == 11) && number(c, 48, 16, Angle, command.heading_magnetic_deg)) stamp(c, command);
                return true;
            default: return false;
            }
        }
        return false;
    }

    // SAE J1939, which an engine may speak on the same wires. The engines have
    // the addresses 0 and 1.
    bool truck_engine(uint32_t pgn, Context& c) {
        switch (pgn) {
        case 61443: case 61444: case 65253: case 65262: case 65263: case 65266: case 65270: case 65271: break;
        default: return false;
        }
        if (c.source > 1) return false;
        auto* engine = record(c, Table::Engines, c.model.propulsion.engines, c.source);
        if (!engine) return true;
        auto set = [&](size_t byte, unsigned size, double resolution, double offset, Value<Real>& out) {
            uint64_t value, high;
            // The highest byte of a value that is there is at most 0xfa.
            if (!c.in.raw(byte * 8, size * 8, value) || !c.in.raw((byte + size - 1) * 8, 8, high) || high > 0xfa) return;
            out.set(static_cast<Real>(static_cast<double>(value) * resolution + offset), c.now);
        };
        constexpr double ToKelvin = ZeroCelsius - 273;
        switch (pgn) {
        case 61443: set(2, 1, 0.01, 0, engine->load_ratio); break;
        case 61444:
            set(2, 1, 0.01, -1.25, engine->torque_ratio);
            set(3, 2, 0.125 / 60, 0, engine->speed_hz);
            break;
        case 65253: set(0, 4, 0.05 * 3600, 0, engine->run_time_s); break;
        case 65262:
            set(0, 1, 1, ZeroCelsius - 40, engine->temperature_k);
            set(2, 2, 0.03125, ToKelvin, engine->oil_temperature_k);
            break;
        case 65263:
            set(0, 1, 4000, 0, engine->fuel_pressure_pa);
            set(3, 1, 4000, 0, engine->oil_pressure_pa);
            set(6, 1, 2000, 0, engine->coolant_pressure_pa);
            break;
        case 65266: set(0, 2, 0.05 / 3.6e6, 0, engine->fuel_rate_m3_s); break;
        case 65270:
            set(1, 1, 2000, 0, engine->boost_pressure_pa);
            set(5, 2, 0.03125, ToKelvin, engine->exhaust_temperature_k);
            break;
        case 65271: set(2, 2, 0.05, 0, engine->alternator_voltage_v); break;
        }
        return true;
    }

    // Every AIS PGN starts with the message type, the repeat indicator and the MMSI.
    struct AisHeader {
        int32_t type = 0, repeat = 0, mmsi = 0;
        bool own = false;
    };

    static bool ais_header(Context& c, size_t transceiver_start, AisHeader& out) {
        uint64_t type, repeat, transceiver;
        uint32_t mmsi;
        if (!c.in.raw(0, 6, type) || !c.in.raw(6, 2, repeat) || !c.in.integer(8, 32, mmsi) || !mmsi || mmsi > 999999999) return false;
        out.type = static_cast<int32_t>(type);
        out.repeat = static_cast<int32_t>(repeat);
        out.mmsi = static_cast<int32_t>(mmsi);
        // 2 and 3: sent by this vessel's transponder. 4: known to it but not sent.
        out.own = c.in.raw(transceiver_start, 5, transceiver) && transceiver >= 2 && transceiver <= 4;
        return true;
    }

    static ship_data_model::AisTargetData<Real>& ais_target(Context& c, const AisHeader& header) {
        auto& target = ship_data_model::ais_touch_target(c.model.ais.targets, header.mmsi, c.by);
        target.last_message_type.set(header.type, c.now);
        target.repeat_indicator.set(header.repeat, c.now);
        c.result.ais_target = true;
        return target;
    }

    static ship_data_model::AisOwnVesselData<Real>& ais_own_vessel(Context& c, const AisHeader& header) {
        auto& own = c.model.ais.own_vessel;
        if (own.valid && own.mmsi.value != header.mmsi) own = {};
        own.source.value = c.by.source;
        own.message_type.set(header.type, c.now);
        own.repeat_indicator.set(header.repeat, c.now);
        own.mmsi.set(header.mmsi, c.now);
        if (!own.valid) own.first_seen_us = c.now;
        own.valid = true;
        own.last_seen_us = c.now;
        c.result.ais_own_vessel = true;
        return own;
    }

    // The fields that the position PGNs share.
    template<typename Report>
    static void ais_position(Context& c, Report& report, double speed_resolution, size_t speed_start = 128) {
        report.position_accuracy = c.in.flag(104);
        report.raim = c.in.flag(105);
        double lat, lon;
        if (coordinates(c, 72, 40, 32, 1e-7, lat, lon)) {
            report.latitude_deg.set(lat, c.now);
            report.longitude_deg.set(lon, c.now);
        }
        if constexpr (has_motion<Report>(0)) {
            uint64_t second;
            if (c.in.raw(106, 6, second) && second < 60) report.timestamp_s.set(static_cast<int32_t>(second), c.now);
            number(c, 112, 16, Angle, report.course_over_ground_deg);
            number(c, speed_start, 16, speed_resolution * Knots, report.speed_over_ground_kn);
        }
    }
    template<typename Report>
    static constexpr auto has_motion(int) -> decltype(Report{}.course_over_ground_deg, true) { return true; }
    template<typename Report>
    static constexpr bool has_motion(long) { return false; }

    template<typename Destination>
    static void ais_name(Context& c, Destination& out, const char* name) {
        copy(out.vessel_name, name);
        if constexpr (is_target<Destination>()) {
            out.local(ship_data_model::AisField::Name);
            out.name_input_id = c.by.input_id;
        }
        out.last_static_update_us = c.now;
    }
    template<typename Destination>
    static constexpr bool is_target() { return std::is_same<Destination, ship_data_model::AisTargetData<Real>>::value; }

    template<size_t N>
    static void copy(char (&out)[N], const char* text) {
        size_t n = 0;
        for (; n + 1 < N && text[n]; ++n) out[n] = text[n];
        out[n] = '\0';
    }

    template<typename Destination>
    static void ais_class(Destination& out, bool class_b) {
        if constexpr (is_target<Destination>()) {
            out.local(ship_data_model::AisField::Class);
#ifndef ARDUINO
            out.class_known = true;
#endif
        }
        out.class_b = class_b;
    }

    // Zero means "unknown" in AIS for the ship type and for all dimensions.
    template<typename Destination>
    static void ais_ship_type(Context& c, size_t start, Destination& out) {
        uint64_t type;
        if (!c.in.raw(start, 8, type) || !type || type == 0xff) return;
        if constexpr (is_target<Destination>()) out.local(ship_data_model::AisField::ShipType);
        out.ship_type.set(static_cast<int32_t>(type), c.now);
    }

    // Length, beam, and the antenna's distance from starboard and from the bow.
    template<typename Destination>
    static void ais_dimensions(Context& c, size_t start, Destination& out) {
#ifndef ARDUINO
        if constexpr (is_target<Destination>()) {
            double length = 0, beam = 0;
            c.in.number(start, 16, 0.1, length);
            c.in.number(start + 16, 16, 0.1, beam);
            if (length > 0) {
                out.local(ship_data_model::AisField::Length);
                out.length_m.set(static_cast<Real>(length), c.now);
                number(c, start + 48, 16, 0.1, out.antenna_from_bow_m);
            }
            if (beam > 0) {
                out.local(ship_data_model::AisField::Beam);
                out.beam_m.set(static_cast<Real>(beam), c.now);
                number(c, start + 32, 16, 0.1, out.antenna_from_starboard_m);
            }
        }
#endif
        (void)c; (void)start; (void)out;
    }

    // Calls f with the own vessel or with the target the message is about.
    template<typename F>
    static void ais_vessel(Context& c, const AisHeader& header, F&& f) {
        if (header.own) f(ais_own_vessel(c, header));
        else f(ais_target(c, header));
    }

    bool ais(uint32_t pgn, Context& c) {
        using Field = ship_data_model::AisField;
        AisHeader header;
        char text[96];
        switch (pgn) {
        case 129038: // class A position
        case 129039: // class B position
        case 129040: { // class B extended position
            const bool class_b = pgn != 129038, extended = pgn == 129040;
            if (!ais_header(c, extended ? 422 : 163, header)) return true;
            ship_data_model::AisPositionReportData<Real> report;
            ais_position(c, report, 0.01);
            number(c, 168, 16, Angle, report.true_heading_deg);
            uint64_t status;
            if (!class_b) {
                signed_number(c, 184, 16, 3.125e-05 * Degrees * 60, report.rate_of_turn_deg_min);
                if (c.in.raw(200, 4, status)) report.navigation_status.set(static_cast<int32_t>(status), c.now);
            }
            ais_vessel(c, header, [&](auto& vessel) {
                ship_data_model::ais_apply_position(vessel, report, class_b, c.by);
                if (!extended) return;
                ais_ship_type(c, 160, vessel);
                ais_dimensions(c, 192, vessel);
                if (c.in.text(32, 20, text, sizeof(text))) ais_name(c, vessel, text);
            });
            return true;
        }

        case 129041: { // aid to navigation
            if (!ais_header(c, 200, header) || header.own) return true;
            ship_data_model::AisAidToNavigationData<Real> report;
            ais_position(c, report, 0);
            auto& target = ais_target(c, header);
            if (ship_data_model::ais_commit_coordinates(report, target, c.by)) target.stale = false;
            uint64_t type;
            if (c.in.raw(176, 5, type)) target.aid_type.set(static_cast<int32_t>(type), c.now);
            ais_dimensions(c, 112, target);
            if (c.in.variable_text(26, text, sizeof(text))) ais_name(c, target, text);
            target.local(Field::Special);
            target.aid_to_navigation = true;
#ifndef ARDUINO
            target.virtual_aid.set(c.in.flag(182), c.now);
#endif
            return true;
        }

        case 129793: { // base station
            if (!ais_header(c, 163, header) || header.own) return true;
            ship_data_model::AisBaseStationData<Real> report;
            ais_position(c, report, 0);
            auto& target = ais_target(c, header);
            if (ship_data_model::ais_commit_coordinates(report, target, c.by)) target.stale = false;
            target.local(Field::Special);
            target.base_station = true;
            return true;
        }

        case 129794: { // class A static and voyage data
            if (!ais_header(c, 592, header)) return true;
            ais_vessel(c, header, [&](auto& vessel) { class_a_static(c, vessel); });
            return true;
        }

        case 129798: { // search and rescue aircraft
            if (!ais_header(c, 163, header) || header.own) return true;
            ship_data_model::AisSarAircraftPositionData<Real> report;
            ais_position(c, report, 0.1);
            auto& target = ais_target(c, header);
            if (ship_data_model::ais_commit_coordinates(report, target, c.by)) target.stale = false;
            if (report.speed_over_ground_kn.valid) {
                target.local(Field::Speed);
                target.speed_over_ground_kn = report.speed_over_ground_kn;
            }
            if (report.course_over_ground_deg.valid) {
                target.local(Field::Course);
                target.course_over_ground_deg = report.course_over_ground_deg;
            }
            if (report.timestamp_s.valid) target.timestamp_s = report.timestamp_s;
#ifndef ARDUINO
            signed_number(c, 168, 32, 0.01, target.altitude_m);
#endif
            target.local(Field::Special);
            target.sar_aircraft = true;
            return true;
        }

        case 129801: // safety message to one vessel
        case 129802: // safety message to all
            if (!ais_header(c, 41, header) || header.own) return true;
            safety_message(c, header, pgn == 129801);
            return true;

        case 129809: // class B static data, part A
            if (!ais_header(c, 200, header)) return true;
            ais_vessel(c, header, [&](auto& vessel) {
                if (c.in.text(5, 20, text, sizeof(text))) ais_name(c, vessel, text);
                ais_class(vessel, true);
            });
            return true;

        case 129810: // class B static data, part B
            if (!ais_header(c, 264, header)) return true;
            ais_vessel(c, header, [&](auto& vessel) {
                ais_ship_type(c, 40, vessel);
                if (c.in.text(13, 7, text, sizeof(text))) ais_call_sign(vessel, text);
                // Auxiliary craft have their mother ship's MMSI in place of these.
                if (header.mmsi / 10000000 != 98) ais_dimensions(c, 160, vessel);
                ais_class(vessel, true);
                vessel.last_static_update_us = c.now;
            });
            return true;

        default: return false;
        }
    }

    template<typename Destination>
    static void ais_call_sign(Destination& out, const char* text) {
        if constexpr (is_target<Destination>()) out.local(ship_data_model::AisField::CallSign);
        copy(out.call_sign, text);
    }

    template<typename Destination>
    static void class_a_static(Context& c, Destination& vessel) {
        char text[24];
        uint32_t imo;
        if (c.in.integer(40, 32, imo) && imo) vessel.imo_number.set(static_cast<int32_t>(imo), c.now);
        if (c.in.text(9, 7, text, sizeof(text))) ais_call_sign(vessel, text);
        if (c.in.text(16, 20, text, sizeof(text))) ais_name(c, vessel, text);
        ais_ship_type(c, 288, vessel);
        ais_dimensions(c, 296, vessel);
        if (c.in.text(53, 20, text, sizeof(text))) {
            if constexpr (is_target<Destination>()) vessel.local(ship_data_model::AisField::Destination);
            copy(vessel.destination, text);
        }
#ifndef ARDUINO
        if constexpr (is_target<Destination>()) {
            int year, month, day;
            if (date(c, 360, year, month, day)) {
                vessel.eta_month.set(month, c.now);
                vessel.eta_day.set(day, c.now);
            }
            double seconds, draught;
            if (c.in.number(376, 32, 0.0001, seconds) && seconds < 86400) {
                vessel.eta_hour.set(static_cast<int32_t>(seconds) / 3600, c.now);
                vessel.eta_minute.set(static_cast<int32_t>(seconds) / 60 % 60, c.now);
            }
            if (c.in.number(408, 16, 0.01, draught) && draught > 0) vessel.draught_m.set(static_cast<Real>(draught), c.now);
        }
#endif
        ais_class(vessel, false);
        vessel.last_static_update_us = c.now;
    }

    static void safety_message(Context& c, const AisHeader& header, bool addressed) {
        char text[96];
        if (!c.in.variable_text(addressed ? 11 : 6, text, sizeof(text))) return;
        auto& out = c.model.ais.safety_text;
        out = {};
        uint32_t destination = 0;
        if (addressed && c.in.integer(48, 32, destination)) {
            out.destination_mmsi.set(static_cast<int32_t>(destination), c.now);
            out.retransmit = c.in.flag(86);
        }
        stamp(c, out);
        out.message_type.set(header.type, c.now);
        out.repeat_indicator.set(header.repeat, c.now);
        out.mmsi.set(header.mmsi, c.now);
        copy(out.text, text);
        auto& target = ais_target(c, header);
#ifndef ARDUINO
        copy(target.safety_text, text);
        target.safety_us = c.now;
        target.safety_input_id = c.by.input_id;
        target.safety_destination = static_cast<int32_t>(destination);
#else
        (void)target;
#endif
        c.result.ais_safety = true;
    }
};

} // namespace n2k
