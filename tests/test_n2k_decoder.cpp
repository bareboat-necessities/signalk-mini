// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// NMEA 2000 messages in the ship data model. The NMEA2000 library writes the
// messages, so its idea of the layouts checks the decoder's own.

#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <initializer_list>
#include <memory>
#include <string>
#include <vector>

#include <n2k/library.hpp>
#include <signalk_mini/nmea2000_input.hpp>

#define REQUIRE(x) do { if (!(x)) { fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); exit(1); } } while (0)
#define NEAR(a, b, e) do { const double a_ = (a), b_ = (b); if (!(fabs(a_ - b_) <= (e))) { fprintf(stderr, "NEAR FAILED %s:%d got=%.10g expected=%.10g\n", __FILE__, __LINE__, a_, b_); exit(2); } } while (0)
#define VALUE(stamp, b, e) do { REQUIRE((stamp).valid); NEAR((stamp).value, b, e); } while (0)

using namespace signalk_mini;
using namespace ship_data_model;

namespace {
constexpr SourceId Can = FirstConnectorSourceId;
constexpr uint8_t Gps = 20, Other = 21;
constexpr double Pi = 3.14159265358979323846;
constexpr double Knot = 1852.0 / 3600;
constexpr uint16_t Day = 20454; // 2026-01-01

struct Bus {
    std::unique_ptr<ModelStore<float>> owned = std::make_unique<ModelStore<float>>();
    ModelStore<float>& store = *owned;
    DataModel<float>& model = store.model();
    Nmea2000Input<float> input{store};
    uint64_t now = 1000000;
    tN2kMsg msg;

    bool raw(uint32_t pgn, const std::vector<uint8_t>& data, uint8_t source = Gps) {
        return input.feed({pgn, source, data.data(), data.size()}, Can, now);
    }
    // Sends what the library put into msg, and clears it.
    void send(uint8_t source = Gps) {
        REQUIRE(raw(static_cast<uint32_t>(msg.PGN), {msg.Data, msg.Data + msg.DataLen}, source));
        msg.Clear();
    }
    bool from(ModelField field, uint8_t source) const {
        return store.has_value(field) && store.receiver_for(field) == Nmea2000Input<float>::receiver(Can, source);
    }
    // The fields changed since the last call.
    std::vector<ModelField> changes() {
        std::vector<ModelField> out;
        ModelChange change;
        while (store.changes().pop(change)) out.push_back(change.field);
        return out;
    }
};

bool has(const std::vector<ModelField>& list, ModelField field) {
    for (auto f : list) if (f == field) return true;
    return false;
}

void fields() {
    const uint8_t data[] = {0xff, 0x12, 0x34, 0xfd, 0xff, 0xfc, 0x7f, 0x01, 0x80, 0x0e};
    const n2k::Fields in(n2k::Message{0, 0, data, sizeof(data)});
    uint32_t u = 7;
    int64_t s = 7;
    REQUIRE(!in.integer(0, 8, u) && u == 7);
    REQUIRE(in.integer(8, 16, u) && u == 0x3412);
    REQUIRE(in.integer(12, 8, u) && u == 0x41); // not on a byte boundary
    REQUIRE(!in.integer(24, 16, u));            // reserved, the first of the three codes
    REQUIRE(in.signed_integer(40, 16, s) && s == 0x7ffc);
    REQUIRE(in.signed_integer(56, 16, s) && s == -32767);
    REQUIRE(!in.integer(72, 4, u));             // 14, error
    REQUIRE(in.integer(76, 4, u) && u == 0);
    REQUIRE(!in.integer(76, 5, u));             // ends behind the message
    REQUIRE(!in.integer(80, 8, u));
    bool on = false;
    REQUIRE(in.on_off(56, on) && on);
    REQUIRE(!in.on_off(0, on) && !in.on_off(74, on)); // 3, and 3 of 0x0e
    const uint8_t codes[] = {0x7f, 0x7e, 0x7d, 0x7c, 0x80};
    for (size_t i = 0; i < 5; ++i) {
        const n2k::Fields one(n2k::Message{0, 0, codes + i, 1});
        REQUIRE(one.signed_integer(0, 8, s) == (i >= 3));
    }
    REQUIRE(s == -128);
    char text[8];
    const uint8_t name[] = {'A', 'B', ' ', '@', '@', 'x', '@', '@', 5, 1, 'O', 'K', 0xff, 6, 0, 'H', 0, 0x20, 0x20, 9, 1, 'Z'};
    const n2k::Fields words(n2k::Message{0, 0, name, sizeof(name)});
    REQUIRE(words.text(0, 5, text, sizeof(text)) && !strcmp(text, "AB"));
    REQUIRE(!words.text(6, 2, text, sizeof(text)));
    REQUIRE(words.text(0, 2, text, 2) && !strcmp(text, "A"));
    REQUIRE(words.variable_text(8, text, sizeof(text)) && !strcmp(text, "OK"));
    REQUIRE(words.variable_text(13, text, sizeof(text)) && !strcmp(text, "H?"));
    REQUIRE(!words.variable_text(19, text, sizeof(text))); // longer than the message
}

void navigation() {
    Bus bus;
    auto& m = bus.model;
    SetN2kPGN127250(bus.msg, 1, 1.5, -0.05, 0.1, N2khr_magnetic);
    bus.send();
    VALUE(m.ins.imu.heading_magnetic_deg, 1.5 * 180 / Pi, 1e-3);
    VALUE(m.ins.imu.magnetic_deviation_deg, -0.05 * 180 / Pi, 1e-3);
    VALUE(m.ins.imu.magnetic_variation_deg, 0.1 * 180 / Pi, 1e-3);
    REQUIRE(!m.ins.imu.heading_true_deg.valid);
    SetN2kPGN127250(bus.msg, 1, 1.6, N2kDoubleNA, N2kDoubleNA, N2khr_true);
    bus.changes();
    bus.send();
    VALUE(m.ins.imu.heading_true_deg, 1.6 * 180 / Pi, 1e-3);
    VALUE(m.ins.imu.magnetic_variation_deg, 0.1 * 180 / Pi, 1e-3); // kept
    auto changes = bus.changes();
    REQUIRE(changes.size() == 1 && changes[0] == ModelField::ImuHeadingTrueDeg);
    SetN2kPGN127250(bus.msg, 1, 2.0, N2kDoubleNA, N2kDoubleNA, N2khr_Unavailable);
    bus.send();
    REQUIRE(bus.changes().empty());

    SetN2kPGN127251(bus.msg, 1, -0.02);
    bus.send();
    VALUE(m.ins.imu.heading_rate_lowpass_deg_s, -0.02 * 180 / Pi, 1e-4);
    SetN2kPGN127257(bus.msg, 1, 0.3, -0.1, 0.2);
    bus.send();
    VALUE(m.ins.imu.yaw_deg, 0.3 * 180 / Pi, 1e-2);
    VALUE(m.ins.imu.pitch_deg, -0.1 * 180 / Pi, 1e-2);
    VALUE(m.ins.imu.roll_deg, 0.2 * 180 / Pi, 1e-2);

    SetN2kPGN127245(bus.msg, 0.1, 0);
    bus.send();
    SetN2kPGN127245(bus.msg, 0.4, 1); // a second rudder does not alternate with the first
    bus.send();
    VALUE(m.steering.rudder.angle_deg, 0.1 * 180 / Pi, 1e-2);

    SetN2kPGN128259(bus.msg, 1, 3.0);
    bus.changes();
    bus.send();
    VALUE(m.sea.speed_kn, 3.0 / Knot, 1e-3);
    REQUIRE(!m.gnss.fix.speed_kn.valid);
    changes = bus.changes();
    REQUIRE(changes.size() == 2 && has(changes, ModelField::SeaSpeedKn) && has(changes, ModelField::SeaWaterSpeedReference));
    SetN2kPGN128275(bus.msg, Day, 0, 1852000.0, 18520.0);
    bus.send();
    VALUE(m.route.log.total_distance_nmi, 1000, 1e-3);
    VALUE(m.route.log.trip_distance_nmi, 10, 1e-3);

    SetN2kPGN130576(bus.msg, 40, -25);
    bus.send();
    VALUE(m.steering.trim_tabs.port_ratio, 0.4, 1e-5);
    VALUE(m.steering.trim_tabs.starboard_ratio, -0.25, 1e-5);

    // Set and drift: true, 1 rad, 0.5 m/s.
    REQUIRE(bus.raw(129291, {1, 0xfc, 0x10, 0x27, 50, 0, 0xff, 0xff}));
    VALUE(m.sea.current_direction_deg, 180 / Pi, 1e-3);
    VALUE(m.sea.current_speed_kn, 0.5 / Knot, 1e-4);
    REQUIRE(bus.from(ModelField::SeaCurrentSpeedKn, Gps));
}

void depth() {
    Bus bus;
    auto& sea = bus.model.sea;
    SetN2kPGN128267(bus.msg, 1, 10, 0.5); // the transducer is half a metre under water
    bus.send();
    VALUE(sea.depth_m, 10, 1e-4);
    VALUE(sea.depth_offset_m, 0.5, 1e-4);
    VALUE(sea.depth_below_surface_m, 10.5, 1e-4);
    REQUIRE(!sea.depth_below_keel_m.valid && !sea.transducer_to_keel_m.valid);
    SetN2kPGN128267(bus.msg, 1, 11, -1.2); // the keel is deeper than the transducer
    bus.send();
    VALUE(sea.depth_below_keel_m, 9.8, 1e-4);
    VALUE(sea.transducer_to_keel_m, 1.2, 1e-4);
    VALUE(sea.depth_offset_m, 0.5, 1e-4);
    SetN2kPGN128267(bus.msg, 1, N2kDoubleNA, 0);
    bus.changes();
    bus.send();
    REQUIRE(bus.changes().empty());
    VALUE(sea.depth_m, 11, 1e-4);
}

void wind() {
    Bus bus;
    auto& w = bus.model.wind;
    SetN2kPGN130306(bus.msg, 1, 5, 2 * Pi - 0.5, N2kWind_Apparent);
    bus.send();
    VALUE(w.apparent.direction_deg, -0.5 * 180 / Pi, 1e-2);
    VALUE(w.apparent.speed_kn, 5 / Knot, 1e-3);
    REQUIRE(!w.truewind.speed_kn.valid && !w.true_angle_deg.valid);
    SetN2kPGN130306(bus.msg, 1, 6, 0.7, N2kWind_True_water);
    bus.send();
    VALUE(w.true_angle_deg, 0.7 * 180 / Pi, 1e-2);
    VALUE(w.truewind.speed_kn, 6 / Knot, 1e-3);
    SetN2kPGN130306(bus.msg, 1, 7, 4, N2kWind_True_North);
    bus.send();
    VALUE(w.truewind.direction_deg, 4 * 180 / Pi, 1e-2);
    VALUE(w.speed_over_ground_kn, 7 / Knot, 1e-3);
    VALUE(w.truewind.speed_kn, 6 / Knot, 1e-3); // through the water still
    SetN2kPGN130306(bus.msg, 1, 8, 4.1, N2kWind_Magnetic);
    bus.send();
    VALUE(w.truewind.direction_magnetic_deg, 4.1 * 180 / Pi, 1e-2);
    bus.changes();
    SetN2kPGN130306(bus.msg, 1, 9, 1, N2kWind_Error);
    bus.send();
    SetN2kPGN130306(bus.msg, 1, N2kDoubleNA, N2kDoubleNA, N2kWind_Apparent);
    bus.send();
    REQUIRE(bus.changes().empty());
    VALUE(w.apparent.speed_kn, 5 / Knot, 1e-3);
}

void position_report(Bus& bus, double lat, tN2kGNSSmethod method, double seconds, uint8_t source = Gps) {
    SetN2kPGN129029(bus.msg, 1, Day, seconds, lat, -70.5, 12.3, N2kGNSSt_GPSSBASWAAS, method, 9, 0.8, 1.4, -30.5, 1, N2kGNSSt_GPS, 133, 4);
    bus.send(source);
}

void position() {
    Bus bus;
    auto& fix = bus.model.gnss.fix;
    position_report(bus, 42.123456789, N2kGNSSm_DGNSS, 36000.5);
    REQUIRE(fix.fix_valid.valid && fix.fix_valid.value);
    VALUE(fix.fix_lat_deg, 42.123456789, 1e-9);
    VALUE(fix.fix_lon_deg, -70.5, 1e-9);
    VALUE(fix.fix_alt_msl_m, 12.3, 1e-4);
    VALUE(fix.geoidal_separation_m, -30.5, 1e-4);
    VALUE(fix.hdop, 0.8, 1e-5);
    VALUE(bus.model.gnss.dop_active_satellites.pdop, 1.4, 1e-5);
    REQUIRE(fix.fix_quality.value == 2 && fix.satellites_used.value == 9 && fix.dgps_station_id.value == 133);
    VALUE(fix.dgps_age_s, 4, 1e-5);
    REQUIRE(fix.gnss_system.value == GnssSystem::gps_sbas && fix.integrity.valid);
    REQUIRE(fix.utc_us.valid && fix.utc_us.value == (Day * int64_t{86400} + 36000) * 1000000 + 500000);
    REQUIRE(fix.date_year.value == 2026 && fix.date_month.value == 1 && fix.date_day.value == 1);
    for (auto field : {ModelField::GnssFixLatDeg, ModelField::GnssTimestampS, ModelField::GnssSystemType, ModelField::GnssIntegrityState, ModelField::GnssDopActivePdop})
        REQUIRE(bus.from(field, Gps));

    SetN2kPGN129026(bus.msg, 1, N2khr_true, 1.0, 4.0);
    bus.send();
    VALUE(fix.track_deg, 180 / Pi, 1e-3);
    VALUE(fix.speed_kn, 4 / Knot, 1e-3);
    SetN2kPGN129026(bus.msg, 1, N2khr_magnetic, 1.1, 4.0);
    bus.send();
    VALUE(fix.track_deg, 180 / Pi, 1e-3);
    VALUE(fix.track_magnetic_deg, 1.1 * 180 / Pi, 1e-3);
    REQUIRE(bus.from(ModelField::GnssTrackMagneticDeg, Gps));
    SetN2kPGN129025(bus.msg, 42.2, -70.6);
    bus.send();
    VALUE(fix.fix_lat_deg, 42.2, 1e-7);

    // The device loses its fix, and goes on with the last position.
    bus.now += 1000000;
    position_report(bus, N2kDoubleNA, N2kGNSSm_noGNSS, 36001.5);
    REQUIRE(!fix.fix_valid.value && !fix.fix_lat_deg.valid);
    bus.now += 100000;
    SetN2kPGN129025(bus.msg, 42.2, -70.6);
    bus.send();
    SetN2kPGN129026(bus.msg, 1, N2khr_true, 2.0, 9.0);
    bus.send();
    REQUIRE(!fix.fix_valid.value && !fix.fix_lat_deg.valid);
    REQUIRE(!fix.speed_kn.valid || fix.speed_kn.value < 9);
    // Another device can have one.
    SetN2kPGN129025(bus.msg, 42.3, -70.7);
    bus.send(Other);
    VALUE(fix.fix_lat_deg, 42.3, 1e-7);
    REQUIRE(bus.from(ModelField::GnssFixLatDeg, Other));
    // The first one again, once it reports a fix.
    bus.now += 900000;
    position_report(bus, 42.4, N2kGNSSm_GNSSfix, 36002.5);
    VALUE(fix.fix_lat_deg, 42.4, 1e-9);
    bus.now += 100000;
    SetN2kPGN129025(bus.msg, 42.41, -70.5);
    bus.send();
    VALUE(fix.fix_lat_deg, 42.41, 1e-7);

    // A loss is not remembered for ever: the device may have been set to send
    // the rapid messages only.
    position_report(bus, N2kDoubleNA, N2kGNSSm_noGNSS, 36003.5);
    bus.now += 11000000;
    SetN2kPGN129025(bus.msg, 42.5, -70.5);
    bus.send();
    VALUE(fix.fix_lat_deg, 42.5, 1e-7);

    bus.changes();
    SetN2kPGN129025(bus.msg, N2kDoubleNA, N2kDoubleNA);
    bus.send();
    SetN2kPGN129026(bus.msg, 1, N2khr_true, N2kDoubleNA, N2kDoubleNA);
    bus.send();
    REQUIRE(bus.changes().empty());
    VALUE(fix.fix_lat_deg, 42.5, 1e-7);
}

void system_time() {
    Bus bus;
    auto& fix = bus.model.gnss.fix;
    SetN2kPGN126992(bus.msg, 1, Day + 58, 100.25); // 28 February
    bus.send(Other);
    REQUIRE(fix.date_month.value == 2 && fix.date_day.value == 28);
    VALUE(fix.timestamp_s, 100.25, 1e-6);
    REQUIRE(bus.from(ModelField::GnssTimestampS, Other));
    SetN2kPGN126992(bus.msg, 1, 11016, 0); // leap day of 2000
    bus.send(Other);
    REQUIRE(fix.date_year.value == 2000 && fix.date_month.value == 2 && fix.date_day.value == 29);
    SetN2kPGN126992(bus.msg, 1, 11017, 0);
    bus.send(Other);
    REQUIRE(fix.date_month.value == 3 && fix.date_day.value == 1);
    // A system time that runs ahead must not make the next fix look old.
    position_report(bus, 42, N2kGNSSm_GNSSfix, 50000);
    bus.now += 500000;
    SetN2kPGN126992(bus.msg, 1, Day, 50010);
    bus.send();
    bus.now += 500000;
    position_report(bus, 42.1, N2kGNSSm_GNSSfix, 50001);
    VALUE(fix.fix_lat_deg, 42.1, 1e-9);
    VALUE(fix.timestamp_s, 50001, 1e-6);
}

void satellites() {
    Bus bus;
    SetN2kPGN129540(bus.msg);
    const tSatelliteInfo first{12, 0.5, 1.5, 40, 0, N2kDD124_UsedInSolutionWithoutDifferentialCorrections};
    const tSatelliteInfo second{33, -0.1, N2kDoubleNA, N2kDoubleNA, 0, N2kDD124_TrackedButNotUsedInSolution};
    REQUIRE(AppendN2kPGN129540(bus.msg, first) && AppendN2kPGN129540(bus.msg, second));
    bus.send();
    const auto& sky = bus.model.gnss.sky_view;
    REQUIRE(sky.complete && sky.observation_count == 2 && sky.satellites_in_view.value == 2 && sky.satellites_used.value == 1);
    REQUIRE(sky.observations[0].satellite_id == 12 && sky.observations[0].used && !sky.observations[1].used);
    NEAR(sky.observations[0].elevation_deg, 0.5 * 180 / Pi, 1e-2);
    NEAR(sky.observations[0].azimuth_true_deg, 1.5 * 180 / Pi, 1e-2);
    NEAR(sky.observations[0].cn0_db_hz, 40, 1e-3);
    REQUIRE(sky.observations[1].elevation_valid && !sky.observations[1].azimuth_valid && !sky.observations[1].cn0_valid);
    REQUIRE(bus.from(ModelField::GnssSatellitesInView, Gps));
    // More satellites announced than the message holds.
    REQUIRE(bus.raw(129540, {1, 0xff, 200, 5, 0, 0}));
    REQUIRE(sky.observation_count == 1);
    SetN2kPGN129539(bus.msg, 1, N2kGNSSdm_Auto, N2kGNSSdm_3D, 1.1, 1.9, N2kDoubleNA);
    bus.send();
    REQUIRE(bus.model.gnss.fix.fix_type.value == 3);
    VALUE(bus.model.gnss.fix.hdop, 1.1, 1e-5);
    VALUE(bus.model.gnss.dop_active_satellites.vdop, 1.9, 1e-5);
}

void route() {
    Bus bus;
    auto& r = bus.model.route;
    position_report(bus, 42, N2kGNSSm_GNSSfix, 36000);
    SetN2kPGN129284(bus.msg, 1, 18520, N2khr_true, false, true, N2kdct_GreatCircle, 39600, Day, 0.9, 1.0, 1, 2, 42.5, -70.25, 2.5);
    bus.changes();
    bus.send();
    VALUE(r.waypoint.distance_nmi, 10, 1e-3);
    VALUE(r.waypoint.bearing_true_deg, 180 / Pi, 1e-2);
    VALUE(r.apb.origin_to_destination_bearing_deg, 0.9 * 180 / Pi, 1e-2);
    VALUE(r.waypoint.latitude_deg, 42.5, 1e-6);
    VALUE(r.waypoint.longitude_deg, -70.25, 1e-6);
    VALUE(r.waypoint.destination_utc_time_s, 39600, 1e-2);
    VALUE(r.waypoint.destination_time_remaining_s, 3600, 1e-2);
    VALUE(r.rmb.closing_velocity_kn, 2.5 / Knot, 1e-3);
    REQUIRE(r.waypoint_arrival.arrival_circle_entered.value && !r.waypoint_arrival.perpendicular_passed.value);
    const auto changes = bus.changes();
    REQUIRE(has(changes, ModelField::RouteWaypointArrivalCircleEntered) && has(changes, ModelField::RouteWaypointDestinationTimeRemainingS));
    SetN2kPGN129283(bus.msg, 1, N2kxtem_Autonomous, false, -12);
    bus.send();
    VALUE(r.apb.xte_nmi, -12.0 / 1852, 1e-6);
    SetN2kPGN129283(bus.msg, 1, N2kxtem_Autonomous, true, 500);
    bus.changes();
    bus.send();
    REQUIRE(bus.changes().empty());

    SetN2kPGN129285(bus.msg, 0, 1, 2, N2kdir_forward, "Home", N2kDD002_No);
    REQUIRE(AppendN2kPGN129285(bus.msg, 1, "Harbour", 42, -70));
    REQUIRE(AppendN2kPGN129285(bus.msg, 2, "", 42.5, -70.25));
    REQUIRE(AppendN2kPGN129285(bus.msg, 3, "Buoy", 43, -70.5));
    snprintf(r.waypoint.to_waypoint_id, sizeof(r.waypoint.to_waypoint_id), "old");
    const std::vector<uint8_t> whole(bus.msg.Data, bus.msg.Data + bus.msg.DataLen);
    bus.send();
    REQUIRE(std::string(r.active.name) == "Home" && std::string(r.waypoint.from_waypoint_id) == "Harbour");
    REQUIRE(r.waypoint.to_waypoint_id[0] == '\0'); // it has no name
    REQUIRE((bus.changes() == std::vector<ModelField>{ModelField::RouteActiveName, ModelField::RouteWaypointFromId, ModelField::RouteWaypointToId}));
    for (size_t size = 0; size < whole.size(); ++size) REQUIRE(bus.raw(129285, {whole.begin(), whole.begin() + static_cast<long>(size)}));
    REQUIRE(std::string(r.active.name) == "Home");
    SetN2kPGN129285(bus.msg, 0, 1, 3, N2kdir_forward, "", N2kDD002_No);
    bus.send();
    REQUIRE(r.active.name[0] == '\0');
}

// A course to steer, and the messages of Raymarine and Simrad pilots.
void autopilot() {
    Bus bus;
    auto& pilot = bus.model.autopilot.controller;
    auto& command = bus.model.route.heading_steering_command;
    auto steer = [&](tN2kHeadingReference reference, double heading) {
        SetN2kPGN127237(bus.msg, N2kOnOff_Off, N2kOnOff_Off, N2kOnOff_Off, N2kOnOff_Off, N2kSM_HeadingControl, N2kTM_RudderLimitControlled,
                        reference, N2kRDO_NoDirectionOrder, N2kDoubleNA, heading, N2kDoubleNA, N2kDoubleNA, N2kDoubleNA, N2kDoubleNA,
                        N2kDoubleNA, N2kDoubleNA, N2kDoubleNA);
        bus.send();
    };
    steer(N2khr_true, 1);
    VALUE(command.heading_true_deg, 180 / Pi, 1e-2);
    REQUIRE(!command.heading_magnetic_deg.valid);
    steer(N2khr_magnetic, 2);
    VALUE(command.heading_magnetic_deg, 360 / Pi, 1e-2);
    steer(N2khr_Unavailable, 3);
    steer(N2khr_true, N2kDoubleNA);
    REQUIRE((bus.changes() == std::vector<ModelField>{ModelField::RouteHeadingSteeringCommandTrueDeg, ModelField::RouteHeadingSteeringCommandMagneticDeg}));

    auto raymarine = [&](uint32_t pgn, std::vector<uint8_t> data) {
        data.insert(data.begin(), {0x3b, 0x9f});
        data.resize(pgn == 126720 ? 21 : 8, 0xff);
        REQUIRE(bus.raw(pgn, data));
    };
    auto simrad = [&](uint32_t pgn, std::vector<uint8_t> data) {
        data.insert(data.begin(), {0x41, 0x9f});
        data.resize(8, 0xff);
        return bus.raw(pgn, data);
    };
    auto is = [&](bool enabled, AutopilotMode mode) {
        const auto changes = bus.changes();
        return pilot.enabled.value == enabled && (!enabled || pilot.mode.value == mode) && has(changes, ModelField::AutopilotEnabled) &&
               bus.from(ModelField::AutopilotMode, Gps);
    };
    raymarine(65360, {0xff, 0xff, 0xff, 0x10, 0x27}); // 1 rad
    VALUE(command.heading_magnetic_deg, 180 / Pi, 1e-2);
    raymarine(65359, {0xff, 0x20, 0x4e, 0x10, 0x27});
    VALUE(bus.model.ins.imu.heading_true_deg, 360 / Pi, 1e-2);
    VALUE(bus.model.ins.imu.heading_magnetic_deg, 180 / Pi, 1e-2);
    raymarine(65345, {0x50, 0xc3}); // 5 rad
    VALUE(pilot.wind_angle_command_deg, 5 * 180 / Pi - 360, 1e-2);
    REQUIRE(has(bus.changes(), ModelField::AutopilotWindAngleCommandDeg));
    raymarine(65379, {0x40, 0, 0, 0});
    REQUIRE(is(true, AutopilotMode::compass));
    raymarine(65379, {0, 1, 0, 0});
    REQUIRE(is(true, AutopilotMode::wind));
    raymarine(65379, {0x80, 1, 0, 0});
    REQUIRE(is(true, AutopilotMode::nav));
    raymarine(65379, {0, 0, 0, 0});
    REQUIRE(is(false, AutopilotMode::nav));
    raymarine(65379, {0x77, 0x77, 0, 0}); // unknown
    REQUIRE(bus.changes().empty());
    raymarine(126720, {0xf0, 0x81, 0x84, 1, 2, 3, 0x46, 4});
    REQUIRE(is(true, AutopilotMode::wind));
    raymarine(126720, {0xf0, 0x81, 0x84, 1, 2, 3, 0x40, 0});
    REQUIRE(is(false, AutopilotMode::wind));
    REQUIRE(!bus.raw(126720, {0x3b, 0x9f, 0xf0, 0x81, 0x85, 1, 2, 3, 0x46, 4}));

    REQUIRE(simrad(65305, {0, 10, 0x10, 0}) && is(true, AutopilotMode::compass));
    REQUIRE(simrad(65305, {0, 10, 0x10, 4}) && is(true, AutopilotMode::wind));
    REQUIRE(simrad(65305, {0, 10, 0x50, 0}) && is(true, AutopilotMode::nav));
    REQUIRE(simrad(65305, {0, 10, 8, 0}) && is(false, AutopilotMode::nav));
    REQUIRE(!simrad(65305, {0, 2, 0x10, 0}));
    REQUIRE(simrad(65341, {0xff, 0xff, 2, 0xff, 0x20, 0x4e}));
    VALUE(command.heading_magnetic_deg, 360 / Pi, 1e-2);
    REQUIRE(simrad(65341, {0xff, 0xff, 3, 0xff, 0x10, 0x27}));
    VALUE(pilot.wind_angle_command_deg, 180 / Pi, 1e-2);
    bus.changes();
    // The same numbers mean other things to other makers and industries.
    REQUIRE(!bus.raw(65379, {0x3c, 0x9f, 0x40, 0, 0, 0, 0, 0}) && !bus.raw(65379, {0x3b, 0x1f, 0x40, 0, 0, 0, 0, 0}));
    REQUIRE(bus.changes().empty());
}

// Engines with SAE J1939.
void truck_engines() {
    Bus bus;
    auto& engines = bus.model.propulsion.engines;
    const std::vector<uint8_t> speed = {0xff, 0xff, 155, 0x80, 0x25, 0xff, 0xff, 0xff}; // 30%, 1200 rpm
    REQUIRE(!bus.raw(61444, speed, 2));
    REQUIRE(bus.raw(61444, speed, 1) && !engines.find(0));
    REQUIRE(bus.raw(61444, speed, 0));
    const auto* engine = engines.find(0);
    REQUIRE(engine && engines.find(1));
    VALUE(engine->speed_hz, 20, 1e-5);
    VALUE(engine->torque_ratio, 0.3, 1e-5);
    REQUIRE(bus.raw(61443, {0xff, 0xff, 75}, 0));
    VALUE(engine->load_ratio, 0.75, 1e-5);
    REQUIRE(bus.raw(65253, {0x20, 0x4e, 0, 0, 0xff, 0xff, 0xff, 0xff}, 0)); // 1000 h
    VALUE(engine->run_time_s, 3.6e6, 1);
    REQUIRE(bus.raw(65262, {120, 0xff, 0x80, 0x2b, 0xff, 0xff, 0xff, 0xff}, 0));
    VALUE(engine->temperature_k, 353.15, 1e-3);
    VALUE(engine->oil_temperature_k, 348.15, 1e-3);
    REQUIRE(bus.raw(65263, {50, 0xff, 0xff, 100, 0xff, 0xff, 40, 0xff}, 0));
    VALUE(engine->fuel_pressure_pa, 200000, 1);
    VALUE(engine->oil_pressure_pa, 400000, 1);
    VALUE(engine->coolant_pressure_pa, 80000, 1);
    REQUIRE(bus.raw(65266, {100, 0}, 0)); // 5 l/h
    VALUE(engine->fuel_rate_m3_s, 0.005 / 3600, 1e-10);
    REQUIRE(bus.raw(65270, {0xff, 60, 0xff, 0xff, 0xff, 0x20, 0x4e, 0xff}, 0));
    VALUE(engine->boost_pressure_pa, 120000, 1);
    VALUE(engine->exhaust_temperature_k, 625.15, 1e-2);
    REQUIRE(bus.raw(65271, {0xff, 0xff, 0x1c, 1, 0xff, 0xff, 0xff, 0xff}, 0));
    VALUE(engine->alternator_voltage_v, 14.2, 1e-5);
    // 0xfb and above is not a value.
    bus.changes();
    REQUIRE(bus.raw(61444, {0xff, 0xff, 0xfb, 0, 0xfb, 0xff, 0xff, 0xff}, 0) && bus.raw(61444, std::vector<uint8_t>(8, 0xff), 0));
    REQUIRE(bus.changes().empty());
    VALUE(engine->speed_hz, 20, 1e-5);
}

std::vector<uint8_t> alert_message(uint8_t type_category, uint16_t id, uint8_t state, uint8_t flags = 0, uint8_t instance = 0) {
    std::vector<uint8_t> out(28, 0);
    out[0] = type_category;
    out[1] = 5;
    out[3] = static_cast<uint8_t>(id);
    out[4] = static_cast<uint8_t>(id >> 8);
    out[13] = instance;
    out[16] = flags;
    out[27] = state;
    return out;
}

std::vector<uint8_t> alert_texts(uint8_t type_category, uint16_t id, const std::string& text, const std::string& location) {
    auto out = alert_message(type_category, id, 0);
    out.resize(17);
    for (const auto& s : {text, location}) {
        out.push_back(static_cast<uint8_t>(s.size() + 2));
        out.push_back(1);
        out.insert(out.end(), s.begin(), s.end());
    }
    return out;
}

void alerts() {
    Bus bus;
    auto& table = bus.model.notifications.device_alerts;
    const DeviceAlertKey key{AlertSeverity::alarm, AlertCategory::technical, 5, 1001};
    REQUIRE(bus.raw(126983, alert_message(0x12, 1001, 2)));
    const auto* alert = table.find(0, key);
    REQUIRE(alert && alert->report.value.state == AlertState::active && !alert->report.value.silenced);
    REQUIRE(std::string(alert->report.value.text) == "NMEA 2000 alert 1001");
    REQUIRE((bus.changes() == std::vector<ModelField>{ModelField::DeviceAlerts}));
    REQUIRE(bus.raw(126985, alert_texts(0x12, 1001, "High temperature", "Engine room")));
    REQUIRE(std::string(alert->report.value.text) == "High temperature" && std::string(alert->report.value.location) == "Engine room");
    REQUIRE(alert->report.value.state == AlertState::active && bus.changes().size() == 1);
    REQUIRE(bus.raw(126985, alert_texts(0x12, 1001, "High temperature", "Engine room")));
    REQUIRE(bus.changes().empty());
    REQUIRE(bus.raw(126983, alert_message(0x12, 1001, 2, 1)));
    REQUIRE(alert->report.value.silenced && !alert->report.value.acknowledged && std::string(alert->report.value.text) == "High temperature");
    REQUIRE(bus.raw(126983, alert_message(0x12, 1001, 4)) && alert->report.value.acknowledged);
    // A message without a state changes nothing, and neither raises an alert.
    auto silent = alert_message(0x12, 1001, 0xff);
    REQUIRE(bus.raw(126983, silent) && alert->report.value.acknowledged);
    silent = alert_message(0x12, 1002, 2);
    silent.pop_back();
    REQUIRE(bus.raw(126983, silent) && !table.find(0, {AlertSeverity::alarm, AlertCategory::technical, 5, 1002}));
    // The same alert about something else is over.
    REQUIRE(bus.raw(126983, alert_message(0x12, 1001, 1, 0, 9)) && alert->report.value.state == AlertState::active);
    REQUIRE(bus.raw(126983, alert_message(0x12, 1001, 1)) && alert->report.value.state == AlertState::normal);

    // Texts of alerts that never were active make room for an active one.
    bus.changes();
    for (uint16_t id = 0; id < 2 * DeviceAlertCapacity; ++id) REQUIRE(bus.raw(126985, alert_texts(0x08, id, "Spare", "")));
    REQUIRE(table.count() == table.capacity());
    for (uint16_t id = 0; id < 2 * DeviceAlertCapacity; ++id) {
        REQUIRE(bus.raw(126983, alert_message(0x01, static_cast<uint16_t>(2000 + id), 2)));
        for (size_t i = 0; i < table.capacity(); ++i) table.records[i].report.pending = false; // published
    }
    for (uint16_t id = 0; id < DeviceAlertCapacity; ++id)
        REQUIRE(table.find(0, {AlertSeverity::emergency, AlertCategory::navigational, 5, static_cast<uint16_t>(2000 + id)}));
    // Nobody repeats these any more. One is ended, and once that is published
    // there is room.
    bus.now += 61000000;
    const DeviceAlertKey late{AlertSeverity::warning, AlertCategory::navigational, 5, 3000};
    auto ended = [&] { size_t n = 0; for (auto& r : table.records) n += r.report.value.state == AlertState::normal; return n; };
    bus.changes();
    for (int i = 0; i < 2; ++i) {
        REQUIRE(bus.raw(126983, alert_message(0x05, 3000, 2)) && !table.find(0, late) && ended() == 1);
    }
    REQUIRE((bus.changes() == std::vector<ModelField>{ModelField::DeviceAlerts}));
    for (auto& record : table.records) record.report.pending = false;
    REQUIRE(bus.raw(126983, alert_message(0x05, 3000, 2)) && table.find(0, late) && ended() == 0);
}

std::vector<uint8_t> dsc_message(uint8_t category, uint8_t nature, uint8_t end, double lat = 36.5) {
    tN2kMsg m;
    m.SetPGN(129808);
    m.AddByte(category == 112 ? 112 : 116);
    m.AddByte(category);
    for (uint8_t pair : {33, 80, 40, 7, 90}) m.AddByte(pair);
    m.AddByte(nature);
    m.AddByte(126);
    for (int i = 0; i < 12; ++i) m.AddByte(0xff);
    m.AddVarStr("");
    m.Add4ByteDouble(lat, 1e-7);
    m.Add4ByteDouble(-122.25, 1e-7);
    m.Add4ByteUInt(45240u * 10000u);
    for (uint8_t pair : {36, 60, 0, 0, 10}) m.AddByte(pair);
    m.AddByte(end);
    return {m.Data, m.Data + m.DataLen};
}

void dsc() {
    Bus bus;
    auto& comm = bus.model.comm.dsc;
    auto& distress = bus.model.notifications.dsc.distress;
    REQUIRE(bus.raw(129808, dsc_message(112, 105, 127)));
    REQUIRE((bus.changes() == std::vector<ModelField>{ModelField::DscStructuredNotification}));
    const auto& call = comm.latest_call;
    REQUIRE(call.source.value == SensorSource::nmea2000 && call.priority == DscPriority::distress);
    REQUIRE(std::string(call.sender_mmsi) == "338040079" && std::string(call.address_or_distress_mmsi) == "366000001");
    REQUIRE(call.nature_or_first_telecommand.value == 105 && call.communication_or_second_telecommand.value == 126);
    VALUE(call.latitude_deg, 36.5, 1e-7);
    VALUE(call.longitude_deg, -122.25, 1e-7);
    VALUE(call.utc_time_s, 45240, 1e-2);
    REQUIRE(distress.active && !distress.acknowledged && comm.distress_count.value == 1 && comm.call_count.value == 1);
    bus.now += 1000000;
    REQUIRE(bus.raw(129808, dsc_message(112, 105, 127)));
    REQUIRE(call.duplicate && distress.repeat_count.value == 2 && comm.distress_count.value == 1);
    REQUIRE(bus.raw(129808, dsc_message(112, 105, 122)));
    REQUIRE(distress.acknowledged && comm.acknowledged_count.value == 1);
    REQUIRE(bus.raw(129808, dsc_message(108, 118, 117, 200))); // no such latitude
    REQUIRE(bus.model.notifications.dsc.safety.active && !call.latitude_deg.valid && call.end_signal_type == DscEndSignalType::unknown);
    REQUIRE(bus.raw(129808, dsc_message(100, 100, 127)) && comm.call_count.value == 4);
    // A call from another position is another call.
    REQUIRE(bus.raw(129808, dsc_message(112, 105, 127, 36.75)) && !call.duplicate);
    REQUIRE(comm.call_count.value == 5 && comm.distress_count.value == 2);
    VALUE(distress.latitude_deg, 36.75, 1e-7);
    const auto whole = dsc_message(112, 105, 127);
    for (size_t size = 0; size < whole.size(); ++size) {
        REQUIRE(bus.raw(129808, {whole.begin(), whole.begin() + static_cast<long>(size)}));
        if (size < 21) REQUIRE(comm.call_count.value == 5 && std::string(distress.sender_mmsi) == "338040079");
    }
}

void engines() {
    Bus bus;
    SetN2kPGN127488(bus.msg, 1, 3000, 150000, -12);
    bus.send();
    const auto* engine = bus.model.propulsion.engines.find(1);
    REQUIRE(engine);
    VALUE(engine->speed_hz, 50, 1e-3);
    VALUE(engine->boost_pressure_pa, 150000, 1);
    VALUE(engine->trim_ratio, -0.12, 1e-5);
    tN2kEngineDiscreteStatus1 s1 = 0;
    s1.Bits.OverTemperature = 1;
    SetN2kPGN127489(bus.msg, 1, 400000, 360, 350, 14.2, 7.2, 3600, 110000, 320000, 55, -5, s1);
    bus.send();
    VALUE(engine->oil_pressure_pa, 400000, 1);
    VALUE(engine->oil_temperature_k, 360, 1e-3);
    VALUE(engine->temperature_k, 350, 1e-3);
    VALUE(engine->alternator_voltage_v, 14.2, 1e-5);
    VALUE(engine->fuel_rate_m3_s, 7.2 / 3.6e6, 1e-11);
    VALUE(engine->run_time_s, 3600, 1e-3);
    VALUE(engine->coolant_pressure_pa, 110000, 1);
    VALUE(engine->fuel_pressure_pa, 320000, 1);
    VALUE(engine->load_ratio, 0.55, 1e-5);
    VALUE(engine->torque_ratio, -0.05, 1e-5);
    REQUIRE(engine->status_1.valid && engine->status_1.value == 2 && engine->status_2.valid && engine->status_2.value == 0);
    VALUE(engine->speed_hz, 50, 1e-3);
    SetN2kPGN127493(bus.msg, 1, N2kTG_Reverse, 120000, 330, 3);
    bus.send(Other);
    REQUIRE(engine->transmission.gear.value == TransmissionGear::reverse && engine->transmission.status.value == 3);
    VALUE(engine->transmission.oil_pressure_pa, 120000, 1);
    VALUE(engine->transmission.oil_temperature_k, 330, 1e-3);
    REQUIRE(engine->speed_hz.origin != engine->transmission.gear.origin); // two devices
    SetN2kPGN127497(bus.msg, 1, 20, 3.6, 7.2, 10.8);
    bus.send();
    VALUE(engine->trip.fuel_used_m3, 0.02, 1e-7);
    VALUE(engine->trip.average_fuel_rate_m3_s, 1e-6, 1e-11);
    VALUE(engine->trip.economy_fuel_rate_m3_s, 2e-6, 1e-11);
    VALUE(engine->trip.instantaneous_economy_m3_s, 3e-6, 1e-11);
    REQUIRE(bus.model.propulsion.engines.count() == 1);
    // No instance, and an instance without values.
    SetN2kPGN127488(bus.msg, 0xff, 1000);
    bus.send();
    SetN2kPGN127488(bus.msg, 2, N2kDoubleNA);
    bus.send();
    REQUIRE(bus.model.propulsion.engines.count() == 1);
}

void electrical() {
    Bus bus;
    auto& e = bus.model.electrical;
    SetN2kPGN127508(bus.msg, 0, 12.75, -15.5, 298.15);
    bus.send();
    SetN2kPGN127506(bus.msg, 1, 0, N2kDCt_Battery, 84, 97, 7200, 0.05);
    bus.send();
    const auto* battery = bus.model.batteries.banks.find(0);
    REQUIRE(battery);
    VALUE(battery->voltage_v, 12.75, 1e-5);
    VALUE(battery->current_a, -15.5, 1e-5);
    VALUE(battery->temperature_k, 298.15, 1e-3);
    VALUE(battery->state_of_charge_ratio, 0.84, 1e-5);
    VALUE(battery->state_of_health_ratio, 0.97, 1e-5);
    VALUE(battery->time_remaining_s, 7200, 1e-3);
    VALUE(battery->ripple_voltage_v, 0.05, 1e-5);
    SetN2kPGN127506(bus.msg, 1, 3, N2kDCt_SolarCell, 84, 97, 7200);
    bus.send();
    REQUIRE(bus.model.batteries.banks.count() == 1);
    SetN2kPGN127513(bus.msg, 0, N2kDCbt_AGM, N2kDCES_Yes, N2kDCbnv_24v, N2kDCbc_LeadAcid, 100 * 3600.0, 53, 1.251, 75);
    bus.send();
    REQUIRE(battery->type.value == BatteryType::agm);
    VALUE(battery->nominal_voltage_v, 24, 0);
    VALUE(battery->nominal_capacity_c, 360000, 1);

    SetN2kPGN127507(bus.msg, 2, 0, N2kCS_Absorption, N2kCM_Secondary, N2kOnOff_On, N2kOnOff_Off, 600);
    bus.send();
    const auto* charger = e.chargers.find(2);
    REQUIRE(charger && charger->operating_state.value == ChargerState::absorption && charger->mode.value == ChargerMode::secondary);
    REQUIRE(charger->enabled.valid && charger->enabled.value && charger->equalization_pending.valid && !charger->equalization_pending.value);
    VALUE(charger->equalization_time_remaining_s, 600, 1e-3);
    REQUIRE(bus.raw(127509, {1, 0, 0, 0xd0 | 3}));
    const auto* inverter = e.inverters.find(1);
    REQUIRE(inverter && inverter->operating_state.value == InverterState::fault && inverter->enabled.value);
    REQUIRE(bus.raw(127750, {1, 3, 9, 0xe4, 0xff, 0xff, 0xff, 0xff}));
    const auto* converter = e.converters.find(3);
    REQUIRE(converter && converter->operating_state.value == ConverterState::inverting && converter->temperature.value == ConditionState::good);
    REQUIRE(converter->overload.value == ConditionState::warning && converter->low_dc_voltage.value == ConditionState::error && !converter->ripple.valid);

    tN2kBinaryStatus bank;
    N2kResetBinaryStatus(bank);
    N2kSetStatusBinaryOnStatus(bank, N2kOnOff_On, 1);
    N2kSetStatusBinaryOnStatus(bank, N2kOnOff_Off, 3);
    N2kSetStatusBinaryOnStatus(bank, N2kOnOff_Error, 4);
    N2kSetStatusBinaryOnStatus(bank, N2kOnOff_On, 28);
    SetN2kPGN127501(bus.msg, 5, bank);
    bus.send();
    const auto* switches = e.switch_banks.find(5);
    REQUIRE(switches && switches->states.value.known == (1u | 1u << 2 | 1u << 27) && switches->states.value.on == (1u | 1u << 27));

    // Two lines: 230 V 1.5 A 50 Hz, breaker 16 A, 300 W, 40 var, 0.95; then line 2 with a voltage only.
    std::vector<uint8_t> ac = {0, 2, 0xfc, 0xd8, 0x59, 15, 0, 0x88, 0x13, 160, 0, 0x2c, 1, 0, 0, 40, 0, 0, 0, 95, 0xfd, 0xa0, 0x5a};
    ac.resize(2 + 2 * 18, 0xff);
    REQUIRE(bus.raw(127503, ac));
    const auto* shore = e.ac_buses.find(0);
    REQUIRE(shore);
    VALUE(shore->phase[0].voltage_v, 230, 1e-3);
    VALUE(shore->phase[0].current_a, 1.5, 1e-5);
    VALUE(shore->phase[0].frequency_hz, 50, 1e-4);
    VALUE(shore->phase[0].breaker_current_a, 16, 1e-5);
    VALUE(shore->phase[0].real_power_w, 300, 1e-3);
    VALUE(shore->phase[0].reactive_power_var, 40, 1e-3);
    VALUE(shore->phase[0].power_factor, 0.95, 1e-5);
    VALUE(shore->phase[1].voltage_v, 232, 1e-3);
    REQUIRE(!shore->phase[1].current_a.valid && !shore->phase[2].voltage_v.valid);

    REQUIRE(bus.raw(127751, {1, 7, 0x80, 0, 0x18, 0xfc, 0xff, 0xff})); // 12.8 V, -10 A
    const auto* dc = e.dc_sources.find(7);
    REQUIRE(dc);
    VALUE(dc->voltage_v, 12.8, 1e-5);
    VALUE(dc->current_a, -10, 1e-5);
}

void tanks_and_environment() {
    Bus bus;
    auto& tanks = bus.model.fluids.tanks;
    SetN2kPGN127505(bus.msg, 1, N2kft_Water, 62.5, 200);
    bus.send();
    SetN2kPGN127505(bus.msg, 1, N2kft_FuelGasoline, 25, N2kDoubleNA);
    bus.send();
    const auto* water = tanks.find(1, TankType::fresh_water);
    REQUIRE(water && tanks.find(1, TankType::fuel) && tanks.count() == 2);
    VALUE(water->level_ratio, 0.625, 1e-4);
    VALUE(water->capacity_m3, 0.2, 1e-6);
    SetN2kPGN127505(bus.msg, 15, N2kft_Water, 50, 100);
    bus.send();
    REQUIRE(tanks.count() == 2);

    auto& env = bus.model.env;
    auto temperature = [&](tN2kTempSource source, double kelvin, double set_point = N2kDoubleNA, bool extended = false) {
        if (extended) SetN2kPGN130316(bus.msg, 1, 3, source, kelvin, set_point);
        else SetN2kPGN130312(bus.msg, 1, 3, source, kelvin, set_point);
        bus.send();
    };
    temperature(N2kts_SeaTemperature, 290.15);
    VALUE(bus.model.sea.temperature_c, 17, 1e-3);
    temperature(N2kts_OutsideTemperature, 273.15, N2kDoubleNA, true);
    VALUE(env.air_temperature_c, 0, 1e-3);
    temperature(N2kts_RefridgerationTemperature, 278, 277);
    const auto* fridge = env.zones.find(3, EnvironmentZone::refrigerator);
    REQUIRE(fridge);
    VALUE(fridge->temperature_k, 278, 1e-3);
    VALUE(fridge->set_temperature_k, 277, 1e-3);
    temperature(N2kts_FreezerTemperature, 255.5, 254.1, true);
    const auto* freezer = env.zones.find(3, EnvironmentZone::freezer);
    REQUIRE(freezer);
    VALUE(freezer->temperature_k, 255.5, 1e-3);
    VALUE(freezer->set_temperature_k, 254.1, 1e-3);
    temperature(N2kts_ExhaustGasTemperature, 700, N2kDoubleNA, true);
    REQUIRE(bus.model.propulsion.engines.find(3));
    VALUE(bus.model.propulsion.engines.find(3)->exhaust_temperature_k, 700, 1e-2);
    temperature(N2kts_LiveWellTemperature, 285);
    REQUIRE(tanks.find(3, TankType::live_well));
    temperature(N2kts_ShaftSealTemperature, 300); // Signal K has no path for it
    temperature(N2kts_DewPointTemperature, 283.15);
    VALUE(env.dew_point_c, 10, 1e-3);

    SetN2kPGN130311(bus.msg, 1, N2kts_InsideTemperature, 295, N2khs_InsideHumidity, 45, 101300);
    bus.send();
    const auto* cabin = env.zones.find(0, EnvironmentZone::inside);
    REQUIRE(cabin);
    VALUE(cabin->temperature_k, 295, 1e-3);
    VALUE(cabin->relative_humidity_ratio, 0.45, 1e-4);
    VALUE(env.barometric_pressure_bar, 1.013, 1e-5);
    SetN2kPGN130313(bus.msg, 1, 0, N2khs_OutsideHumidity, 80);
    bus.send();
    VALUE(env.relative_humidity_percent, 80, 1e-2);
    SetN2kPGN130314(bus.msg, 1, 0, N2kps_Atmospheric, 100512.5);
    bus.send();
    VALUE(env.barometric_pressure_bar, 1.005125, 1e-6);
    SetN2kPGN130314(bus.msg, 1, 2, N2kps_CompressedAir, 800000);
    bus.send();
    REQUIRE(env.zones.find(2, EnvironmentZone::compressed_air));
    VALUE(env.zones.find(2, EnvironmentZone::compressed_air)->pressure_pa, 800000, 1);
    SetN2kPGN130310(bus.msg, 1, 288.15, 293.15, 99900);
    bus.send();
    VALUE(bus.model.sea.temperature_c, 15, 1e-3);
    VALUE(env.air_temperature_c, 20, 1e-3);
    VALUE(env.barometric_pressure_bar, 0.999, 1e-6);
}

const AisTargetData<float>* target(Bus& bus, int32_t mmsi) {
    const auto& table = bus.model.ais.targets;
    for (size_t i = 0; i < table.slots(); ++i)
        if (table.targets[i].occupied && table.targets[i].mmsi.value == mmsi) return &table.targets[i];
    return nullptr;
}

void ais() {
    Bus bus;
    SetN2kPGN129038(bus.msg, 1, N2kaisr_Initial, 367000001, 42.5, -70.5, true, false, 30, 1.0, 5.0, N2kaischannel_A_VDL_reception, 1.1, 0.01, N2kaisns_At_Anchor);
    bus.send();
    const auto* ship = target(bus, 367000001);
    REQUIRE(ship);
    VALUE(ship->latitude_deg, 42.5, 1e-6);
    VALUE(ship->longitude_deg, -70.5, 1e-6);
    VALUE(ship->course_over_ground_deg, 180 / Pi, 1e-2);
    VALUE(ship->speed_over_ground_kn, 5 / Knot, 1e-3);
    VALUE(ship->true_heading_deg, 1.1 * 180 / Pi, 1e-2);
    VALUE(ship->rate_of_turn_deg_min, 0.01 * 180 / Pi * 60, 0.1);
    REQUIRE(ship->navigation_status.value == 1 && ship->timestamp_s.value == 30 && !ship->class_b && ship->position_accuracy);
    REQUIRE(ship->source.value == SensorSource::nmea2000 && ship->position_input_id == Can);
    REQUIRE(has(bus.changes(), ModelField::AisTargetsObject));

    SetN2kPGN129794(bus.msg, 5, N2kaisr_Initial, 367000001, 9074729, "WXYZ", "EVER READY", 70, 200, 32, 16, 50, Day, 3660, 11.5, "BOSTON",
                    N2kaisv_ITU_R_M_1371_1, N2kGNSSt_GPS, N2kaisdte_Ready);
    bus.send();
    REQUIRE(!strcmp(ship->vessel_name, "EVER READY") && !strcmp(ship->call_sign, "WXYZ") && !strcmp(ship->destination, "BOSTON"));
    REQUIRE(ship->imo_number.value == 9074729 && ship->ship_type.value == 70);
    VALUE(ship->length_m, 200, 1e-3);
    VALUE(ship->beam_m, 32, 1e-3);
    VALUE(ship->antenna_from_starboard_m, 16, 1e-3);
    VALUE(ship->antenna_from_bow_m, 50, 1e-3);
    VALUE(ship->draught_m, 11.5, 1e-3);
    REQUIRE(ship->eta_month.value == 1 && ship->eta_day.value == 1 && ship->eta_hour.value == 1 && ship->eta_minute.value == 1);

    SetN2kPGN129039(bus.msg, 18, N2kaisr_Initial, 338000002, 42.6, -70.6, false, false, 61, 2.0, 3.0, N2kaischannel_B_VDL_reception, N2kDoubleNA,
                    N2kaisunit_ClassB_CS, false, false, false, false, N2kaismode_Autonomous, false);
    bus.send();
    SetN2kPGN129809(bus.msg, 24, N2kaisr_Initial, 338000002, "PELICAN");
    bus.send();
    SetN2kPGN129810(bus.msg, 24, N2kaisr_Initial, 338000002, 36, "VENDOR", "AB1234", 12, 4, 2, 5, 0);
    bus.send();
    const auto* boat = target(bus, 338000002);
    REQUIRE(boat && boat->class_b && !boat->true_heading_deg.valid && !boat->timestamp_s.valid);
    REQUIRE(!strcmp(boat->vessel_name, "PELICAN") && !strcmp(boat->call_sign, "AB1234") && boat->ship_type.value == 36);
    VALUE(boat->length_m, 12, 1e-3);

    tN2kAISAtoNReportData buoy{};
    buoy.MessageID = 21;
    buoy.UserID = 993672001;
    buoy.Latitude = 42.7;
    buoy.Longitude = -70.7;
    buoy.AtoNType = N2kAISAtoN_beacon_port_hand;
    buoy.VirtualAtoNFlag = true;
    buoy.SetAtoNName("ENTRANCE");
    SetN2kPGN129041(bus.msg, buoy);
    bus.send();
    const auto* aid = target(bus, 993672001);
    REQUIRE(aid && aid->aid_to_navigation && aid->aid_type.value == 13 && aid->virtual_aid.value && !strcmp(aid->vessel_name, "ENTRANCE"));
    VALUE(aid->latitude_deg, 42.7, 1e-6);

    SetN2kPGN129802(bus.msg, 14, N2kaisr_Initial, 970123456, N2kaischannel_A_VDL_reception, "SART TEST");
    bus.changes();
    bus.send();
    REQUIRE(!strcmp(bus.model.ais.safety_text.text, "SART TEST") && bus.model.ais.safety_text.mmsi.value == 970123456);
    REQUIRE(has(bus.changes(), ModelField::AisSafetyObject));

    // What this vessel's own transponder sends is not a target.
    SetN2kPGN129039(bus.msg, 18, N2kaisr_Initial, 338000009, 42.1, -70.1, false, false, 1, 2.0, 3.0, N2kaischannel_A_VDL_transmission, 1.0,
                    N2kaisunit_ClassB_CS, false, false, false, false, N2kaismode_Autonomous, false);
    bus.changes();
    bus.send();
    REQUIRE(!target(bus, 338000009));
    const auto& own = bus.model.ais.own_vessel;
    REQUIRE(own.valid && own.mmsi.value == 338000009 && own.class_b && own.position_input_id == Can);
    VALUE(own.latitude_deg, 42.1, 1e-6);
    const auto changes = bus.changes();
    REQUIRE(changes.size() == 1 && changes[0] == ModelField::AisOwnVesselObject);
}

void malformed() {
    Bus bus;
    REQUIRE(!bus.raw(65280, {1, 2, 3}));
    const uint32_t pgns[] = {61443, 61444, 65253, 65262, 65263, 65266, 65270, 65271, 126983, 126985, 127237, 127750, 129285, 129808, 126992, 127245, 127250, 127251, 127252, 127257, 127258, 127488, 127489, 127493, 127497, 127501, 127503, 127504,
                             127505, 127506, 127507, 127508, 127509, 127510, 127511, 127513, 127751, 128259, 128267, 128275, 129025, 129026,
                             129029, 129038, 129039, 129040, 129041, 129283, 129284, 129291, 129539, 129540, 129793, 129794, 129798, 129801,
                             129802, 129809, 129810, 130306, 130310, 130311, 130312, 130313, 130314, 130316, 130576, 130577};
    // Too short for any value.
    for (uint32_t pgn : pgns)
        for (size_t size : {size_t{0}, size_t{1}}) {
            REQUIRE(bus.raw(pgn, std::vector<uint8_t>(size, 0xff), 0));
            REQUIRE(bus.changes().empty());
        }
    // "Not available" is all ones, except that signed numbers have a zero sign bit.
    for (uint32_t pgn : {61443, 61444, 65253, 65262, 65263, 65266, 65270, 65271, 126983, 126985, 127237, 127750, 129285, 129808, 126992, 127488, 127489, 127493, 127497, 127501, 127503, 127504, 127505, 127506, 127507, 127508, 127509, 127510, 127511,
                         127513, 127751, 128259, 128275, 129026, 129038, 129039, 129040, 129041, 129283, 129291, 129540, 129793, 129794,
                         129798, 129801, 129802, 129809, 129810, 130306, 130310, 130312, 130313, 130314, 130316, 130577}) {
        REQUIRE(bus.raw(pgn, std::vector<uint8_t>(223, 0xff), 0));
        REQUIRE(bus.changes().empty());
    }
    const double na = N2kDoubleNA;
    SetN2kPGN127245(bus.msg, na); bus.send();
    SetN2kPGN127250(bus.msg, 1, na, na, na, N2khr_true); bus.send();
    SetN2kPGN127251(bus.msg, 1, na); bus.send();
    SetN2kPGN127252(bus.msg, 1, na); bus.send();
    SetN2kPGN127257(bus.msg, 1, na, na, na); bus.send();
    SetN2kPGN127258(bus.msg, 1, N2kmagvar_Calc, 0xffff, na); bus.send();
    SetN2kPGN128267(bus.msg, 1, na, na); bus.send();
    SetN2kPGN129025(bus.msg, na, na); bus.send();
    SetN2kPGN129539(bus.msg, 1, N2kGNSSdm_Unavailable, N2kGNSSdm_Unavailable, na, na, na); bus.send();
    SetN2kPGN130311(bus.msg, 1, N2kts_SeaTemperature, na); bus.send();
    REQUIRE(bus.changes().empty());
    REQUIRE(bus.input.feed({129029, 1, nullptr, 43}, Can, bus.now));
    REQUIRE(bus.changes().empty());
    // Any content and any length is safe to read.
    uint32_t seed = 1;
    for (int i = 0; i < 40000; ++i) {
        std::vector<uint8_t> data;
        auto next = [&] { return static_cast<uint8_t>((seed = seed * 1103515245u + 12345u) >> 16); };
        data.resize(next() % 224);
        for (auto& b : data) b = next();
        data.shrink_to_fit();
        bus.now += 1000;
        bus.raw(pgns[static_cast<size_t>(i) % (sizeof(pgns) / sizeof(pgns[0]))], data, next() % (i % 3 ? 224 : 2));
    }
    // The makers' messages are told apart by their first bytes.
    for (int i = 0; i < 20000; ++i) {
        std::vector<uint8_t> data = {static_cast<uint8_t>(i % 2 ? 0x3b : 0x41), 0x9f};
        auto next = [&] { return static_cast<uint8_t>((seed = seed * 1103515245u + 12345u) >> 16); };
        data.resize(2 + next() % 20);
        for (size_t k = 2; k < data.size(); ++k) data[k] = next();
        if (i % 3 == 0 && data.size() > 4) { data[2] = 0xf0; data[3] = i % 2 ? 0x81 : 10; data[4] = 0x84; }
        data.shrink_to_fit();
        for (uint32_t pgn : {65305, 65341, 65345, 65359, 65360, 65379, 126720}) bus.raw(pgn, data);
    }
}
} // namespace

int main() {
    fields();
    navigation();
    depth();
    wind();
    position();
    system_time();
    satellites();
    route();
    autopilot();
    engines();
    truck_engines();
    alerts();
    dsc();
    electrical();
    tanks_and_environment();
    ais();
    malformed();
    puts("NMEA 2000 decoder tests passed");
    return 0;
}
