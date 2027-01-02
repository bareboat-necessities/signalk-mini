// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <vector>

#include <n2k.hpp>

#include "memory_profile.hpp"
#include "model_store.hpp"
#include "types.hpp"

namespace signalk_mini {

// Feeds the complete NMEA 2000 messages of one connector to the model. Every
// device on the bus is a receiver of its own: the peer is its bus address plus
// one, because peer 0 stands for the connector itself.
template<typename Real, size_t QueueCapacity = DefaultModelChangeQueueCapacity>
class Nmea2000Input {
public:
    // `first_peer` is the peer of the device at address 0.
    explicit Nmea2000Input(ModelStore<Real, QueueCapacity>& store, uint64_t first_peer = 1)
        : store_(store), first_peer_(first_peer) {}

    // Of a connector of its own, without another `first_peer`.
    static ReceiverId receiver(SourceId connector, uint8_t address) {
        return {connector, static_cast<uint64_t>(address) + 1};
    }

    // Returns whether the message is one that the decoder knows.
    bool feed(const n2k::Message& message, SourceId connector, uint64_t now,
              ship_data_model::SensorSource source = ship_data_model::SensorSource::nmea2000) {
        const ReceiverId id = device_receiver(connector, message.source);
        if (message.pgn == 60928) {
            address_claimed(message, connector, now);
            return true;
        }
        const ship_data_model::AisReporter by{source, connector, now};
        auto& model = store_.model();
        // These carry no fix status. A device that has just reported the loss
        // of its fix may keep sending the last position in them, and the time
        // in a system time message need not match the one of its fixes.
        const auto& history = store_.fix_history();
        if ((message.pgn == 129025 || message.pgn == 129026 || message.pgn == 130577) && history.lost(id, now, LossPeriodUs)) return true;
        if (message.pgn == 126992 && history.timed(id, now, LossPeriodUs)) return true;

        const Revisions before(model);
        const auto fix_before = model.gnss.fix;
        const typename ModelStore<Real, QueueCapacity>::GnssReport gnss_before(model);
        const auto decoded = decoder_.decode(message, model, by);
        if (!decoded.known) return false;
        device(message.source);

        if (message.pgn == 126992) {
            if (model.gnss.fix.timestamp_s.revision != fix_before.timestamp_s.revision)
                store_.mark_changed(ModelField::GnssTimestampS, id, now);
        } else if (n2k::Decoder<Real>::is_fix(message.pgn)) {
            if (fix_changed(fix_before, model.gnss.fix) && !store_.commit_fix(fix_before, id, now, message.pgn != 129029))
                return true;
            store_.mark_gnss_details(gnss_before, id, now);
        }
        before.for_each_changed(Revisions(model), [&](ModelField field) { mark(field, id, now); });
        for (uint8_t i = 0; i < decoded.record_count; ++i) {
            const size_t slot = decoded.records[i].slot;
            const ReceiverId owner = decoded.alert_ended ? store_.instance_receiver(model.notifications.device_alerts.records[slot].report.origin) : id;
            store_.mark_instance(instance_field(decoded.records[i].table), slot, owner, now);
        }
        if (decoded.sky) store_.mark_sky(id, now);
        if (decoded.arrival) {
            store_.mark_changed(ModelField::RouteWaypointArrivalCircleEntered, id, now);
            store_.mark_changed(ModelField::RouteWaypointPerpendicularPassed, id, now);
        }
        auto name = [&](bool changed, ModelField field, const char* text) {
            if (!changed) return;
            if (text[0]) store_.mark_changed(field, id, now);
            else store_.mark_withdrawn(field, id, now);
        };
        name(decoded.route_name, ModelField::RouteActiveName, model.route.active.name);
        name(decoded.from_waypoint, ModelField::RouteWaypointFromId, model.route.waypoint.from_waypoint_id);
        name(decoded.to_waypoint, ModelField::RouteWaypointToId, model.route.waypoint.to_waypoint_id);
        if (decoded.pilot_state) {
            store_.mark_changed(ModelField::AutopilotMode, id, now);
            store_.mark_changed(ModelField::AutopilotEnabled, id, now);
        }
        if (decoded.dsc) store_.mark_changed(ModelField::DscStructuredNotification, id, now);
        if (decoded.ais_target) store_.mark_changed(ModelField::AisTargetsObject, id, now);
        if (decoded.ais_own_vessel) store_.mark_changed(ModelField::AisOwnVesselObject, id, now);
        if (decoded.ais_safety) store_.mark_changed(ModelField::AisSafetyObject, id, now);
        return true;
    }

    // The connection to the bus is gone, and with it every device on it.
    void disconnect(SourceId connector, uint64_t now) {
        for (const Device& known : devices_) store_.disconnect(device_receiver(connector, known.address), now);
        devices_.clear();
    }

private:
    struct Device {
        uint8_t address;
        uint64_t name; // 0 until it claims its address
    };

    ReceiverId device_receiver(SourceId connector, uint8_t address) const { return {connector, first_peer_ + address}; }

    Device& device(uint8_t address) {
        for (Device& known : devices_) if (known.address == address) return known;
        devices_.push_back({address, 0});
        return devices_.back();
    }

    // Devices may swap addresses, so that an address no longer stands for the
    // device that the model has values of.
    void address_claimed(const n2k::Message& message, SourceId connector, uint64_t now) {
        uint64_t name = 0;
        if (!n2k::Fields(message).raw(0, 64, name) || !name) return;
        for (Device& known : devices_) {
            const bool here = known.address == message.source;
            if (here ? known.name && known.name != name : known.name == name) {
                store_.disconnect(device_receiver(connector, known.address), now);
                known.name = 0;
            }
        }
        device(message.source).name = name;
    }

    using Model = ship_data_model::DataModel<Real>;
    using Fix = ship_data_model::GnssData<Real>;
    static constexpr uint64_t LossPeriodUs = 10000000;

    // The plain values that NMEA 2000 messages set. Two messages can arrive in
    // the same clock tick, so the revision tells which values one changed.
    class Revisions {
    public:
        explicit Revisions(const Model& m) {
            auto add = [this](ModelField field, uint8_t revision) {
                if (count_ < Capacity) values_[count_++] = {field, revision};
            };
            add(ModelField::ImuHeadingTrueDeg, m.ins.imu.heading_true_deg.revision);
            add(ModelField::ImuHeadingMagneticDeg, m.ins.imu.heading_magnetic_deg.revision);
            add(ModelField::ImuMagneticVariationDeg, m.ins.imu.magnetic_variation_deg.revision);
            add(ModelField::ImuMagneticDeviationDeg, m.ins.imu.magnetic_deviation_deg.revision);
            add(ModelField::ImuYawDeg, m.ins.imu.yaw_deg.revision);
            add(ModelField::ImuPitchDeg, m.ins.imu.pitch_deg.revision);
            add(ModelField::ImuRollDeg, m.ins.imu.roll_deg.revision);
            add(ModelField::ImuRateOfTurnDegS, m.ins.imu.heading_rate_lowpass_deg_s.revision);
            add(ModelField::WindApparentDirectionDeg, m.wind.apparent.direction_deg.revision);
            add(ModelField::WindApparentSpeedKn, m.wind.apparent.speed_kn.revision);
            add(ModelField::WindTrueAngleDeg, m.wind.true_angle_deg.revision);
            add(ModelField::WindTrueSpeedKn, m.wind.truewind.speed_kn.revision);
            add(ModelField::WindSpeedOverGroundKn, m.wind.speed_over_ground_kn.revision);
            add(ModelField::WindTrueDirectionDeg, m.wind.truewind.direction_deg.revision);
            add(ModelField::WindTrueDirectionMagneticDeg, m.wind.truewind.direction_magnetic_deg.revision);
            add(ModelField::EnvBarometricPressureBar, m.env.barometric_pressure_bar.revision);
            add(ModelField::EnvAirTemperatureC, m.env.air_temperature_c.revision);
            add(ModelField::EnvRelativeHumidityPercent, m.env.relative_humidity_percent.revision);
            add(ModelField::EnvDewPointC, m.env.dew_point_c.revision);
            add(ModelField::EnvApparentWindChillC, m.env.apparent_wind_chill_c.revision);
            add(ModelField::EnvTheoreticalWindChillC, m.env.theoretical_wind_chill_c.revision);
            add(ModelField::EnvHeatIndexC, m.env.heat_index_c.revision);
            add(ModelField::SeaSpeedKn, m.sea.speed_kn.revision);
            add(ModelField::SeaWaterSpeedReference, m.sea.water_speed_reference.revision);
            add(ModelField::SeaTemperatureC, m.sea.temperature_c.revision);
            add(ModelField::SeaCurrentSpeedKn, m.sea.current_speed_kn.revision);
            add(ModelField::SeaCurrentDirectionDeg, m.sea.current_direction_deg.revision);
            add(ModelField::SeaCurrentDirectionMagneticDeg, m.sea.current_direction_magnetic_deg.revision);
            add(ModelField::SeaDepthM, m.sea.depth_m.revision);
            add(ModelField::SeaDepthOffsetM, m.sea.depth_offset_m.revision);
            add(ModelField::SeaDepthBelowSurfaceM, m.sea.depth_below_surface_m.revision);
            add(ModelField::SeaDepthBelowKeelM, m.sea.depth_below_keel_m.revision);
            add(ModelField::SeaTransducerToKeelM, m.sea.transducer_to_keel_m.revision);
            add(ModelField::SteeringRudderAngleDeg, m.steering.rudder.angle_deg.revision);
            add(ModelField::AutopilotWindAngleCommandDeg, m.autopilot.controller.wind_angle_command_deg.revision);
            add(ModelField::RouteHeadingSteeringCommandTrueDeg, m.route.heading_steering_command.heading_true_deg.revision);
            add(ModelField::RouteHeadingSteeringCommandMagneticDeg, m.route.heading_steering_command.heading_magnetic_deg.revision);
            add(ModelField::RouteLogTotalDistanceNmi, m.route.log.total_distance_nmi.revision);
            add(ModelField::RouteLogTripDistanceNmi, m.route.log.trip_distance_nmi.revision);
            add(ModelField::RouteApbXteNmi, m.route.apb.xte_nmi.revision);
            add(ModelField::RouteApbOriginToDestinationBearingDeg, m.route.apb.origin_to_destination_bearing_deg.revision);
            add(ModelField::RouteRmbClosingVelocityKn, m.route.rmb.closing_velocity_kn.revision);
            add(ModelField::RouteWaypointDistanceNmi, m.route.waypoint.distance_nmi.revision);
            add(ModelField::RouteWaypointBearingTrueDeg, m.route.waypoint.bearing_true_deg.revision);
            add(ModelField::RouteWaypointBearingMagneticDeg, m.route.waypoint.bearing_magnetic_deg.revision);
            add(ModelField::RouteWaypointLatDeg, m.route.waypoint.latitude_deg.revision);
            add(ModelField::RouteWaypointLonDeg, m.route.waypoint.longitude_deg.revision);
            add(ModelField::RouteWaypointDestinationUtcTimeS, m.route.waypoint.destination_utc_time_s.revision);
            add(ModelField::RouteWaypointDestinationTimeRemainingS, m.route.waypoint.destination_time_remaining_s.revision);
        }
        template<typename F>
        void for_each_changed(const Revisions& after, F&& f) const {
            for (size_t i = 0; i < count_; ++i)
                if (values_[i].revision != after.values_[i].revision) f(values_[i].field);
        }

    private:
        static constexpr size_t Capacity = 49;
        struct Value {
            ModelField field;
            uint8_t revision;
        };
        Value values_[Capacity]{};
        size_t count_ = 0;
    };

    static bool fix_changed(const Fix& a, const Fix& b) {
        auto differs = [](const auto& x, const auto& y) { return x.revision != y.revision; };
        return differs(a.fix_valid, b.fix_valid) || differs(a.fix_lat_deg, b.fix_lat_deg) ||
               differs(a.timestamp_s, b.timestamp_s) || differs(a.speed_kn, b.speed_kn) ||
               differs(a.track_deg, b.track_deg) || differs(a.track_magnetic_deg, b.track_magnetic_deg) ||
               differs(a.fix_quality, b.fix_quality) || differs(a.fix_type, b.fix_type) ||
               differs(a.hdop, b.hdop) || differs(a.satellites_used, b.satellites_used) ||
               differs(a.fix_alt_msl_m, b.fix_alt_msl_m) || differs(a.geoidal_separation_m, b.geoidal_separation_m) ||
               differs(a.gnss_system, b.gnss_system) || differs(a.integrity, b.integrity) ||
               differs(a.dgps_station_id, b.dgps_station_id) || differs(a.dgps_age_s, b.dgps_age_s);
    }

    void mark(ModelField field, ReceiverId id, uint64_t now) {
        auto& m = store_.model();
        auto instrument = [&](Quantity quantity, ship_data_model::Stamped<Real>& stamp) {
            store_.instrument(field, quantity, stamp, id, now, false);
        };
        switch (field) {
        case ModelField::WindApparentDirectionDeg: instrument(Quantity::ApparentWindDeg, m.wind.apparent.direction_deg); break;
        case ModelField::WindApparentSpeedKn: instrument(Quantity::ApparentWindKn, m.wind.apparent.speed_kn); break;
        case ModelField::WindTrueAngleDeg: instrument(Quantity::TrueWindAngleDeg, m.wind.true_angle_deg); break;
        case ModelField::WindTrueSpeedKn: instrument(Quantity::TrueWindKn, m.wind.truewind.speed_kn); break;
        case ModelField::ImuRateOfTurnDegS: instrument(Quantity::RateOfTurnDegS, m.ins.imu.heading_rate_lowpass_deg_s); break;
        default: store_.mark_changed(field, id, now);
        }
    }

    static ModelField instance_field(n2k::Table table) {
        switch (table) {
        case n2k::Table::Engines: return ModelField::PropulsionEngines;
        case n2k::Table::Batteries: return ModelField::ElectricalBatteries;
        case n2k::Table::Chargers: return ModelField::ElectricalChargers;
        case n2k::Table::Inverters: return ModelField::ElectricalInverters;
        case n2k::Table::Converters: return ModelField::ElectricalConverters;
        case n2k::Table::AcBuses: return ModelField::ElectricalAcBuses;
        case n2k::Table::DcSources: return ModelField::ElectricalDcSources;
        case n2k::Table::SwitchBanks: return ModelField::ElectricalSwitchBanks;
        case n2k::Table::Tanks: return ModelField::Tanks;
        case n2k::Table::Zones: return ModelField::EnvironmentZones;
        case n2k::Table::Alerts: return ModelField::DeviceAlerts;
        }
        return ModelField::None;
    }

    ModelStore<Real, QueueCapacity>& store_;
    const uint64_t first_peer_;
    n2k::Decoder<Real> decoder_;
    std::vector<Device> devices_;
};

} // namespace signalk_mini
