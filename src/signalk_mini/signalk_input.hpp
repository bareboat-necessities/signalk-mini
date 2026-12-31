// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <array>
#include <cmath>
#include <map>
#include <string>
#include <type_traits>
#include <gpsd.hpp>
#include "model_store.hpp"
#include "source_value_recorder.hpp"
#include "signalk_paths.hpp"
#include "signalk_mapper.hpp"
#include "units.hpp"

namespace signalk_mini {

// A decoder is scoped to one remote server. IDs in the configured range
// belong exclusively to that endpoint for the lifetime of the store.
template<class Real>
class SignalKInput {
public:
    using Store = ModelStore<Real>;
    explicit SignalKInput(Store& store, SourceId first = 200, unsigned count = 24)
        : store_(store), first_(first), limit_(count > 256u - first ? 256u - first : count) {}

    int64_t max_age_us = 10000000;
    int64_t future_slack_us = 2000000;
    const std::string& self() const { return self_; }
    const std::string& label(SourceId id) const {
        static const std::string none;
        for (const auto& entry : sources_) if (entry.second.id == id) return entry.second.label;
        return none;
    }
    uint64_t rejected() const { return rejected_; }
    void disconnected(uint64_t now) {
        for (const auto& entry : sources_) store_.disconnect(entry.second.id, now);
    }

    bool initial(const std::string& json, uint64_t now, int64_t utc) {
        JsonDocument root;
        if (deserializeJson(root, json) || !root["vessels"].is<JsonObjectConst>()) return false;
        self_ = vessel(root["self"] | "");
        if (self_.empty()) return false;
        const JsonVariantConst mmsi = root["vessels"][self_]["mmsi"];
        own_mmsi_ = mmsi.is<JsonObjectConst>() ? mmsi["value"].as<int32_t>() : mmsi.as<int32_t>();
        for (JsonPairConst v : root["vessels"].as<JsonObjectConst>()) {
            const std::string context = vessel(v.key().c_str());
            const char* measured = v.value()["navigation"]["datetime"]["value"].as<const char*>();
            const bool stale = measured && !fresh(measured, utc);
            walk(v.value(), context, "", now, utc, stale);
        }
        return true;
    }

    bool delta(const std::string& json, uint64_t now, int64_t utc) {
        JsonDocument root;
        if (deserializeJson(root, json)) return false;
        if (root["self"].is<const char*>()) {
            const auto key = vessel(root["self"].as<const char*>());
            if (!key.empty() && key != "self") self_ = key;
        }
        if (!root["updates"].is<JsonArrayConst>()) return true; // hello or subscription response
        std::string context = vessel(root["context"] | "vessels.self");
        if (context == "self") context = self_;
        if (self_.empty() || context.empty()) return false;
        for (JsonObjectConst update : root["updates"].as<JsonArrayConst>()) {
            const auto suffix = device_suffix(update);
            const char* source = update["$source"] | (update["source"]["label"] | "remote");
            const char* time = update["timestamp"].as<const char*>();
            for (JsonObjectConst item : update["values"].as<JsonArrayConst>()) {
                if (!item["value"].is<JsonVariantConst>() || !item["path"].is<const char*>()) continue;
                apply(context, item["path"].as<const char*>(), item["value"], source, time, now, utc, suffix);
            }
        }
        return true;
    }

private:
    Store& store_;
    SourceId first_;
    unsigned limit_;
    uint64_t rejected_ = 0;
    std::string self_;
    int32_t own_mmsi_ = 0;
    struct RemoteSource {
        SourceId id;
        std::string label;
        // The last timestamp survives nulls, untimed samples and reconnects.
        std::array<int64_t, quantity_count> latest{};
    };
    // Keep the label and optional device separate even if either contains a colon.
    std::map<std::pair<std::string, std::string>, RemoteSource> sources_;

    static std::string device_suffix(JsonVariantConst node) {
        const auto device = node["source"]["src"];
        if (node["$source"].is<const char*>() || device.isNull()) return {};
        return ":" + device.as<std::string>();
    }
    static std::string vessel(std::string context) {
        return context.compare(0, 8, "vessels.") == 0 ? context.substr(8) : context;
    }
    static int64_t epoch(const char* text) {
        int32_t y, m, d;
        double seconds;
        if (!gpsd::parse_iso8601_utc(text, y, m, d, seconds)) return -1;
        return ship_data_model::midnight_us(y,m,d) + static_cast<int64_t>(seconds*1e6+0.5);
    }
    bool fresh(const char* time, int64_t utc) const {
        return fresh(epoch(time), utc);
    }
    bool fresh(int64_t t, int64_t utc) const {
        return t >= 0 && t >= utc - max_age_us && t <= utc + future_slack_us;
    }
    void walk(JsonVariantConst node, const std::string& context, const std::string& path,
              uint64_t now, int64_t utc, bool stale) {
        if (node["value"].is<JsonVariantConst>()) {
            const char* time = node["timestamp"].as<const char*>();
            if (path == signalk_path::NavigationPosition && (stale || !time)) { ++rejected_; return; }
            apply(context, path, node["value"], node["$source"] | (node["source"]["label"] | "remote"),
                  time, now, utc, device_suffix(node));
            return;
        }
        for (JsonPairConst part : node.as<JsonObjectConst>()) {
            const std::string key = part.key().c_str();
            const auto child = path.empty() ? key : path + "." + key;
            if (part.value().is<JsonObjectConst>()) {
                walk(part.value(), context, child, now, utc, stale);
            } else if (context != self_ && traffic_field(child) != Field::Count) {
                apply(context, child, part.value(), "remote", nullptr, now, utc);
            }
        }
    }

    static bool coordinates(JsonVariantConst value) {
        if (!value["latitude"].is<double>() || !value["longitude"].is<double>()) return false;
        return std::abs(value["latitude"].as<double>()) <= 90 && std::abs(value["longitude"].as<double>()) <= 180;
    }

    using Field = ship_data_model::AisField;
    static Field traffic_field(const std::string& path) {
        using namespace signalk_path;
        if (path == NavigationPosition) return Field::Position;
        if (path == NavigationSpeedOverGround) return Field::Speed;
        if (path == NavigationCourseOverGroundTrue) return Field::Course;
        if (path == NavigationHeadingTrue) return Field::Heading;
        if (path == NavigationRateOfTurn) return Field::Turn;
        if (path == "navigation.state" || path == "navigation.status") return Field::Status;
        if (path == "name") return Field::Name;
        if (path == "communication.callsignVhf" || path == "callsignVhf") return Field::CallSign;
        if (path == "navigation.destination.commonName" || path == "navigation.destination") return Field::Destination;
        if (path == "design.aisShipType" || path == "design.aisShipType.id") return Field::ShipType;
        if (path == "design.length" || path == "design.length.overall") return Field::Length;
        if (path == "design.beam") return Field::Beam;
        if (path == "sensors.ais.class" || path == "ais.class") return Field::Class;
        if (path == "sensors.ais.type" || path == "ais.type") return Field::Special;
        return Field::Count;
    }

    static int status_code(JsonVariantConst value) {
        if (value.is<int>()) return value.as<int>();
        constexpr const char* names[] = {
            "under way using engine", "at anchor", "not under command", "restricted manoeuverability",
            "constrained by her draught", "moored", "aground", "engaged in fishing", "under way sailing"
        };
        for (int i = 0; i < 9; ++i) if (value == names[i]) return i;
        if (value == "restricted manoeuvrability" || value == "restricted maneuverability") return 3;
        if (value == "under way" || value == "motoring") return 0;
        if (value == "sailing") return 8;
        return -1;
    }

    void traffic(const std::string& context, const std::string& path, JsonVariantConst value,
                 SourceId id, uint64_t now, int64_t measured) {
        constexpr char prefix[] = "urn:mrn:imo:mmsi:";
        if (context.size() != sizeof(prefix)-1+9 || context.compare(0, sizeof(prefix)-1, prefix)) return;
        int32_t mmsi = 0;
        for (size_t i = sizeof(prefix)-1; i < context.size(); ++i) {
            if (context[i] < '0' || context[i] > '9') return;
            mmsi = mmsi*10 + context[i]-'0';
        }
        auto& ais = store_.model().ais;
        if (!mmsi || mmsi == own_mmsi_ || (ais.own_vessel.mmsi.valid && ais.own_vessel.mmsi.value == mmsi)) return;
        if (path.empty()) {
            for (JsonPairConst part : value.as<JsonObjectConst>())
                traffic(context, part.key().c_str(), part.value(), id, now, measured);
            return;
        }
        const Field field = traffic_field(path);
        if (field == Field::Count) return;
        if (value.is<JsonObjectConst>()) {
            const char* key = field == Field::Length ? "overall" : field == Field::ShipType ? "id" :
                              field == Field::Destination ? "commonName" : nullptr;
            if (key) {
                if (!value[key].is<JsonVariantConst>()) return;
                value = value[key];
            }
        }
        const auto i = static_cast<size_t>(field);
        auto& table = ais.targets;
        const auto slot = table.find(mmsi);
        const bool clear = value.isNull();
        if (slot >= 0) {
            const auto& old = table.targets[slot];
            if (clear && (!old.remote(field) || old.remote_id[i] != id)) return;
            if (measured >= 0 && old.utc_us[i] > measured) { ++rejected_; return; }
        } else if (clear) return;

        const double number = value.as<double>();
        const char* text = value | "";
        const int status = field == Field::Status ? status_code(value) : -1;
        if (!clear) {
            switch (field) {
            case Field::Position: if (!coordinates(value)) return; break;
            case Field::Name: case Field::CallSign: case Field::Destination:
                if (!value.is<const char*>()) return;
                break;
            case Field::Class: if (value != "A" && value != "B") return; break;
            case Field::Special:
                if (value != "AtoN" && value != "baseStation" && value != "SAR" && value != "vessel") return;
                break;
            case Field::Status: if (status < 0 || status > 15) return; break;
            case Field::ShipType: if (!value.is<int>() || number <= 0 || number > 99) return; break;
            default:
                if (!value.is<double>() || !std::isfinite(number) ||
                    (field != Field::Turn && number < 0) ||
                    ((field == Field::Heading || field == Field::Course) && number >= 2*pi_v<double>())) return;
                break;
            }
        }

        auto& t = table.touch(mmsi, now);
        t.input_id = id;
        t.source.value = ship_data_model::SensorSource::signalk;
        t.remote_mask |= 1u << i;
        t.remote_id[i] = id;
        if (measured >= 0) t.utc_us[i] = measured;
        auto set = [&](auto& stamp, auto v) {
            if (clear) stamp.valid = false;
            else stamp.set(v, now);
        };
        constexpr double degrees = 180 / pi_v<double>();
        switch (field) {
        case Field::Position:
            t.position_input_id = id;
            t.stale = clear;
            set(t.latitude_deg, value["latitude"].as<double>());
            set(t.longitude_deg, value["longitude"].as<double>());
            if (!clear) t.last_position_update_us = now;
            break;
        case Field::Speed: set(t.speed_over_ground_kn, number * 3600 / 1852); break;
        case Field::Course: set(t.course_over_ground_deg, number * degrees); break;
        case Field::Heading: set(t.true_heading_deg, number * degrees); break;
        case Field::Turn: set(t.rate_of_turn_deg_min, number * degrees * 60); break;
        case Field::Status: set(t.navigation_status, status); break;
        case Field::Length: set(t.length_m, number); break;
        case Field::Beam: set(t.beam_m, number); break;
        case Field::ShipType: set(t.ship_type, value.as<int>()); break;
        case Field::Name:
            t.name_input_id = id;
            snprintf(t.vessel_name, sizeof(t.vessel_name), "%s", text);
            break;
        case Field::CallSign: snprintf(t.call_sign, sizeof(t.call_sign), "%s", text); break;
        case Field::Destination: snprintf(t.destination, sizeof(t.destination), "%s", text); break;
        case Field::Class: t.class_known = !clear; t.class_b = value == "B"; break;
        case Field::Special:
            t.special_known = !clear;
            t.base_station = value == "baseStation";
            t.aid_to_navigation = value == "AtoN";
            t.sar_aircraft = value == "SAR";
            break;
        case Field::Count: return;
        }
        if (!clear) {
            if (field <= Field::Status) t.last_dynamic_update_us = now;
            else t.last_static_update_us = now;
        }
        table.notify(ship_data_model::AisEvent::Updated, mmsi, now);
        store_.mark_changed(ModelField::AisTargetsObject, id, now);
    }

    void preserve_local(ModelField field, uint64_t receipt) {
        const auto id = store_.source_id_for(field);
        if (store_.pending_change_count() && store_.has_value(field) && !store_.remote(id))
            SourceValueRecorder<Real>(store_).remember(field, store_.receiver_for(field), receipt);
    }

    void apply(const std::string& context, const std::string& path, JsonVariantConst value,
               const char* source, const char* time, uint64_t now, int64_t utc,
               const std::string& suffix = {}) {
        using namespace signalk_path;
        const int64_t measured = time ? epoch(time) : -1;
        if (time && !fresh(measured, utc)) { ++rejected_; return; }
        if (strlen(source) + suffix.size() > 127) { ++rejected_; return; }
        const auto key = std::make_pair(std::string(source), suffix);
        auto it = sources_.find(key);
        if (it == sources_.end()) {
            if (sources_.size() >= limit_) { ++rejected_; return; }
            const auto next = static_cast<SourceId>(first_ + sources_.size());
            it = sources_.emplace(key, RemoteSource{next, source + suffix}).first;
            store_.receive_only(next);
        }
        const auto id = it->second.id;
        if (context != self_) return traffic(context,path,value,id,now,measured);
        auto accept = [&](Quantity q) {
            auto& latest = it->second.latest[index_of(q)];
            if (time && measured < latest) { ++rejected_; return false; }
            if (auto* nav = store_.navigation()) {
                if (!nav->admit(id)) { ++rejected_; return false; }
                nav->connection(id, LinkState::Connected, now);
            }
            if (time) latest = measured;
            return true;
        };
        auto& model = store_.model();
        auto& fix = model.gnss.fix;
        if (path == NavigationPosition || path == NavigationGnssFixValid) {
            if (path == NavigationGnssFixValid && !value.isNull() && (!value.is<bool>() || value.as<bool>())) return;
            if (path == NavigationPosition && !value.isNull() && !coordinates(value)) { ++rejected_; return; }
            if (!accept(Quantity::Position)) return;
            preserve_local(ModelField::GnssFixLatDeg, fix.fix_lat_deg.last_update_us);
            preserve_local(ModelField::GnssFixValid, fix.fix_valid.last_update_us);
            const auto before = fix;
            fix.source.value = ship_data_model::SensorSource::signalk;
            if (time) {
                int32_t y,m,d;
                double seconds;
                if (gpsd::parse_iso8601_utc(time,y,m,d,seconds)) fix.set_time(seconds,now,y,m,d);
            }
            if (value.isNull() || path == NavigationGnssFixValid) fix.lose_fix(now);
            else {
                fix.fix_lat_deg.set(value["latitude"].as<double>(),now);
                fix.fix_lon_deg.set(value["longitude"].as<double>(),now);
                fix.fix_valid.set(true,now);
                if (value["altitude"].is<double>()) fix.fix_alt_hae_m.set(value["altitude"].as<double>(),now);
            }
            fix.last_update_us = now;
            store_.commit_fix(before,id,now);
            return;
        }
        auto scalar = [&](auto& stamp, ModelField field, Quantity q, double scale) {
            using T = decltype(stamp.value);
            if (!value.isNull()) {
                if (!value.is<double>() || !std::isfinite(value.as<double>()*scale)) return;
                if constexpr (std::is_integral<T>::value) {
                    if (!value.is<T>() || value.as<T>() < 0) return;
                }
            }
            if (!accept(q)) return;
            preserve_local(field, stamp.last_update_us);
            if (value.isNull()) {
                if (auto* nav = store_.navigation()) nav->invalidate(id,q,now);
                if (store_.source_id_for(field) != id) return;
                stamp.valid = false;
            } else {
                double sample = value.as<double>() * scale;
                if (q == Quantity::ApparentWindDeg || q == Quantity::TrueWindAngleDeg)
                    sample = std::remainder(sample, 360.0);
                if (q == Quantity::TrueWindDirectionDeg || q == Quantity::TrueWindDirectionMagneticDeg)
                    sample = std::fmod(std::fmod(sample, 360.0) + 360.0, 360.0);
                stamp.set(static_cast<T>(sample), now);
            }
            store_.mark_changed(field,id,now);
        };
        constexpr double deg = 180 / pi_v<double>(), kn = 3600.0 / 1852;
        if (path == NavigationAttitude) {
            const auto attitude = value;
            if (attitude.isNull() || attitude["roll"].is<JsonVariantConst>()) {
                value = attitude["roll"];
                scalar(model.ins.imu.roll_deg, ModelField::ImuRollDeg, Quantity::RollDeg, deg);
            }
            if (attitude.isNull() || attitude["pitch"].is<JsonVariantConst>()) {
                value = attitude["pitch"];
                scalar(model.ins.imu.pitch_deg, ModelField::ImuPitchDeg, Quantity::PitchDeg, deg);
            }
        }
        else if (path == NavigationMagneticVariation) scalar(model.ins.imu.magnetic_variation_deg, ModelField::ImuMagneticVariationDeg, Quantity::MagneticVariationDeg, deg);
        else if (path == NavigationMagneticDeviation) scalar(model.ins.imu.magnetic_deviation_deg, ModelField::ImuMagneticDeviationDeg, Quantity::MagneticDeviationDeg, deg);
        else if (path == NavigationRateOfTurn) scalar(model.ins.imu.heading_rate_lowpass_deg_s, ModelField::ImuRateOfTurnDegS, Quantity::RateOfTurnDegS, deg);
        else if (path == NavigationVerticalSpeed) scalar(fix.vertical_speed_m_s, ModelField::GnssVerticalSpeedMs, Quantity::VerticalSpeedMs, 1);
        else if (path == NavigationGnssHorizontalDilution) scalar(fix.hdop, ModelField::GnssHdop, Quantity::Hdop, 1);
        else if (path == NavigationGnssSatellites) scalar(fix.satellites_used, ModelField::GnssSatellitesUsed, Quantity::SatellitesUsed, 1);
        else if (path == NavigationGnssMethodQuality) {
            if (!value.is<const char*>()) {
                scalar(fix.fix_quality, ModelField::GnssFixQuality, Quantity::FixQuality, 1);
                return;
            }
            for (int code = 0; code <= 8; ++code) {
                if (value != signalk_gnss_method_quality(code)) continue;
                if (!accept(Quantity::FixQuality)) return;
                preserve_local(ModelField::GnssFixQuality, fix.fix_quality.last_update_us);
                fix.fix_quality.set(code, now);
                store_.mark_changed(ModelField::GnssFixQuality, id, now);
                break;
            }
        }
        else if (path == NavigationGnssFixType) scalar(fix.fix_type, ModelField::GnssFixType, Quantity::FixType, 1);
        else if (path == EnvironmentWindAngleTrueWater) scalar(model.wind.true_angle_deg, ModelField::WindTrueAngleDeg, Quantity::TrueWindAngleDeg, deg);
        else if (path == EnvironmentWindDirectionMagnetic) scalar(model.wind.truewind.direction_magnetic_deg, ModelField::WindTrueDirectionMagneticDeg, Quantity::TrueWindDirectionMagneticDeg, deg);
        else if (path == NavigationSpeedOverGround) scalar(fix.speed_kn, ModelField::GnssSpeedKn, Quantity::SpeedOverGroundKn, kn);
        else if (path == NavigationCourseOverGroundTrue) scalar(fix.track_deg, ModelField::GnssTrackDeg, Quantity::CourseTrueDeg, deg);
        else if (path == NavigationSpeedThroughWater) scalar(model.sea.speed_kn, ModelField::SeaSpeedKn, Quantity::SpeedThroughWaterKn, kn);
        else if (path == NavigationHeadingTrue) scalar(model.ins.imu.heading_true_deg, ModelField::ImuHeadingTrueDeg, Quantity::HeadingTrueDeg, deg);
        else if (path == NavigationHeadingMagnetic) scalar(model.ins.imu.heading_magnetic_deg, ModelField::ImuHeadingMagneticDeg, Quantity::HeadingMagneticDeg, deg);
        else if (path == NavigationGnssHorizontalAccuracy) scalar(model.gnss.fix_accuracy.horizontal_accuracy_m, ModelField::GnssFixAccuracyHorizontalM, Quantity::HorizontalAccuracyM, 1);
        else if (path == EnvironmentWindAngleApparent) scalar(model.wind.apparent.direction_deg, ModelField::WindApparentDirectionDeg, Quantity::ApparentWindDeg, deg);
        else if (path == EnvironmentWindSpeedApparent) scalar(model.wind.apparent.speed_kn, ModelField::WindApparentSpeedKn, Quantity::ApparentWindKn, kn);
        else if (path == EnvironmentWindDirectionTrue) scalar(model.wind.truewind.direction_deg, ModelField::WindTrueDirectionDeg, Quantity::TrueWindDeg, deg);
        else if (path == EnvironmentWindSpeedTrue) scalar(model.wind.truewind.speed_kn, ModelField::WindTrueSpeedKn, Quantity::TrueWindKn, kn);
        else if (path == EnvironmentDepthBelowTransducer) scalar(model.sea.depth_m, ModelField::SeaDepthM, Quantity::DepthTransducerM, 1);
        else if (path == EnvironmentDepthBelowKeel) scalar(model.sea.depth_below_keel_m, ModelField::SeaDepthBelowKeelM, Quantity::DepthKeelM, 1);
        else if (path == EnvironmentDepthBelowSurface) scalar(model.sea.depth_below_surface_m, ModelField::SeaDepthBelowSurfaceM, Quantity::DepthSurfaceM, 1);
        else if (path == EnvironmentDepthSurfaceToTransducer) scalar(model.sea.depth_offset_m, ModelField::SeaDepthOffsetM, Quantity::DepthOffsetM, 1);
    }
};
} // namespace signalk_mini
