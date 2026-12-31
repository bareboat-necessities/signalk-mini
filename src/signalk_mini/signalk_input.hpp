// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <cmath>
#include <map>
#include <string>
#include <gpsd.hpp>
#include "model_store.hpp"
#include "source_value_recorder.hpp"
#include "signalk_paths.hpp"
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
        for (const auto& entry : sources_) if (entry.second == id) return entry.first;
        return none;
    }
    uint64_t rejected() const { return rejected_; }
    void disconnected(uint64_t now) {
        if (auto* nav = store_.navigation())
            for (const auto& entry : sources_) nav->connection(entry.second, LinkState::Disconnected, now);
    }

    bool initial(const std::string& json, uint64_t now, int64_t utc) {
        JsonDocument root;
        if (deserializeJson(root, json) || !root["vessels"].is<JsonObjectConst>()) return false;
        self_ = vessel(root["self"] | "");
        if (self_.empty()) return false;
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
            const char* source = update["$source"] | (update["source"]["label"] | "remote");
            const char* time = update["timestamp"].as<const char*>();
            for (JsonObjectConst item : update["values"].as<JsonArrayConst>()) {
                if (!item["value"].is<JsonVariantConst>() || !item["path"].is<const char*>()) continue;
                apply(context, item["path"].as<const char*>(), item["value"], source, time, now, utc);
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
    std::map<std::string, SourceId> sources_;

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
        const int64_t t = epoch(time);
        return t >= 0 && t >= utc - max_age_us && t <= utc + future_slack_us;
    }
    void walk(JsonVariantConst node, const std::string& context, const std::string& path,
              uint64_t now, int64_t utc, bool stale) {
        if (node["value"].is<JsonVariantConst>()) {
            const char* time = node["timestamp"].as<const char*>();
            if (path == signalk_path::NavigationPosition && (stale || !time)) { ++rejected_; return; }
            apply(context, path, node["value"], node["$source"] | "remote", time, now, utc);
            return;
        }
        for (JsonPairConst part : node.as<JsonObjectConst>()) {
            const std::string key = part.key().c_str();
            if (key == "name" && context != self_ && path.empty()) {
                apply(context, key, part.value(), "remote", nullptr, now, utc);
            } else if (part.value().is<JsonObjectConst>()) {
                walk(part.value(), context, path.empty() ? key : path + "." + key, now, utc, stale);
            }
        }
    }

    static bool coordinates(JsonVariantConst value) {
        if (!value["latitude"].is<double>() || !value["longitude"].is<double>()) return false;
        return std::abs(value["latitude"].as<double>()) <= 90 && std::abs(value["longitude"].as<double>()) <= 180;
    }

    void traffic(const std::string& context, const std::string& path, JsonVariantConst value, SourceId id, uint64_t now) {
        constexpr char prefix[] = "urn:mrn:imo:mmsi:";
        if (context.size() != sizeof(prefix)-1+9 || context.compare(0, sizeof(prefix)-1, prefix)) return;
        int32_t mmsi = 0;
        for (size_t i = sizeof(prefix)-1; i < context.size(); ++i) {
            if (context[i] < '0' || context[i] > '9') return;
            mmsi = mmsi*10 + context[i]-'0';
        }
        const bool position = path == signalk_path::NavigationPosition;
        const bool name = path == "name" || path.empty();
        if (!mmsi || (!name && !position)) return;
        if (path.empty()) value = value["name"];
        if (position && !value.isNull() && !coordinates(value)) return;
        auto& table = store_.model().ais.targets;
        auto& target = table.touch(mmsi, now);
        target.input_id = id;
        target.source.value = ship_data_model::SensorSource::signalk;
        if (position) {
            target.position_input_id = id;
            target.stale = value.isNull();
            if (target.stale) target.latitude_deg.valid = target.longitude_deg.valid = false;
            else {
                target.latitude_deg.set(value["latitude"].as<double>(), now);
                target.longitude_deg.set(value["longitude"].as<double>(), now);
                target.last_position_update_us = now;
            }
        } else {
            target.name_input_id = id;
            snprintf(target.vessel_name, sizeof(target.vessel_name), "%s", value | "");
            target.last_static_update_us = now;
        }
        table.notify(ship_data_model::AisEvent::Updated, mmsi, now);
        store_.mark_changed(ModelField::AisTargetsObject,id,now);
    }

    void preserve_local(ModelField field, uint64_t receipt) {
        const auto id = store_.source_id_for(field);
        if (store_.pending_change_count() && store_.has_value(field) && !store_.remote(id))
            SourceValueRecorder<Real>(store_).remember(field, id, receipt);
    }

    void apply(const std::string& context, const std::string& path, JsonVariantConst value,
               const char* source, const char* time, uint64_t now, int64_t utc) {
        using namespace signalk_path;
        if (time && !fresh(time,utc)) { ++rejected_; return; }
        auto it = sources_.find(source);
        if (it == sources_.end()) {
            if (sources_.size() >= limit_) { ++rejected_; return; }
            it = sources_.emplace(source, static_cast<SourceId>(first_ + sources_.size())).first;
            store_.receive_only(it->second);
        }
        const auto id = it->second;
        if (auto* nav = store_.navigation()) nav->connection(id, LinkState::Connected, now);
        if (context != self_) return traffic(context,path,value,id,now);
        auto& model = store_.model();
        auto& fix = model.gnss.fix;
        if (path == NavigationPosition || path == NavigationGnssFixValid) {
            if (path == NavigationGnssFixValid && !value.isNull() && (!value.is<bool>() || value.as<bool>())) return;
            if (path == NavigationPosition && !value.isNull() && !coordinates(value)) { ++rejected_; return; }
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
            preserve_local(field, stamp.last_update_us);
            if (value.isNull()) {
                if (auto* nav = store_.navigation()) nav->invalidate(id,q,now);
                if (store_.source_id_for(field) != id) return;
                stamp.valid = false;
            } else {
                if (!value.is<double>() || !std::isfinite(value.as<double>()*scale)) return;
                stamp.set(static_cast<Real>(value.as<double>()*scale),now);
            }
            store_.mark_changed(field,id,now);
        };
        constexpr double deg = 180 / pi_v<double>(), kn = 3600.0 / 1852;
        if (path == NavigationSpeedOverGround) scalar(fix.speed_kn, ModelField::GnssSpeedKn, Quantity::SpeedOverGroundKn, kn);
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
