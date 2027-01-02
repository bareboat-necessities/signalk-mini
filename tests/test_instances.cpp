// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// Numbered devices (engines, batteries, tanks...) from the model to Signal K.

#include <ArduinoJson.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include <signalk_mini/publisher.hpp>
#include <signalk_mini/signalk_full_model_writer.hpp>

#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1); } } while (0)
#define NEAR(a,b,e) do { const double a_ = (a), b_ = (b); if (!(std::fabs(a_ - b_) <= (e))) { std::fprintf(stderr, "NEAR FAILED %s:%d got=%g expected=%g\n", __FILE__, __LINE__, a_, b_); std::exit(2); } } while (0)

using namespace signalk_mini;
using namespace ship_data_model;

namespace {
constexpr uint64_t T0 = 1000000;
constexpr SourceId Can = FirstConnectorSourceId;
constexpr ReceiverId Shunt{Can, 501};
constexpr ReceiverId Monitor{Can, 502};

// Every delta value as path -> (source label, JSON text).
struct Sink {
    std::map<std::string, std::pair<std::string, std::string>> values;
    std::vector<std::string> order;
    size_t deltas = 0;
    void write_signal_k_delta(const char* json, size_t len) {
        ++deltas;
        JsonDocument doc;
        REQUIRE(!deserializeJson(doc, std::string(json, len)));
        JsonArray updates = doc["updates"];
        for (JsonObject update : updates) {
            JsonArray items = update["values"];
            for (JsonObject value : items) {
                std::string text;
                serializeJson(value["value"], text);
                const std::string path = value["path"].as<std::string>();
                values[path] = {update["source"]["label"].as<std::string>(), text};
                order.push_back(path);
            }
        }
    }
    bool has(const char* path) const { return values.count(path) != 0; }
    double number(const char* path) const {
        REQUIRE(has(path));
        return std::atof(values.at(path).second.c_str());
    }
    const std::string& text(const char* path) const { REQUIRE(has(path)); return values.at(path).second; }
    const std::string& label(const char* path) const { REQUIRE(has(path)); return values.at(path).first; }
};

// Refuses every second delta, as a slow client does.
struct RefusingSink {
    Sink inner;
    bool refuse = true;
    bool write_signal_k_delta(const char* json, size_t len) {
        refuse = !refuse;
        if (refuse) return false;
        inner.write_signal_k_delta(json, len);
        return true;
    }
};

struct Fixture {
    ConnectorConfig connectors[2];
    SignalKMiniConfig config;
    std::unique_ptr<ModelStore<float>> owned = std::make_unique<ModelStore<float>>();
    ModelStore<float>& store = *owned;
    std::unique_ptr<SignalKPublisher<float>> publisher;

    Fixture() {
        connectors[0].label = "n2k";
        connectors[0].enabled = true;
        connectors[1].label = "other";
        connectors[1].enabled = true;
        config.connectors = connectors;
        config.connector_count = 2;
        publisher = std::make_unique<SignalKPublisher<float>>(store, config);
    }

    BatteryData<float>& battery(uint8_t instance) {
        auto* record = store.model().batteries.banks.touch(instance);
        REQUIRE(record);
        return *record;
    }
    void mark(const BatteryData<float>& record, ReceiverId id, uint64_t now) {
        store.mark_instance(ModelField::ElectricalBatteries, store.model().batteries.banks.slot(record), id, now);
    }
    Sink publish() {
        Sink sink;
        while (store.pending_change_count()) publisher->publish_pending(sink);
        return sink;
    }
    // Fails on duplicate object keys, which a JSON parser would hide.
    std::string rest(const char* path, uint64_t now = 0,
                     SignalKModelWriteResult expected = SignalKModelWriteResult::Written) {
        std::vector<char> buffer(200000);
        SignalKJsonStreamWriter out(buffer.data(), buffer.size());
        const auto result = SignalKFullModelWriter<float>().write_api_path(out, path, store, config, now);
        REQUIRE(result == expected);
        if (result != SignalKModelWriteResult::Written) return {};
        const std::string text(buffer.data(), out.size());
        JsonDocument doc;
        REQUIRE(!deserializeJson(doc, text, DeserializationOption::NestingLimit(20)));
        std::string again;
        serializeJson(doc, again);
        REQUIRE(keys(text) == keys(again));
        return text;
    }
    static size_t keys(const std::string& json) {
        size_t n = 0;
        for (size_t at = json.find("\":"); at != std::string::npos; at = json.find("\":", at + 1)) ++n;
        return n;
    }
};

void paths_and_units() {
    Fixture f;
    auto& model = f.store.model();
    auto& engines = model.propulsion.engines;
    for (uint8_t instance : {0, 1, 2}) {
        auto* engine = engines.touch(instance);
        REQUIRE(engine);
        engine->speed_hz.set(20.0f + instance, T0);
        engine->trim_ratio.set(0.25f, T0);
        engine->fuel_rate_m3_s.set(1e-6f, T0);
        engine->status_1.set(3, T0);
        engine->transmission.gear.set(TransmissionGear::reverse, T0);
        engine->trip.average_fuel_rate_m3_s.set(2e-6f, T0);
        f.store.mark_instance(ModelField::PropulsionEngines, engines.slot(*engine), Can, T0);
    }
    auto& tanks = model.fluids.tanks;
    for (TankType type : {TankType::fuel, TankType::fresh_water}) {
        auto* tank = tanks.touch(0, type);
        tank->level_ratio.set(type == TankType::fuel ? 0.5f : 0.75f, T0);
        tank->capacity_m3.set(0.2f, T0);
        f.store.mark_instance(ModelField::Tanks, tanks.slot(*tank), Can, T0);
    }
    REQUIRE(tanks.count() == 2);
    auto& inverters = model.electrical.inverters;
    auto* inverter = inverters.touch(4);
    inverter->operating_state.set(InverterState::ac_passthru, T0);
    inverter->enabled.set(true, T0);
    inverter->ac[0].voltage_v.set(230, T0);
    inverter->ac[1].current_a.set(5, T0);
    f.store.mark_instance(ModelField::ElectricalInverters, inverters.slot(*inverter), Can, T0);
    auto& chargers = model.electrical.chargers;
    auto* charger = chargers.touch(1);
    charger->operating_state.set(ChargerState::float_charge, T0);
    f.store.mark_instance(ModelField::ElectricalChargers, chargers.slot(*charger), Can, T0);
    auto& ac = model.electrical.ac_buses;
    auto* shore = ac.touch(0);
    shore->phase[2].breaker_current_a.set(16, T0);
    f.store.mark_instance(ModelField::ElectricalAcBuses, ac.slot(*shore), Can, T0);
    auto& dc = model.electrical.dc_sources;
    auto* source = dc.touch(7);
    source->voltage_v.set(12.5f, T0);
    f.store.mark_instance(ModelField::ElectricalDcSources, dc.slot(*source), Can, T0);
    auto& switches = model.electrical.switch_banks;
    auto* bank = switches.touch(3);
    bank->states.set({0x08000003u, 0x08000002u}, T0); // 1 off, 2 on, 28 on
    f.store.mark_instance(ModelField::ElectricalSwitchBanks, switches.slot(*bank), Can, T0);
    // A named room has one path, so both instances update the same record.
    auto& zones = model.env.zones;
    for (uint8_t instance : {0, 5}) {
        auto* room = zones.touch(instance, EnvironmentZone::engine_room);
        room->temperature_k.set(300.0f + instance, T0);
        f.store.mark_instance(ModelField::EnvironmentZones, zones.slot(*room), Can, T0);
    }
    auto* inside = zones.touch(5, EnvironmentZone::inside);
    inside->relative_humidity_ratio.set(0.6f, T0);
    f.store.mark_instance(ModelField::EnvironmentZones, zones.slot(*inside), Can, T0);
    REQUIRE(zones.count() == 2);

    const Sink sink = f.publish();
    NEAR(sink.number("propulsion.port.revolutions"), 20, 1e-6);
    NEAR(sink.number("propulsion.starboard.revolutions"), 21, 1e-6);
    NEAR(sink.number("propulsion.2.revolutions"), 22, 1e-6);
    NEAR(sink.number("propulsion.port.drive.trimState"), 0.25, 1e-6);
    NEAR(sink.number("propulsion.port.fuel.rate"), 1e-6, 1e-9);
    NEAR(sink.number("propulsion.port.trip.fuelRate.average"), 2e-6, 1e-9);
    REQUIRE(sink.text("propulsion.port.transmission.gear") == "\"Reverse\"");
    NEAR(sink.number("tanks.fuel.0.currentLevel"), 0.5, 1e-6);
    NEAR(sink.number("tanks.freshWater.0.currentLevel"), 0.75, 1e-6);
    REQUIRE(sink.text("electrical.inverters.4.operatingState") == "\"ac passthru\"");
    REQUIRE(sink.text("electrical.inverters.4.enabled") == "true");
    NEAR(sink.number("electrical.inverters.4.ac.lineNeutralVoltage"), 230, 1e-6);
    NEAR(sink.number("electrical.inverters.4.ac.phase.B.current"), 5, 1e-6);
    REQUIRE(sink.text("electrical.chargers.1.operatingState") == "\"float\"");
    NEAR(sink.number("electrical.ac.0.phase.C.breaker.ratedCurrent"), 16, 1e-6);
    NEAR(sink.number("electrical.dc.7.voltage"), 12.5, 1e-6);
    REQUIRE(sink.text("electrical.switches.bank.3.1.state") == "0");
    REQUIRE(sink.text("electrical.switches.bank.3.2.state") == "1");
    REQUIRE(sink.text("electrical.switches.bank.3.28.state") == "1");
    REQUIRE(sink.text("electrical.switches.bank.3.28.order") == "28");
    REQUIRE(!sink.has("electrical.switches.bank.3.3.state"));
    NEAR(sink.number("environment.inside.engineRoom.temperature"), 305, 1e-4);
    NEAR(sink.number("environment.inside.5.relativeHumidity"), 0.6, 1e-6);
    // Status bits stay in the model; they have no Signal K path of their own.
    REQUIRE(model.propulsion.engines.records[0].status_1.value == 3);
    REQUIRE(f.store.dropped_change_count() == 0 && f.publisher->dropped_publish_count() == 0);
}

void only_changed_values_are_sent() {
    Fixture f;
    auto& battery = f.battery(3);
    battery.voltage_v.set(12.6f, T0);
    battery.current_a.set(-4.0f, T0);
    f.mark(battery, Can, T0);
    REQUIRE(f.publish().values.size() == 2);
    battery.current_a.set(-5.0f, T0 + 1);
    f.mark(battery, Can, T0 + 1);
    battery.current_a.set(-6.0f, T0 + 2);
    f.mark(battery, Can, T0 + 2);
    REQUIRE(f.store.pending_change_count() == 1);
    const Sink sink = f.publish();
    REQUIRE(sink.order.size() == 1);
    NEAR(sink.number("electrical.batteries.3.current"), -6, 1e-6);
    // Marking without new values does nothing.
    f.mark(battery, Can, T0 + 3);
    REQUIRE(f.store.pending_change_count() == 0);
    // A record that never got a value is not kept.
    auto& empty = f.battery(9);
    f.mark(empty, Can, T0);
    REQUIRE(f.store.model().batteries.banks.find(9) == nullptr);
}

void two_devices_share_an_instance() {
    Fixture f;
    auto& battery = f.battery(0);
    battery.voltage_v.set(12.6f, T0);
    f.mark(battery, Shunt, T0);
    battery.state_of_charge_ratio.set(0.9f, T0);
    f.mark(battery, Monitor, T0);
    const Sink sink = f.publish();
    REQUIRE(sink.deltas == 2);
    REQUIRE(sink.label("electrical.batteries.0.voltage") == "n2k-501");
    REQUIRE(sink.label("electrical.batteries.0.capacity.stateOfCharge") == "n2k-502");

    JsonDocument doc;
    REQUIRE(!deserializeJson(doc, f.rest("vessels/self/electrical/batteries/0")));
    REQUIRE(std::strcmp(doc["voltage"]["$source"], "connector0-501") == 0);
    REQUIRE(std::strcmp(doc["capacity"]["stateOfCharge"]["$source"], "connector0-502") == 0);
    JsonDocument sources;
    REQUIRE(!deserializeJson(sources, f.rest("sources")));
    REQUIRE(sources["connector0-501"]["label"] == "n2k" && sources["connector0-502"]["label"] == "n2k");

    // A disconnect removes that device's values only.
    battery.voltage_v.set(12.7f, T0 + 1);
    f.mark(battery, Shunt, T0 + 1);
    f.store.disconnect(Shunt, T0 + 2);
    REQUIRE(f.publish().values.empty());
    REQUIRE(!battery.voltage_v.valid && battery.state_of_charge_ratio.valid);
    f.rest("vessels/self/electrical/batteries/0/voltage", 0, SignalKModelWriteResult::NotFound);
    f.store.disconnect(Monitor, T0 + 3);
    REQUIRE(f.store.model().batteries.banks.count() == 0);
    f.rest("vessels/self/electrical", 0, SignalKModelWriteResult::NotFound);
}

void newest_device_wins() {
    Fixture f;
    auto& battery = f.battery(0);
    battery.voltage_v.set(12.0f, T0);
    f.mark(battery, Shunt, T0);
    battery.voltage_v.set(13.0f, T0 + 1);
    f.mark(battery, Monitor, T0 + 1);
    const Sink sink = f.publish();
    REQUIRE(sink.order.size() == 1);
    REQUIRE(sink.label("electrical.batteries.0.voltage") == "n2k-502");
    NEAR(sink.number("electrical.batteries.0.voltage"), 13, 1e-6);
    // The previous owner leaving must not remove the newer value.
    f.store.disconnect(Shunt, T0 + 2);
    REQUIRE(battery.voltage_v.valid);
}

// Instance data shares "propulsion" and "environment" with fixed model fields.
void rest_tree_is_merged() {
    Fixture f;
    auto& model = f.store.model();
    model.propulsion.revolutions.speed_rpm.set(600, T0);
    f.store.mark_changed(ModelField::PropulsionRevolutionsSpeedRpm, Can, T0);
    model.env.air_temperature_c.set(20, T0);
    f.store.mark_changed(ModelField::EnvAirTemperatureC, Can, T0);
    auto* engine = model.propulsion.engines.touch(1);
    engine->speed_hz.set(30, T0);
    engine->fuel_rate_m3_s.set(1e-6f, T0);
    engine->oil_pressure_pa.set(300000, T0);
    engine->fuel_pressure_pa.set(1000, T0);
    f.store.mark_instance(ModelField::PropulsionEngines, model.propulsion.engines.slot(*engine), Can, T0);
    for (uint8_t instance : {1, 2}) {
        auto* zone = model.env.zones.touch(instance, EnvironmentZone::inside);
        zone->temperature_k.set(290.0f + instance, T0);
        f.store.mark_instance(ModelField::EnvironmentZones, model.env.zones.slot(*zone), Can, T0);
        auto* fuel = model.fluids.tanks.touch(instance, TankType::fuel);
        fuel->level_ratio.set(0.1f * instance, T0);
        f.store.mark_instance(ModelField::Tanks, model.fluids.tanks.slot(*fuel), Can, T0);
        auto* water = model.fluids.tanks.touch(instance, TankType::black_water);
        water->level_ratio.set(0.2f, T0);
        f.store.mark_instance(ModelField::Tanks, model.fluids.tanks.slot(*water), Can, T0);
        auto& battery = f.battery(instance);
        battery.voltage_v.set(12, T0);
        f.mark(battery, Can, T0);
    }
    auto* charger = model.electrical.chargers.touch(0);
    charger->enabled.set(false, T0);
    f.store.mark_instance(ModelField::ElectricalChargers, model.electrical.chargers.slot(*charger), Can, T0);

    JsonDocument doc;
    REQUIRE(!deserializeJson(doc, f.rest(""), DeserializationOption::NestingLimit(20)));
    JsonObject self = doc["vessels"].as<JsonObject>().begin()->value();
    NEAR(self["propulsion"]["main"]["revolutions"]["value"].as<double>(), 10, 1e-4);
    NEAR(self["propulsion"]["starboard"]["revolutions"]["value"].as<double>(), 30, 1e-4);
    REQUIRE(self["propulsion"]["starboard"]["fuel"].size() == 2);
    REQUIRE(self["environment"]["outside"]["temperature"]["value"].is<double>());
    REQUIRE(self["environment"]["inside"].size() == 2);
    REQUIRE(self["tanks"]["fuel"].size() == 2 && self["tanks"]["blackWater"].size() == 2);
    REQUIRE(self["electrical"]["batteries"].size() == 2);
    REQUIRE(self["electrical"]["chargers"]["0"]["enabled"]["value"] == false);

    // Every level is addressable.
    f.rest("vessels/self/propulsion");
    f.rest("vessels/self/tanks/fuel");
    f.rest("vessels/self/propulsion/starboard/fuel");
    JsonDocument leaf;
    REQUIRE(!deserializeJson(leaf, f.rest("vessels/self/tanks/fuel/2/currentLevel")));
    NEAR(leaf["value"].as<double>(), 0.2, 1e-6);
    for (const char* missing : {"vessels/self/tanks/fuel/3", "vessels/self/tanks/fu", "vessels/self/electrical/batteries/1/volt",
                                "vessels/self/electrical/batteries/1/voltage/value2", "vessels/self/propulsion/port"})
        f.rest(missing, 0, SignalKModelWriteResult::NotFound);
}

// Checks the schema of every table: unique paths, and valid REST JSON.
void every_value_has_its_own_path() {
    Fixture f;
    auto fill = [&](auto& table, ModelField field) {
        using Record = typename std::decay_t<decltype(table)>::Record;
        for (size_t i = 0; i < table.capacity(); ++i) {
            auto* record = table.touch(static_cast<uint8_t>(i));
            if (!record) break;
            InstanceSchema<Record>::fields(*record, [&](const char*, const char*, auto& value) {
                using T = std::decay_t<decltype(value.value)>;
                if constexpr (std::is_same<T, SwitchStates>::value) value.set({0x0fffffffu, 1u}, T0);
                else value.set(T{}, T0);
            });
            f.store.mark_instance(field, i, Can, T0);
        }
    };
    auto& model = f.store.model();
    fill(model.propulsion.engines, ModelField::PropulsionEngines);
    fill(model.batteries.banks, ModelField::ElectricalBatteries);
    fill(model.electrical.chargers, ModelField::ElectricalChargers);
    fill(model.electrical.inverters, ModelField::ElectricalInverters);
    fill(model.electrical.converters, ModelField::ElectricalConverters);
    fill(model.electrical.ac_buses, ModelField::ElectricalAcBuses);
    fill(model.electrical.dc_sources, ModelField::ElectricalDcSources);
    fill(model.electrical.switch_banks, ModelField::ElectricalSwitchBanks);
    fill(model.fluids.tanks, ModelField::Tanks);
    fill(model.env.zones, ModelField::EnvironmentZones);
    for (size_t i = 0; i < model.notifications.device_alerts.capacity(); ++i) {
        auto* alert = touch_device_alert(model.notifications.device_alerts, {AlertSeverity::alarm, AlertCategory::technical, 1, static_cast<uint16_t>(i)}, true, T0);
        REQUIRE(alert);
        DeviceAlertReport report;
        report.state = AlertState::active;
        alert->report.set(report, T0);
        f.store.mark_instance(ModelField::DeviceAlerts, i, Can, T0);
    }
    size_t slots = 0;
    for_each_instance(model, [&](const MutableInstanceRef<float>&, size_t position) { REQUIRE(position < InstanceSlotCount); ++slots; });
    REQUIRE(slots == InstanceSlotCount - (EnvironmentZoneCapacity - model.env.zones.count()));
    const Sink sink = f.publish();
    REQUIRE(sink.order.size() == sink.values.size() && sink.values.size() > 1000);
    REQUIRE(f.publisher->dropped_publish_count() == 0);
    const std::string all = f.rest("");
    size_t leaves = 0;
    for (size_t at = all.find("\"$source\":"); at != std::string::npos; at = all.find("\"$source\":", at + 1)) ++leaves;
    REQUIRE(leaves == sink.values.size());
    Sink snapshot;
    f.publisher->publish_current(snapshot, T0);
    REQUIRE(snapshot.values == sink.values);
}

void old_values_expire() {
    Fixture f;
    f.config.publisher.current_value_timeout_ms = 1000;
    auto& battery = f.battery(0);
    battery.voltage_v.set(12, T0);
    battery.current_a.set(1, T0 + 900000);
    f.mark(battery, Can, T0 + 900000);
    f.rest("vessels/self/electrical/batteries/0/voltage", T0 + 1000000);
    f.rest("vessels/self/electrical/batteries/0/voltage", T0 + 1000001, SignalKModelWriteResult::NotFound);
    Sink sink;
    f.publisher->publish_current(sink, T0 + 1500000);
    REQUIRE(sink.order.size() == 1 && sink.has("electrical.batteries.0.current"));
    f.rest("vessels/self/electrical", T0 + 3000000, SignalKModelWriteResult::NotFound);
}

// Each part of the attitude has its own age.
void old_attitude_expires() {
    Fixture f;
    f.config.publisher.current_value_timeout_ms = 1000;
    auto& imu = f.store.model().ins.imu;
    imu.pitch_deg.set(1, T0);
    f.store.mark_changed(ModelField::ImuPitchDeg, Can, T0);
    imu.yaw_deg.set(2, T0 + 900000);
    f.store.mark_changed(ModelField::ImuYawDeg, Can, T0 + 900000);
    auto parts = [&](uint64_t now) {
        Sink sink;
        f.publisher->publish_current(sink, now);
        JsonDocument attitude;
        if (sink.has("navigation.attitude")) REQUIRE(!deserializeJson(attitude, sink.text("navigation.attitude")));
        return std::string(attitude["pitch"].isNull() ? "" : "pitch") + (attitude["yaw"].isNull() ? "" : "yaw");
    };
    REQUIRE(parts(T0 + 1000000) == "pitchyaw");
    REQUIRE(parts(T0 + 1000001) == "yaw");
    imu.pitch_deg.set(1, T0 + 1800000);
    f.store.mark_changed(ModelField::ImuPitchDeg, Can, T0 + 1800000);
    REQUIRE(parts(T0 + 1900001) == "pitch");
    REQUIRE(parts(T0 + 2800001).empty());
}

// A slow client must get every value exactly once.
void snapshot_resumes() {
    Fixture f;
    f.config.publisher.json_buffer_size = 384;
    auto& model = f.store.model();
    model.gnss.fix.speed_kn.set(5, T0);
    f.store.mark_changed(ModelField::GnssSpeedKn, Can, T0);
    for (uint8_t i = 0; i < 6; ++i) {
        auto& battery = f.battery(i);
        battery.voltage_v.set(12, T0);
        battery.temperature_k.set(290, T0);
        battery.nominal_capacity_c.set(360000, T0);
        f.mark(battery, i % 2 ? Shunt : Monitor, T0);
        battery.chemistry.set(BatteryChemistry::lithium, T0);
        f.mark(battery, Can, T0);
    }
    auto* bank = model.electrical.switch_banks.touch(0);
    bank->states.set({0x0fffffffu, 0x05555555u}, T0);
    f.store.mark_instance(ModelField::ElectricalSwitchBanks, 0, Can, T0);
    auto& target = model.ais.targets.touch(366000001, T0);
    target.latitude_deg.set(1, T0);
    target.longitude_deg.set(2, T0);
    target.last_position_update_us = T0;
    target.input_id = target.position_input_id = Can;
    f.store.mark_changed(ModelField::AisTargetsObject, Can, T0);

    Sink whole;
    REQUIRE(f.publisher->publish_current(whole, T0, true));
    REQUIRE(whole.values.size() == 1 + 6 * 4 + 28 * 2 + 2); // AIS adds identity and position

    RefusingSink slow;
    SignalKSnapshotCursor cursor;
    bool changed = false;
    size_t calls = 0;
    while (!f.publisher->publish_current(slow, T0, true, &cursor)) {
        REQUIRE(++calls < 1000);
        // A value appearing before the resume point must not shift it.
        if (!changed && cursor.position > SignalKPublisher<float>::SnapshotInstanceCursorBase + EngineCapacity + 2) {
            auto& first = f.battery(0);
            first.current_a.set(1, T0);
            f.mark(first, Can, T0);
            changed = true;
        }
    }
    REQUIRE(changed && calls > 5);
    std::vector<std::string> expected = whole.order;
    REQUIRE(slow.inner.order == expected);
}

void resume_inside_a_record() {
    Fixture f;
    f.config.publisher.json_buffer_size = 384;
    auto& battery = f.battery(0);
    battery.temperature_k.set(290, T0);
    battery.state_of_charge_ratio.set(0.5f, T0);
    battery.state_of_health_ratio.set(0.6f, T0);
    battery.time_remaining_s.set(60, T0);
    battery.nominal_capacity_c.set(360000, T0);
    battery.nominal_voltage_v.set(12, T0);
    battery.type.set(BatteryType::agm, T0);
    battery.chemistry.set(BatteryChemistry::lead, T0);
    f.mark(battery, Can, T0);
    Sink whole;
    REQUIRE(f.publisher->publish_current(whole, T0));
    REQUIRE(whole.deltas > 2 && whole.values.size() == 8);
    RefusingSink slow;
    SignalKSnapshotCursor cursor;
    bool added = false;
    while (!f.publisher->publish_current(slow, T0, false, &cursor)) {
        if (added || cursor.value < 3) continue;
        // Voltage comes before the resume point in the same record.
        battery.voltage_v.set(12, T0);
        f.mark(battery, Can, T0);
        added = true;
    }
    REQUIRE(added);
    REQUIRE(slow.inner.order == whole.order);
}

void receive_only_values_are_not_republished() {
    Fixture f;
    f.store.receive_only(Can + 1);
    auto& battery = f.battery(0);
    battery.voltage_v.set(12, T0);
    f.mark(battery, Can + 1, T0);
    REQUIRE(battery.voltage_v.valid && f.store.pending_change_count() == 0);
    f.rest("vessels/self/electrical", 0, SignalKModelWriteResult::NotFound);
    Sink sink;
    f.publisher->publish_current(sink, T0);
    REQUIRE(sink.values.empty());
}

void limits() {
    InstanceTable<BatteryData<float>, 2> table;
    REQUIRE(table.touch(5) && table.touch(6) && table.touch(5) == table.find(5));
    REQUIRE(table.touch(7) == nullptr && table.rejected_count == 1 && table.find(7) == nullptr);

    // Receiver numbers are reused once a device owns nothing any more.
    Fixture f;
    auto& battery = f.battery(0);
    for (size_t i = 0; i < 3 * InstanceOriginCapacity; ++i) {
        battery.voltage_v.set(static_cast<float>(i), T0);
        f.mark(battery, ReceiverId{Can, i + 1}, T0);
    }
    REQUIRE(f.store.dropped_instance_report_count() == 0);
    REQUIRE((f.store.instance_receiver(battery.voltage_v.origin) == ReceiverId{Can, 3 * InstanceOriginCapacity}));

    // Too many owners at once: the new report is counted and dropped.
    Fixture g;
    size_t device = 0;
    for (uint8_t i = 0; i < BatteryCapacity; ++i) {
        auto& record = g.battery(i);
        InstanceValue<float>* values[] = {&record.voltage_v, &record.current_a, &record.temperature_k, &record.time_remaining_s};
        for (auto* value : values) {
            value->set(1, T0);
            g.mark(record, ReceiverId{Can, ++device}, T0);
        }
    }
    REQUIRE(device == InstanceOriginCapacity && g.store.dropped_instance_report_count() == 0);
    auto& record = g.battery(0);
    record.ripple_voltage_v.set(1, T0);
    g.mark(record, ReceiverId{Can, 9999}, T0);
    REQUIRE(g.store.dropped_instance_report_count() == 1 && !record.ripple_voltage_v.valid && record.voltage_v.valid);
    // Replacing the only value of another device needs no further number.
    record.voltage_v.set(2, T0);
    g.mark(record, ReceiverId{Can, 9999}, T0);
    REQUIRE(g.store.dropped_instance_report_count() == 1 && record.voltage_v.valid);
    REQUIRE((g.store.instance_receiver(record.voltage_v.origin) == ReceiverId{Can, 9999}));

    // Receiver 0 is a normal receiver.
    Fixture h;
    auto& own = h.battery(0);
    own.voltage_v.set(1, T0);
    h.mark(own, ReceiverId{}, T0);
    own.current_a.set(1, T0);
    h.mark(own, Shunt, T0);
    REQUIRE(h.store.instance_receiver(own.voltage_v.origin) == ReceiverId{});
    REQUIRE(h.publish().values.size() == 2);
}

void new_single_values() {
    Fixture f;
    auto& model = f.store.model();
    model.gnss.fix.track_magnetic_deg.set(90, T0);
    model.gnss.fix.gnss_system.set(GnssSystem::gps_glonass, T0);
    model.gnss.fix.integrity.set(GnssIntegrity::safe, T0);
    model.ins.imu.yaw_deg.set(180, T0);
    model.sea.water_speed_reference.set(WaterSpeedReference::doppler, T0);
    model.sea.transducer_to_keel_m.set(0.4f, T0);
    model.env.apparent_wind_chill_c.set(0, T0);
    model.env.theoretical_wind_chill_c.set(1, T0);
    model.env.heat_index_c.set(2, T0);
    for (ModelField field : {ModelField::GnssTrackMagneticDeg, ModelField::GnssSystemType, ModelField::GnssIntegrityState,
                             ModelField::ImuYawDeg, ModelField::SeaWaterSpeedReference, ModelField::SeaTransducerToKeelM,
                             ModelField::EnvApparentWindChillC, ModelField::EnvTheoreticalWindChillC, ModelField::EnvHeatIndexC})
        f.store.mark_changed(field, Can, T0);
    const Sink sink = f.publish();
    NEAR(sink.number("navigation.courseOverGroundMagnetic"), 1.5708, 1e-3);
    REQUIRE(sink.text("navigation.gnss.type") == "\"Combined GPS/GLONASS\"");
    REQUIRE(sink.text("navigation.gnss.integrity") == "\"Safe\"");
    JsonDocument attitude;
    REQUIRE(!deserializeJson(attitude, sink.text("navigation.attitude")));
    REQUIRE(attitude.size() == 1);
    NEAR(attitude["yaw"].as<double>(), 3.14159, 1e-3);
    REQUIRE(sink.text("navigation.speedThroughWaterReferenceType") == "\"Doppler\"");
    NEAR(sink.number("environment.depth.transducerToKeel"), 0.4, 1e-6);
    NEAR(sink.number("environment.outside.apparentWindChillTemperature"), 273.15, 1e-3);
    NEAR(sink.number("environment.outside.theoreticalWindChillTemperature"), 274.15, 1e-3);
    NEAR(sink.number("environment.outside.heatIndexTemperature"), 275.15, 1e-3);
    REQUIRE(source_priority(SensorSource::nmea2000) < source_priority(SensorSource::none));
}
}

int main() {
    paths_and_units();
    only_changed_values_are_sent();
    two_devices_share_an_instance();
    newest_device_wins();
    rest_tree_is_merged();
    every_value_has_its_own_path();
    old_values_expire();
    old_attitude_expires();
    snapshot_resumes();
    resume_inside_a_record();
    receive_only_values_are_not_republished();
    limits();
    new_single_values();
    return 0;
}
