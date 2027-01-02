// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// NMEA 2000 messages all the way to Signal K deltas.

#include <ArduinoJson.h>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <n2k/library.hpp>
#include <signalk_mini/nmea2000_input.hpp>
#include <signalk_mini/publisher.hpp>
#include <signalk_mini/signalk_full_model_writer.hpp>

#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1); } } while (0)

using namespace signalk_mini;

namespace {
constexpr uint8_t Gps = 20, Plotter = 21;

struct Sink {
    // source and path -> JSON value
    std::map<std::string, std::string> values;
    void write_signal_k_delta(const char* json, size_t size) {
        JsonDocument doc;
        REQUIRE(!deserializeJson(doc, std::string(json, size)));
        JsonArray updates = doc["updates"];
        for (JsonObject update : updates) {
            JsonArray items = update["values"];
            for (JsonObject item : items) {
                std::string text;
                serializeJson(item["value"], text);
                values[update["source"]["label"].as<std::string>() + " " + item["path"].as<std::string>()] = text;
            }
        }
    }
    const std::string& text(const char* key) const {
        const auto found = values.find(key);
        if (found == values.end()) {
            std::fprintf(stderr, "no value for %s\n", key);
            for (const auto& v : values) std::fprintf(stderr, "  %s = %s\n", v.first.c_str(), v.second.c_str());
            std::exit(1);
        }
        return found->second;
    }
    void near(const char* key, double expected, double tolerance = 1e-4) const {
        const double value = std::atof(text(key).c_str());
        if (std::fabs(value - expected) > tolerance) {
            std::fprintf(stderr, "%s is %g, expected %g\n", key, value, expected);
            std::exit(1);
        }
    }
};

struct Bus {
    ConnectorConfig connectors[1];
    SignalKMiniConfig config;
    std::unique_ptr<ModelStore<float>> store = std::make_unique<ModelStore<float>>();
    Nmea2000Input<float> input{*store};
    std::unique_ptr<SignalKPublisher<float>> publisher;
    uint64_t now = 1000000;
    tN2kMsg msg;

    Bus() {
        connectors[0].label = "n2k";
        connectors[0].enabled = true;
        connectors[0].protocol.kind = ConnectorProtocol::Nmea2000;
        config.connectors = connectors;
        config.connector_count = 1;
        publisher = std::make_unique<SignalKPublisher<float>>(*store, config);
    }
    void send(uint8_t source) {
        REQUIRE(input.feed({static_cast<uint32_t>(msg.PGN), source, msg.Data, static_cast<size_t>(msg.DataLen)}, FirstConnectorSourceId, now));
        msg.Clear();
    }
    Sink publish() {
        Sink sink;
        while (store->pending_change_count()) publisher->publish_pending(sink);
        return sink;
    }
};

// Devices on a bus may take another address at any time.
void claimed_addresses() {
    Bus bus;
    auto claim = [&](uint8_t address, unsigned long number) {
        SetN2kPGN60928(bus.msg, number, 2000, 130, 85, 4);
        bus.send(address);
    };
    auto voltage = [&](uint8_t address, uint8_t instance, double volts) {
        SetN2kPGN127508(bus.msg, instance, volts);
        bus.send(address);
    };
    auto known = [&](uint8_t instance) { return bus.store->model().batteries.banks.find(instance) != nullptr; };
    voltage(20, 1, 12);
    claim(20, 1); // the first claim says who it has been all the time
    claim(21, 2);
    voltage(21, 2, 13);
    claim(20, 1); // claims are repeated on request
    REQUIRE(known(1) && known(2));
    claim(30, 1); // moves
    REQUIRE(!known(1) && known(2));
    voltage(30, 1, 12);
    claim(21, 1); // takes the address of the other one
    REQUIRE(!known(1) && !known(2));
    claim(21, 1);
    voltage(21, 1, 12);
    voltage(22, 3, 14);
    REQUIRE(known(1) && known(3));
    bus.input.disconnect(FirstConnectorSourceId, bus.now);
    REQUIRE(!known(1) && !known(3));
}

// What the alerts, the radio, the pilot and the route are called in Signal K.
void other_messages() {
    Bus bus;
    auto raw = [&](uint32_t pgn, const std::vector<uint8_t>& data, uint8_t source) {
        REQUIRE(bus.input.feed({pgn, source, data.data(), data.size()}, FirstConnectorSourceId, bus.now));
    };
    std::vector<uint8_t> alert(28, 0), text = {0x12, 5, 0, 0xe9, 3, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 9, 1, '"', 'H', 'o', 't', '"', '\\', '!', 4, 1, 'E', 'R'};
    alert[0] = 0x12;
    alert[1] = 5;
    alert[3] = 0xe9;
    alert[4] = 3;
    alert[27] = 2;
    raw(126985, text, Gps);
    REQUIRE(bus.publish().values.empty());
    raw(126983, alert, Gps);
    raw(127750, {1, 0, 3, 0xff, 0xff, 0xff, 0xff, 0xff}, Gps);
    raw(65379, {0x3b, 0x9f, 0x40, 0, 0, 0, 0, 0xff}, Plotter);
    raw(65345, {0x3b, 0x9f, 0x10, 0x27, 0xff, 0xff, 0xff, 0xff}, Plotter);
    SetN2kPGN129285(bus.msg, 0, 1, 2, N2kdir_forward, "Home", N2kDD002_No);
    REQUIRE(AppendN2kPGN129285(bus.msg, 1, "Harbour", 42, -70) && AppendN2kPGN129285(bus.msg, 2, "Buoy", 42.5, -70.25));
    bus.send(Plotter);
    Sink sink = bus.publish();
    const std::string hot = "\"message\":\"\\\"Hot\\\"\\\\!\",\"location\":\"ER\"}";
    REQUIRE(sink.text("n2k-20 notifications.nmea.alarm.technical.5.1001") == "{\"state\":\"alarm\",\"method\":[\"visual\",\"sound\"]," + hot);
    REQUIRE(sink.text("n2k-20 electrical.converters.0.operatingState") == "\"bulk\"");
    REQUIRE(sink.text("n2k-21 steering.autopilot.state") == "\"auto\"");
    sink.near("n2k-21 steering.autopilot.target.windAngleApparent", 1);
    REQUIRE(sink.text("n2k-21 navigation.courseGreatCircle.activeRoute.name") == "\"Home\"");
    REQUIRE(sink.text("n2k-21 navigation.courseGreatCircle.previousPoint.id") == "\"Harbour\"");
    REQUIRE(sink.text("n2k-21 navigation.courseGreatCircle.nextPoint.id") == "\"Buoy\"");

    // A client that connects later gets the same, and REST too.
    Sink snapshot;
    REQUIRE(bus.publisher->publish_current(snapshot, bus.now));
    for (const auto& value : sink.values) REQUIRE(snapshot.text(value.first.c_str()) == value.second);
    char json[4096];
    SignalKJsonStreamWriter out(json, sizeof(json));
    REQUIRE(SignalKFullModelWriter<float>().write_api_path(out, "vessels/self", *bus.store, bus.config, bus.now) == SignalKModelWriteResult::Written);
    JsonDocument doc;
    REQUIRE(!deserializeJson(doc, json));
    REQUIRE(doc["notifications"]["nmea"]["alarm"]["technical"]["5"]["1001"]["value"]["message"] == "\"Hot\"\\!");

    alert[27] = 1;
    raw(126983, alert, Gps);
    REQUIRE(bus.publish().text("n2k-20 notifications.nmea.alarm.technical.5.1001") == "{\"state\":\"normal\",\"method\":[]," + hot);

    // Names that are gone are taken back, once.
    for (int i = 0; i < 2; ++i) {
        SetN2kPGN129285(bus.msg, 0, 1, 3, N2kdir_forward, "", N2kDD002_No);
        REQUIRE(AppendN2kPGN129285(bus.msg, 1, "", 42, -70) && AppendN2kPGN129285(bus.msg, 2, "", 42.5, -70.25));
        bus.send(Plotter);
        sink = bus.publish();
        REQUIRE(sink.values.size() == (i ? 0u : 3u));
        for (const auto& value : sink.values) REQUIRE(value.second == "null");
    }
}

// However long its texts are, the state of an alert reaches the clients of a
// server with small buffers.
void long_alerts() {
    Bus bus;
    std::vector<uint8_t> text = {0x01, 255, 0, 0xfc, 0xff, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 65, 1};
    text.insert(text.end(), 63, '"');
    text.insert(text.end(), {33, 1});
    text.insert(text.end(), 31, 'L');
    std::vector<uint8_t> alert(28, 0);
    alert[0] = 0x01;
    alert[1] = 255;
    alert[3] = 0xfc;
    alert[4] = 0xff;
    alert[27] = 2;
    REQUIRE(bus.input.feed({126985, 250, text.data(), text.size()}, FirstConnectorSourceId, bus.now));
    REQUIRE(bus.input.feed({126983, 250, alert.data(), alert.size()}, FirstConnectorSourceId, bus.now));
    SignalKPublisher<float, 384, 8> small(*bus.store, bus.config);
    Sink sink;
    while (bus.store->pending_change_count()) small.publish_pending(sink);
    const std::string got = sink.text("n2k-250 notifications.nmea.emergencyalarm.navigational.255.65532");
    REQUIRE(got.find("{\"state\":\"emergency\",\"method\":[\"visual\",\"sound\"],\"message\":\"\\\"") == 0);
    REQUIRE(small.truncated_value_count() == 1 && small.dropped_publish_count() == 0);
}

// An alert that gives way to another is ended first, by the device it is from.
void full_alert_table() {
    Bus bus;
    std::vector<uint8_t> alert(28, 0);
    alert[0] = 0x12;
    alert[27] = 2;
    auto send = [&](uint8_t source, size_t id) {
        alert[3] = static_cast<uint8_t>(id);
        REQUIRE(bus.input.feed({126983, source, alert.data(), alert.size()}, FirstConnectorSourceId, bus.now));
        return bus.publish();
    };
    for (size_t i = 0; i < ship_data_model::DeviceAlertCapacity; ++i, ++bus.now) send(Gps, i);
    bus.now += 61000000;
    Sink sink = send(Plotter, 200);
    REQUIRE(sink.values.size() == 1);
    REQUIRE(sink.text("n2k-20 notifications.nmea.alarm.technical.0.0").find("{\"state\":\"normal\"") == 0);
    sink = send(Plotter, 200);
    REQUIRE(sink.values.size() == 1);
    REQUIRE(sink.text("n2k-21 notifications.nmea.alarm.technical.0.200").find("{\"state\":\"alarm\"") == 0);
}
} // namespace

int main() {
    claimed_addresses();
    other_messages();
    long_alerts();
    full_alert_table();
    Bus bus;
    // Two devices that report the same values stay apart.
    SetN2kPGN129025(bus.msg, 42.25, -70.5);
    bus.send(Gps);
    Sink sink = bus.publish();
    REQUIRE(sink.text("n2k-20 navigation.position").find("42.25") != std::string::npos);
    SetN2kPGN129025(bus.msg, 42.5, -70.75);
    bus.send(Plotter);
    SetN2kPGN130306(bus.msg, 1, 5, 1, N2kWind_Apparent);
    bus.send(Gps);
    SetN2kPGN130306(bus.msg, 1, 7, 2, N2kWind_Apparent);
    bus.send(Plotter);
    SetN2kPGN130306(bus.msg, 1, 9, 3, N2kWind_True_North);
    bus.send(Plotter);
    SetN2kPGN127508(bus.msg, 0, 12.5, -5);
    bus.send(Gps);
    SetN2kPGN127508(bus.msg, 1, 25);
    bus.send(Plotter);
    SetN2kPGN127488(bus.msg, 0, 1800);
    bus.send(Plotter);
    SetN2kPGN127505(bus.msg, 2, N2kft_Fuel, 50, 400);
    bus.send(Plotter);
    SetN2kPGN130312(bus.msg, 1, 0, N2kts_RefridgerationTemperature, 277.15);
    bus.send(Plotter);
    SetN2kPGN129038(bus.msg, 1, N2kaisr_Initial, 367000001, 42.5, -70.5, true, false, 30, 1.0, 5.0, N2kaischannel_A_VDL_reception, 1.1, 0, N2kaisns_At_Anchor);
    bus.send(Plotter);
    sink = bus.publish();
    REQUIRE(sink.text("n2k-21 navigation.position").find("42.5") != std::string::npos);
    sink.near("n2k-20 environment.wind.speedApparent", 5);
    sink.near("n2k-21 environment.wind.speedApparent", 7);
    sink.near("n2k-21 environment.wind.angleApparent", 2);
    sink.near("n2k-21 environment.wind.speedOverGround", 9);
    sink.near("n2k-21 environment.wind.directionTrue", 3);
    sink.near("n2k-20 electrical.batteries.0.voltage", 12.5);
    sink.near("n2k-20 electrical.batteries.0.current", -5);
    sink.near("n2k-21 electrical.batteries.1.voltage", 25);
    sink.near("n2k-21 propulsion.port.revolutions", 30);
    sink.near("n2k-21 tanks.fuel.2.currentLevel", 0.5);
    sink.near("n2k-21 tanks.fuel.2.capacity", 0.4);
    sink.near("n2k-21 environment.inside.refrigerator.temperature", 277.15);
    sink.near("n2k navigation.speedOverGround", 5); // of the AIS target

    // A lost fix withdraws the position of that device only.
    bus.now += 1000000;
    SetN2kPGN129029(bus.msg, 1, 20454, 36000, N2kDoubleNA, N2kDoubleNA, N2kDoubleNA, N2kGNSSt_GPS, N2kGNSSm_noGNSS, 0, N2kDoubleNA);
    bus.send(Gps);
    SetN2kPGN129025(bus.msg, 42.75, -70.75);
    bus.send(Plotter);
    SetN2kPGN129025(bus.msg, 42.25, -70.5);
    bus.send(Gps);
    sink = bus.publish();
    REQUIRE(sink.text("n2k-20 navigation.position") == "null");
    REQUIRE(sink.text("n2k-21 navigation.position").find("42.75") != std::string::npos);
    std::puts("NMEA 2000 to Signal K tests passed");
    return 0;
}
