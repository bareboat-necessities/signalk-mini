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
} // namespace

int main() {
    Bus bus;
    // Two devices that report the same values stay apart.
    SetN2kPGN129025(bus.msg, 42.25, -70.5);
    bus.send(Gps);
    Sink sink = bus.publish();
    REQUIRE(sink.text("n2k-21 navigation.position").find("42.25") != std::string::npos);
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
    REQUIRE(sink.text("n2k-22 navigation.position").find("42.5") != std::string::npos);
    sink.near("n2k-21 environment.wind.speedApparent", 5);
    sink.near("n2k-22 environment.wind.speedApparent", 7);
    sink.near("n2k-22 environment.wind.angleApparent", 2);
    sink.near("n2k-22 environment.wind.speedOverGround", 9);
    sink.near("n2k-22 environment.wind.directionTrue", 3);
    sink.near("n2k-21 electrical.batteries.0.voltage", 12.5);
    sink.near("n2k-21 electrical.batteries.0.current", -5);
    sink.near("n2k-22 electrical.batteries.1.voltage", 25);
    sink.near("n2k-22 propulsion.port.revolutions", 30);
    sink.near("n2k-22 tanks.fuel.2.currentLevel", 0.5);
    sink.near("n2k-22 tanks.fuel.2.capacity", 0.4);
    sink.near("n2k-22 environment.inside.refrigerator.temperature", 277.15);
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
    REQUIRE(sink.text("n2k-21 navigation.position") == "null");
    REQUIRE(sink.text("n2k-22 navigation.position").find("42.75") != std::string::npos);
    std::puts("NMEA 2000 to Signal K tests passed");
    return 0;
}
