#pragma once
#include <signalk_mini/nmea0183_input.hpp>
#include <signalk_mini/seatalk_input.hpp>
#include <signalk_mini/ubx_input.hpp>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>

using namespace signalk_mini;
template<class Real>
struct ReplayFeed {
    ModelStore<Real> store;
    Nmea0183Input<Real> input{store};
    uint64_t now = 0;
    bool send(const std::string& body, SourceId id = 10, char prefix = '$', uint64_t peer = 0) {
        char checksum[4];
        std::snprintf(checksum, sizeof checksum, "*%02X",
                      static_cast<unsigned>(nmea0183_connector::nmea_checksum_body(body.c_str())));
        const auto line = prefix + body + checksum;
        now += 1000000;
        return input.feed_line(line.c_str(), id, now, true, ship_data_model::SensorSource::tcp, peer);
    }
};
using Feed = ReplayFeed<double>;
static void require(bool ok) {
    if (!ok) {
        std::fputs("Unexpected fixture failure\n", stderr);
        std::exit(2);
    }
}
static int risks = 0;
static void check(bool ok, const char* name) {
    std::printf("%-5s %s\n", ok ? "PASS" : "RISK", name);
    risks += !ok;
}
