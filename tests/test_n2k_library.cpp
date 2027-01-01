// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// The vendored NMEA2000 library builds and works on every native compiler: a
// multi-frame message passes between two nodes on an in-memory bus.

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <deque>
#include <vector>

#include <n2k/library.hpp>

#ifdef F
#error "The NMEA2000 library's F() macro must stay inside n2k/library.hpp"
#endif

#define REQUIRE(x) do { if (!(x)) { fprintf(stderr, "failed line %d: %s\n", __LINE__, #x); return 1; } } while (0)

struct Frame {
    unsigned long id;
    std::vector<uint8_t> data;
};

class Node : public tNMEA2000 {
public:
    Node* other = nullptr;
    std::deque<Frame> received;
    std::vector<tN2kMsg> messages;

    explicit Node(uint8_t address) {
        SetMode(N2km_ListenAndNode, address);
        EnableForward(false);
        SetMsgHandler(nullptr);
        AttachMsgHandler(&handler_);
    }

protected:
    bool CANOpen() override { return true; }
    bool CANSendFrame(unsigned long id, unsigned char len, const unsigned char* buf, bool) override {
        other->received.push_back({id, {buf, buf + len}});
        return true;
    }
    bool CANGetFrame(unsigned long& id, unsigned char& len, unsigned char* buf) override {
        if (received.empty()) return false;
        const Frame frame = received.front();
        received.pop_front();
        id = frame.id;
        len = static_cast<unsigned char>(frame.data.size());
        memcpy(buf, frame.data.data(), frame.data.size());
        return true;
    }

private:
    struct Handler : tMsgHandler {
        explicit Handler(Node& node) : tMsgHandler(0), node_(node) {}
        void HandleMsg(const tN2kMsg& message) override { node_.messages.push_back(message); }
        Node& node_;
    } handler_{*this};
};

int main() {
    // The library never frees what a node allocates: nodes live as long as the program.
    static Node& a = *new Node(22);
    static Node& b = *new Node(23);
    a.other = &b;
    b.other = &a;
    const uint32_t start = N2kMillis();
    bool sent = false;
    const tN2kMsg* fix = nullptr;
    while (!fix && N2kMillis() - start < 5000) {
        a.ParseMessages();
        b.ParseMessages();
        if (!sent) {
            tN2kMsg message;
            SetN2kGNSS(message, 1, 20000, 43200, 60.1234567891, 24.9876543211, 12.5, N2kGNSSt_GPS, N2kGNSSm_GNSSfix, 9, 0.8);
            REQUIRE(message.DataLen == 43);
            sent = a.SendMsg(message);
        }
        for (const auto& message : b.messages)
            if (message.PGN == 129029) fix = &message;
    }
    REQUIRE(fix && fix->Source == 22 && fix->DataLen == 43);
    unsigned char sid, satellites, stations;
    uint16_t days, station;
    double seconds, lat, lon, altitude, hdop, pdop, geoid, age;
    tN2kGNSStype type, station_type;
    tN2kGNSSmethod method;
    REQUIRE(ParseN2kGNSS(*fix, sid, days, seconds, lat, lon, altitude, type, method, satellites, hdop, pdop, geoid,
                         stations, station_type, station, age));
    REQUIRE(fabs(lat - 60.1234567891) < 1e-9 && fabs(lon - 24.9876543211) < 1e-9 && satellites == 9);
    puts("The NMEA2000 library passed a fast-packet message between two nodes.");
    return 0;
}
