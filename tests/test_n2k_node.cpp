// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// Devices of the n2k module that share a bus in memory.

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <deque>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <n2k/can_frames.hpp>
#include <n2k/node.hpp>

#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1); } } while (0)

namespace {
struct Received {
    uint32_t pgn;
    uint8_t source;
    std::vector<uint8_t> data;
};

struct Bus;
struct Device {
    Device(Bus& bus, const n2k::NodeConfig& config) : bus(bus), node(config, &Device::put, this) {}
    static bool put(void* context, const n2k::CanFrame& frame);

    Bus& bus;
    n2k::Node node;
};

struct Bus {
    std::vector<std::unique_ptr<Device>> devices;
    std::deque<std::pair<Device*, n2k::CanFrame>> frames;
    n2k::FrameAssembler assembler;
    std::vector<Received> seen;
    size_t taken = 0;
    bool works = true;

    n2k::Node& add(uint8_t address, uint32_t unique_number) {
        n2k::NodeConfig config;
        config.address = address;
        config.unique_number = unique_number;
        config.model = "test device";
        config.version = "1.2.3";
        devices.push_back(std::make_unique<Device>(*this, config));
        return devices.back()->node;
    }
    void deliver() {
        while (!frames.empty()) {
            const auto next = frames.front();
            frames.pop_front();
            assembler.feed(next.second, [&](const n2k::Message& message) {
                seen.push_back({message.pgn, message.source, std::vector<uint8_t>(message.data, message.data + message.size)});
            });
            for (auto& device : devices) if (device.get() != next.first) device->node.receive(next.second);
        }
    }
    template<typename F>
    bool wait(F&& done, int milliseconds = 2000) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
        do {
            for (auto& device : devices) device->node.poll();
            deliver();
            if (done()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (std::chrono::steady_clock::now() < end);
        return false;
    }
    const Received* find(uint32_t pgn, uint8_t source) const {
        for (const Received& message : seen) if (message.pgn == pgn && message.source == source) return &message;
        return nullptr;
    }
    bool sees(uint32_t pgn, uint8_t source) { return wait([&] { return find(pgn, source) != nullptr; }); }
};

bool Device::put(void* context, const n2k::CanFrame& frame) {
    Device& device = *static_cast<Device*>(context);
    if (!device.bus.works) return false;
    ++device.bus.taken;
    device.bus.frames.emplace_back(&device, frame);
    return true;
}

tN2kMsg battery(double volts) {
    tN2kMsg message;
    SetN2kPGN127508(message, 1, volts, 3, 293.15, 1);
    return message;
}

std::vector<uint8_t> bytes(const tN2kMsg& message) { return std::vector<uint8_t>(message.Data, message.Data + message.DataLen); }

tN2kMsg request(uint32_t pgn, uint8_t destination) {
    tN2kMsg message;
    SetN2kPGN59904(message, destination, pgn);
    return message;
}

void claims_an_address() {
    Bus bus;
    n2k::Node& node = bus.add(40, 7);
    REQUIRE(node.address() == n2k::NoAddress);
    REQUIRE(!node.send(battery(12)) && bus.taken == 0);
    REQUIRE(bus.sees(60928, 40));
    // The claim says who it is: manufacturer 2046, number 7, a gateway.
    const Received* claim = bus.find(60928, 40);
    REQUIRE(claim->data.size() == 8);
    const uint32_t identity = claim->data[0] | claim->data[1] << 8 | claim->data[2] << 16 | static_cast<uint32_t>(claim->data[3]) << 24;
    REQUIRE((identity & n2k::MaxUniqueNumber) == 7 && identity >> 21 == 2046);
    REQUIRE(claim->data[5] == 130 && claim->data[6] >> 1 == 25);
    // Others have a quarter of a second to object. Until then it is silent.
    REQUIRE(node.address() == n2k::NoAddress && !node.send(battery(12)) && bus.taken == 1);
    REQUIRE(bus.wait([&] { return node.address() == 40; }));
}

void two_devices() {
    Bus bus;
    n2k::Node& a = bus.add(40, 7);
    n2k::Node& b = bus.add(41, 8);
    REQUIRE(bus.wait([&] { return a.address() == 40 && b.address() == 41; }));
    bus.seen.clear();

    // One frame, and a message of several frames.
    REQUIRE(a.send(battery(12.5)));
    tN2kMsg fix;
    SetN2kGNSS(fix, 1, 20000, 43200, 60.125, 24.5, 12.5, N2kGNSSt_GPS, N2kGNSSm_GNSSfix, 9, 0.8);
    fix.Source = 99; // not the address of the sender, which is what counts
    REQUIRE(b.send(fix));
    REQUIRE(bus.sees(127508, 40) && bus.sees(129029, 41));
    const Received* received = bus.find(129029, 41);
    REQUIRE(received->data == bytes(fix));
    REQUIRE(bus.find(127508, 40)->data == bytes(battery(12.5)));

    // Who are you?
    bus.seen.clear();
    REQUIRE(b.send(request(126996, 40)));
    REQUIRE(bus.sees(126996, 40));
    const auto& product = bus.find(126996, 40)->data;
    const std::string text(product.begin(), product.end());
    REQUIRE(text.find("test device") == 4 && text.find("1.2.3") == 36 && text.find("7") != std::string::npos);
    REQUIRE(b.send(request(126998, 40)) && bus.sees(126998, 40));
    REQUIRE(b.send(request(126464, 40)) && bus.sees(126464, 40));
    bus.seen.clear();
    REQUIRE(b.send(request(60928, 255)) && bus.sees(60928, 40));
    REQUIRE(b.send(request(127508, 40)) && bus.sees(59392, 40)); // "not available"

    // A request for the heartbeat is a message of several frames to one device.
    bus.seen.clear();
    tN2kMsg heartbeat;
    heartbeat.SetPGN(126208);
    heartbeat.Priority = 3;
    heartbeat.Destination = 40;
    heartbeat.AddByte(0);
    heartbeat.Add3ByteInt(126993);
    heartbeat.Add4ByteUInt(30000);
    heartbeat.Add2ByteUInt(0);
    heartbeat.AddByte(0);
    REQUIRE(b.send(heartbeat) && bus.sees(126993, 40));
    REQUIRE(!bus.find(126993, 41));
}

// The device with the lower name keeps the address.
void same_address() {
    Bus bus;
    n2k::Node& low = bus.add(40, 7);
    n2k::Node& high = bus.add(40, 8);
    REQUIRE(bus.wait([&] { return low.address() != n2k::NoAddress && high.address() != n2k::NoAddress; }));
    REQUIRE(low.address() == 40 && high.address() == 41);

    // One comes later, and wants the address of another.
    n2k::Node& lowest = bus.add(40, 1);
    REQUIRE(bus.wait([&] { return lowest.address() == 40 && low.address() != 40 && low.address() != n2k::NoAddress &&
                                  high.address() != n2k::NoAddress && high.address() != low.address(); }));
}

// A configuration tool gives the device another address, in a message that is
// too long for a frame and not a fast packet.
void commanded_address() {
    Bus bus;
    n2k::Node& node = bus.add(40, 7);
    REQUIRE(bus.wait([&] { return node.address() == 40; }));
    const std::vector<uint8_t> name = bus.find(60928, 40)->data;
    auto give = [&](uint8_t format, std::vector<uint8_t> data) {
        n2k::CanFrame frame;
        frame.id = 7u << 26 | static_cast<uint32_t>(format) << 16 | 255u << 8 | 30;
        frame.size = 8;
        for (size_t i = 0; i < 8; ++i) frame.data[i] = i < data.size() ? data[i] : 0xff;
        node.receive(frame);
    };
    give(0xEC, {32, 9, 0, 2, 0xff, 0xD8, 0xFE, 0});
    give(0xEB, {1, name[0], name[1], name[2], name[3], name[4], name[5], name[6]});
    give(0xEB, {2, name[7], 77});
    REQUIRE(bus.wait([&] { return node.address() == 77; }));
}

void bus_stops() {
    Bus bus;
    n2k::Node& node = bus.add(40, 7);
    REQUIRE(bus.wait([&] { return node.address() == 40; }));
    bus.works = false;
    int accepted = 0;
    while (accepted < 1000 && node.send(battery(accepted))) ++accepted;
    REQUIRE(accepted > 20 && accepted < 64);
    tN2kMsg fix;
    SetN2kGNSS(fix, 1, 20000, 43200, 60.125, 24.5, 12.5, N2kGNSSt_GPS, N2kGNSSm_GNSSfix, 9, 0.8);
    REQUIRE(!node.send(fix));

    // All come later, and in order.
    bus.works = true;
    bus.seen.clear();
    REQUIRE(bus.wait([&] { return bus.seen.size() >= static_cast<size_t>(accepted); }));
    for (int i = 0; i < accepted; ++i)
        REQUIRE(bus.seen[static_cast<size_t>(i)].data == bytes(battery(i)));
    REQUIRE(node.send(fix) && bus.sees(129029, 40));

    // After a new connection nothing old is sent, and the address is claimed.
    bus.works = false;
    REQUIRE(node.send(battery(12)));
    bus.works = true;
    bus.seen.clear();
    node.restart();
    REQUIRE(node.address() == n2k::NoAddress && !node.send(battery(13)));
    REQUIRE(bus.wait([&] { return node.address() == 40; }));
    REQUIRE(bus.find(60928, 40) && !bus.find(127508, 40));

    // Nor after a bus that took nothing for long.
    bus.works = false;
    REQUIRE(node.send(battery(12)));
    REQUIRE(!bus.wait([&] { return node.address() == n2k::NoAddress; }, 500));
    REQUIRE(bus.wait([&] { return node.address() == n2k::NoAddress; }));
    REQUIRE(!bus.wait([&] { return node.address() != n2k::NoAddress || node.send(battery(13)); }, 2500));
    bus.works = true;
    bus.seen.clear();
    REQUIRE(bus.wait([&] { return bus.find(60928, 40) != nullptr; }));
    REQUIRE(node.address() == n2k::NoAddress);
    REQUIRE(bus.wait([&] { return node.address() == 40; }));
    REQUIRE(!bus.find(127508, 40) && node.send(battery(14)) && bus.sees(127508, 40));
}

void wait_ms(int milliseconds) { std::this_thread::sleep_for(std::chrono::milliseconds(milliseconds)); }

// A claim counts from the time that it is on the bus.
void claim_waits() {
    Bus bus;
    bus.works = false;
    n2k::Node& node = bus.add(40, 7);
    REQUIRE(!bus.wait([&] { return node.address() != n2k::NoAddress || node.send(battery(12)); }, 800));
    bus.works = true;
    REQUIRE(bus.sees(60928, 40));
    REQUIRE(!bus.wait([&] { return node.address() != n2k::NoAddress || node.send(battery(12)); }, 200));
    REQUIRE(bus.wait([&] { return node.address() == 40; }));
    REQUIRE(!bus.find(127508, 40));
}

// What waits with an address that another device took is not sent.
void address_lost_while_waiting() {
    Bus bus;
    n2k::Node& node = bus.add(40, 7);
    REQUIRE(bus.wait([&] { return node.address() == 40; }));
    bus.works = false;
    REQUIRE(node.send(battery(12)));
    n2k::CanFrame claim; // all zero, the lowest name
    claim.id = 6u << 26 | 60928u << 8 | 255u << 8 | 40;
    claim.size = 8;
    node.receive(claim);
    REQUIRE(node.address() == n2k::NoAddress);
    bus.works = true;
    bus.seen.clear();
    REQUIRE(bus.wait([&] { return node.address() == 41; }));
    REQUIRE(bus.find(60928, 41) && !bus.find(127508, 40) && !bus.find(127508, 41));
}

// Old messages are not sent either if the bus works again just before the
// next call, whichever that is.
void bus_returns_late() {
    for (int call = 0; call < 3; ++call) {
        Bus bus;
        n2k::Node& node = bus.add(40, 7);
        REQUIRE(bus.wait([&] { return node.address() == 40; }));
        bus.works = false;
        REQUIRE(node.send(battery(12)));
        wait_ms(1100);
        bus.works = true;
        bus.seen.clear();
        n2k::CanFrame claim;
        claim.id = 6u << 26 | 60928u << 8 | 255u << 8 | 30;
        claim.size = 8;
        if (call == 0) node.poll();
        if (call == 1) node.receive(claim);
        if (call == 2) REQUIRE(!node.send(battery(13)));
        REQUIRE(bus.wait([&] { return node.address() == 40; }));
        REQUIRE(bus.find(60928, 40) && !bus.find(127508, 40));
    }
}

void invalid_input() {
    Bus bus;
    n2k::Node& node = bus.add(255, 0xffffffff);
    REQUIRE(bus.wait([&] { return node.address() == n2k::NodeConfig().address; }));
    const size_t taken = bus.taken;
    tN2kMsg message;
    REQUIRE(!node.send(message)); // no PGN
    message = battery(12);
    message.DataLen = -1;
    REQUIRE(!node.send(message));
    message.DataLen = tN2kMsg::MaxDataLen + 1;
    REQUIRE(!node.send(message));
    message = battery(12);
    message.PGN = 59905; // addressed PGNs end with 00
    REQUIRE(!node.send(message));
    n2k::CanFrame frame;
    frame.id = 6u << 26 | 59904u << 8 | 110u << 8 | 30;
    frame.size = 9;
    node.receive(frame);
    for (uint8_t size = 0; size <= 8; ++size) {
        frame.size = size;
        for (uint32_t format = 0xE8; format <= 0xEF; ++format) {
            frame.id = 6u << 26 | (format & 1) << 24 | format << 16 | 110u << 8 | 30;
            for (uint8_t& byte : frame.data) byte = static_cast<uint8_t>(byte * 31 + size + format);
            node.receive(frame);
        }
    }
    // No device on the bus may make it send without an end.
    REQUIRE(bus.taken < taken + 200);
    // An addressed message needs its destination, 110 here, to be right.
    bus.seen.clear();
    frame = n2k::CanFrame();
    frame.id = 6u << 26 | 59904u << 8 | 111u << 8 | 30;
    frame.size = 3;
    frame.data[0] = 0x14;
    frame.data[1] = 0xF0;
    frame.data[2] = 0x01;
    node.receive(frame);
    bus.deliver();
    REQUIRE(!bus.find(126996, node.address()));
}
} // namespace

int main() {
    claims_an_address();
    two_devices();
    same_address();
    commanded_address();
    bus_stops();
    claim_waits();
    address_lost_while_waiting();
    bus_returns_late();
    invalid_input();
    std::printf("NMEA 2000 node tests passed\n");
    return 0;
}
