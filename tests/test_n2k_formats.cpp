// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// Gateway formats and CAN frames to complete NMEA 2000 messages.

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include <n2k/receiver.hpp>

#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1); } } while (0)

using Bytes = std::vector<uint8_t>;

struct Received {
    uint32_t pgn;
    uint8_t source;
    Bytes data;
    bool operator==(const Received& other) const { return pgn == other.pgn && source == other.source && data == other.data; }
};

namespace {
auto into(std::vector<Received>& list) {
    return [&list](const n2k::Message& m) { list.push_back({m.pgn, m.source, Bytes(m.data, m.data + m.size)}); };
}

Bytes counting(size_t size, uint8_t first = 0) {
    Bytes data(size);
    for (size_t i = 0; i < size; ++i) data[i] = static_cast<uint8_t>(first + i);
    return data;
}

uint32_t can_id(uint32_t pgn, uint8_t source, uint8_t priority = 3) { return uint32_t{priority} << 26 | pgn << 8 | source; }

std::vector<n2k::CanFrame> fast_packet(const Received& m, uint8_t sequence = 0) {
    std::vector<n2k::CanFrame> frames;
    for (size_t at = 0, number = 0; at < m.data.size() || !number; ++number) {
        n2k::CanFrame frame;
        frame.id = can_id(m.pgn, m.source);
        frame.data[frame.size++] = static_cast<uint8_t>(sequence << 5 | number);
        if (!number) frame.data[frame.size++] = static_cast<uint8_t>(m.data.size());
        while (frame.size < 8) frame.data[frame.size++] = at < m.data.size() ? m.data[at++] : 0xff;
        frames.push_back(frame);
    }
    return frames;
}

std::string yd_line(const n2k::CanFrame& frame, const char* end = "\r\n", char direction = 'R') {
    char text[80];
    int n = std::snprintf(text, sizeof(text), "17:33:21.107 %c %08X", direction, static_cast<unsigned>(frame.id));
    for (uint8_t i = 0; i < frame.size; ++i) n += std::snprintf(text + n, sizeof(text) - static_cast<size_t>(n), " %02X", frame.data[i]);
    return std::string(text) + end;
}

std::string ascii_line(const Received& m, const char* end = "\r\n") {
    char text[40];
    std::snprintf(text, sizeof(text), "A173321.107 %02XFF7 %05X ", m.source, static_cast<unsigned>(m.pgn));
    std::string line = text;
    for (uint8_t byte : m.data) {
        std::snprintf(text, sizeof(text), "%02X", byte);
        line += text;
    }
    return line + end;
}

std::string ikonvert_line(const Received& m, bool padded = false) {
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string line = "!PDGY," + std::to_string(m.pgn) + ",3," + std::to_string(m.source) + ",255,483.236,";
    for (size_t i = 0; i < m.data.size(); i += 3) {
        uint32_t bits = 0;
        for (size_t j = 0; j < 3; ++j) bits = bits << 8 | (i + j < m.data.size() ? m.data[i + j] : 0);
        for (size_t j = 0; j < 4; ++j) {
            if (i + j <= m.data.size()) line += digits[bits >> (18 - 6 * j) & 63];
            else if (padded) line += '=';
        }
    }
    return line + "\r\n";
}

void close_frame(Bytes& content) {
    uint8_t sum = 0;
    for (uint8_t byte : content) sum = static_cast<uint8_t>(sum + byte);
    content.push_back(static_cast<uint8_t>(-sum));
    Bytes out{0x10, 0x02};
    for (uint8_t byte : content) {
        out.push_back(byte);
        if (byte == 0x10) out.push_back(byte);
    }
    out.insert(out.end(), {0x10, 0x03});
    content = out;
}

Bytes actisense_93(const Received& m) {
    Bytes out{0x93, static_cast<uint8_t>(11 + m.data.size()), 3, static_cast<uint8_t>(m.pgn), static_cast<uint8_t>(m.pgn >> 8),
              static_cast<uint8_t>(m.pgn >> 16), 0xff, m.source, 1, 2, 3, 4, static_cast<uint8_t>(m.data.size())};
    out.insert(out.end(), m.data.begin(), m.data.end());
    close_frame(out);
    return out;
}

Bytes actisense_d0(const Received& m) {
    const size_t size = 13 + m.data.size();
    const uint32_t id = can_id(m.pgn, m.source);
    Bytes out{0xd0, static_cast<uint8_t>(size), static_cast<uint8_t>(size >> 8), 0xff};
    for (int i = 0; i < 4; ++i) out.push_back(static_cast<uint8_t>(id >> 8 * i));
    out.insert(out.end(), {1, 2, 3, 4, 0});
    out.insert(out.end(), m.data.begin(), m.data.end());
    close_frame(out);
    return out;
}

void append(Bytes& all, const std::string& text) { all.insert(all.end(), text.begin(), text.end()); }
void append(Bytes& all, const Bytes& more) { all.insert(all.end(), more.begin(), more.end()); }

const Received Position{129025, 20, counting(8, 0x0c)}; // has a 0x10
const Received Fix{129029, 21, counting(43)};
const Received Longest{126720, 16, counting(n2k::MaxMessageSize)}; // proprietary, source 0x10

// The same stream in pieces that are cut at every place.
void every_split(n2k::Format format, const Bytes& stream, const std::vector<Received>& expected) {
    for (size_t cut = 0; cut <= stream.size(); ++cut) {
        std::vector<Received> got;
        n2k::Receiver receiver(format);
        receiver.bytes(stream.data(), cut, into(got));
        receiver.bytes(stream.data() + cut, stream.size() - cut, into(got));
        REQUIRE(got == expected);
        REQUIRE(receiver.counters().errors == 0 && receiver.counters().messages == expected.size());
    }
    std::vector<Received> got;
    n2k::Receiver receiver(format);
    for (uint8_t byte : stream) receiver.bytes(&byte, 1, into(got));
    REQUIRE(got == expected);
}

void frames() {
    std::vector<Received> got;
    n2k::Receiver receiver(n2k::Format::Can);
    auto feed = [&](const n2k::CanFrame& frame) { receiver.frame(frame, into(got)); };
    auto take = [&] { auto out = got; got.clear(); return out; };

    // The very first frame counts already. A short one keeps its size.
    feed({can_id(129025, 20), 8, {0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13}});
    REQUIRE(take() == std::vector<Received>{Position});
    feed({can_id(127251, 9), 5, {1, 2, 3, 4, 5}});
    REQUIRE((take() == std::vector<Received>{{127251, 9, {1, 2, 3, 4, 5}}}));
    // An address claim goes to all devices: its PGN does not include that.
    feed({0x18eeff23, 8, {1, 2, 3, 4, 5, 6, 7, 8}});
    REQUIRE((take() == std::vector<Received>{{60928, 0x23, {1, 2, 3, 4, 5, 6, 7, 8}}}));

    // Two devices and two PGNs at the same time.
    const Received other{129029, 99, counting(43, 100)}, engine{127489, 21, counting(26, 50)};
    const auto a = fast_packet(Fix, 1), b = fast_packet(other, 2), c = fast_packet(engine, 3);
    for (size_t i = 0; i < a.size(); ++i) {
        feed(a[i]);
        feed(b[i]);
        if (i < c.size()) feed(c[i]);
    }
    REQUIRE((take() == std::vector<Received>{engine, Fix, other}));

    // A lost, repeated or swapped frame costs that message, not the next one.
    for (size_t lost = 0; lost < a.size(); ++lost) {
        for (size_t i = 0; i < a.size(); ++i) if (i != lost) feed(a[i]);
        REQUIRE(take().empty());
        for (size_t i = 0; i < a.size(); ++i) feed(a[i == lost ? (i + 1) % a.size() : i == (lost + 1) % a.size() ? lost : i]);
        take();
        for (const auto& frame : fast_packet(Fix, 2)) feed(frame);
        REQUIRE(take() == std::vector<Received>{Fix});
    }
    for (const auto& frame : fast_packet(Longest)) feed(frame);
    REQUIRE(take() == std::vector<Received>{Longest});

    // Every message longer than a frame that the decoder knows is put together.
    for (uint32_t pgn : {127489u, 127497u, 127503u, 127504u, 127506u, 127507u, 127509u, 127510u, 127511u, 127513u, 128275u,
                         129029u, 129038u, 129039u, 129040u, 129041u, 129284u, 129540u, 129793u, 129794u, 129798u, 129801u,
                         129802u, 129809u, 129810u, 130577u}) {
        const Received message{pgn, 1, counting(20)};
        for (const auto& frame : fast_packet(message)) feed(frame);
        REQUIRE(take() == std::vector<Received>{message});
    }
    for (uint32_t pgn : {126992u, 127245u, 127250u, 127251u, 127252u, 127257u, 127258u, 127488u, 127493u, 127501u, 127505u, 127508u,
                         127751u, 128259u, 128267u, 129025u, 129026u, 129283u, 129291u, 129539u, 130306u, 130310u, 130311u,
                         130312u, 130313u, 130314u, 130316u, 130576u}) {
        feed({can_id(pgn, 1), 8, {0, 1, 2, 3, 4, 5, 6, 7}});
        REQUIRE((take() == std::vector<Received>{{pgn, 1, counting(8)}}));
    }

    // More unfinished messages than there is room for do not stop the bus.
    for (int source = 0; source < 200; ++source) feed(fast_packet({129029, static_cast<uint8_t>(source), counting(43)})[0]);
    feed({can_id(129025, 20), 9, {}});
    take();
}

void actisense() {
    Bytes stream;
    std::vector<Received> expected;
    for (const auto& message : {Position, Longest, Fix}) {
        append(stream, actisense_93(message));
        append(stream, actisense_d0(message));
        append(stream, Bytes{0x10, 0x02, 0xa0, 0x03, 0x11, 0x02, 0x00, 0x4a, 0x10, 0x03}); // an answer of the gateway itself
        expected.insert(expected.end(), {message, message});
    }
    every_split(n2k::Format::Actisense, stream, expected);

    std::vector<Received> got;
    n2k::Receiver receiver(n2k::Format::Actisense);
    auto feed = [&](const Bytes& bytes) { receiver.bytes(bytes.data(), bytes.size(), into(got)); };
    // Starts in the middle, is cut off, has a wrong byte, and is too long.
    const Bytes good = actisense_93(Position);
    feed(Bytes(good.begin() + 9, good.end()));
    feed(good);
    feed(Bytes(good.begin(), good.end() - 6));
    feed(good);
    REQUIRE(got == (std::vector<Received>{Position, Position}) && receiver.counters().errors == 1);
    for (size_t i = 2; i < good.size() - 2; ++i) {
        Bytes bad = good;
        bad[i] ^= 0x41;
        feed(bad);
    }
    REQUIRE(got.size() == 2);
    feed(actisense_d0({129029, 1, counting(1500)}));
    feed(actisense_93(Fix));
    REQUIRE(got.size() == 3 && got.back() == Fix);
    // A length field that does not match the data.
    for (int error : {-1, 1}) {
        Bytes frame{0x93, 19, 3, 0x01, 0xf8, 0x01, 0xff, 20, 0, 0, 0, 0, static_cast<uint8_t>(8 + error)};
        append(frame, counting(8));
        close_frame(frame);
        feed(frame);
    }
    REQUIRE(got.size() == 4 && got.back().data.size() == 7); // shorter data is fine, longer is not
}

void text() {
    Bytes stream;
    std::vector<Received> expected;
    for (const auto& message : {Position, Longest, Fix}) {
        append(stream, ascii_line(message));
        expected.push_back(message);
    }
    every_split(n2k::Format::N2kAscii, stream, expected);

    stream.clear();
    append(stream, yd_line({can_id(129025, 20), 8, {0x0c, 0x0d, 0x0e, 0x0f, 0x10, 0x11, 0x12, 0x13}}, "\n", 'T'));
    for (const auto& frame : fast_packet(Fix)) append(stream, yd_line(frame));
    every_split(n2k::Format::YdRaw, stream, {Position, Fix});

    // A datagram need not end with a line break, and does not continue the last.
    std::vector<Received> got;
    n2k::Receiver ascii(n2k::Format::N2kAscii);
    auto datagram = [&](const std::string& part) {
        ascii.datagram(reinterpret_cast<const uint8_t*>(part.data()), part.size(), into(got));
    };
    datagram(ascii_line(Position) + ascii_line(Fix, ""));
    REQUIRE((got == std::vector<Received>{Position, Fix}));
    datagram(ascii_line(Position).substr(0, 20));
    datagram(ascii_line(Position, ""));
    REQUIRE(got.size() == 3 && ascii.counters().errors == 1);

    const char* bad_ascii[] = {
        "A173321.107 23FF7 1F513 012F307", "A173321.107 23FF7 1F513 012F3G", "B173321.107 23FF7 1F513 01", "A173321.107 23FF7 1F513",
        "A 23FF7 1F513 01", "A173321.107 23F 1F513 01", "A173321.107 23FF7 FFFFF 01", "A173321.107 23FF7 1F513 01 02", "A", " "};
    const char* bad_yd[] = {
        "17:33:21.107 R 19F51323 01 2", "17:33:21.107 X 19F51323 01", "17:33:21.107 R 19F5132 01", "17:33:21.107 R 39F51323 01",
        "17:33:21.107 R 19F51323 01 02 03 04 05 06 07 08 09", "17:33:21.107 R 19F51323 0102", "17:33:21.107", "$PCDIN,01F119,0,0F,2A*59"};
    auto rejects = [&](n2k::Format format, const char* line) {
        std::vector<Received> none;
        n2k::Receiver receiver(format);
        const std::string whole = std::string(line) + "\n";
        receiver.bytes(reinterpret_cast<const uint8_t*>(whole.data()), whole.size(), into(none));
        if (!none.empty() || receiver.counters().errors != 1) std::fprintf(stderr, "accepted: %s\n", line);
        REQUIRE(none.empty() && receiver.counters().errors == 1);
    };
    for (const char* line : bad_ascii) rejects(n2k::Format::N2kAscii, line);
    for (const char* line : bad_yd) rejects(n2k::Format::YdRaw, line);

    // A line without end is dropped once, and the next one is read.
    got.clear();
    const std::string endless(5000, '1');
    ascii.bytes(reinterpret_cast<const uint8_t*>(endless.data()), endless.size(), into(got));
    const std::string next = "\n" + ascii_line(Fix);
    const auto errors = ascii.counters().errors;
    ascii.bytes(reinterpret_cast<const uint8_t*>(next.data()), next.size(), into(got));
    REQUIRE(got == std::vector<Received>{Fix} && ascii.counters().errors == errors + 1);
}

void ikonvert() {
    Bytes stream;
    std::vector<Received> expected;
    append(stream, "$PDGY,TEXT,Digital_Yacht_iKonvert_v2.22_#AB-181018-12345_Mode:15\r\n");
    for (size_t size : {size_t{1}, size_t{2}, size_t{3}, size_t{8}, size_t{43}, n2k::MaxMessageSize}) {
        for (bool padded : {false, true}) {
            expected.push_back({129029, 21, counting(size, 190)});
            append(stream, ikonvert_line(expected.back(), padded));
            append(stream, "$PDGY,000000,29,12,7,12345678,12,31\r\n");
        }
    }
    every_split(n2k::Format::Ikonvert, stream, expected);

    std::vector<Received> got;
    n2k::Receiver receiver(n2k::Format::Ikonvert);
    auto feed = [&](const std::string& line) {
        receiver.bytes(reinterpret_cast<const uint8_t*>(line.data()), line.size(), into(got));
    };
    // A heading and a position, as another decoder reads them.
    feed("!PDGY,127250,2,9,255,0.563,//ICfwAA/P8=\n!PDGY,129025,2,1,255,1.5,Q+NdDMSKMME\n");
    REQUIRE((got == std::vector<Received>{{127250, 9, {0xff, 0xf2, 0x02, 0x7f, 0x00, 0x00, 0xfc, 0xff}},
                                         {129025, 1, {0x43, 0xe3, 0x5d, 0x0c, 0xc4, 0x8a, 0x30, 0xc1}}}));

    // The gateway tells that it is off the bus, and is asked about it once.
    feed("$PDGY,000000,29,12,7,12345678,12,31\r\n");
    REQUIRE(!receiver.take_off_bus());
    feed("$PDGY,000000,,,,,,,\r\n");
    REQUIRE(receiver.take_off_bus() && !receiver.take_off_bus());
    feed("$PDGY,000000,,,,,,,\r\n");
    receiver.reset();
    REQUIRE(!receiver.take_off_bus() && receiver.counters().errors == 0);

    got.clear();
    uint32_t errors = 0;
    for (const char* line : {"!PDGY,126992,3,2,255,0.563", "!PDGY,126992,255,AAAA", "!PDGY,262144,3,2,255,0.563,AAAA", "!PDGY,126992,8,2,255,0.563,AAAA",
                             "!PDGY,126992,3,256,255,0.563,AAAA", "!PDGY,126992,3,2,256,0.563,AAAA", "!PDGY,,3,2,255,0.563,AAAA",
                             "!PDGY,126992,3,2,255,0.563,AAAAA", "!PDGY,126992,3,2,255,0.563,AA-A", "!PDGY,126992,3,2,255,0.563,A===",
                             "!PDGY,126992,3,2,255,0.563,=", "!PDGY,126992,3,2,255,0.563,====", "!PDGY,126992,3,2,255,0.563,AA=",
                             "!PDGY,126992,3,2,255,0.563,AAAA,AAAA", "!PDGX,126992,3,2,255,0.563,AAAA", "PDGY", "$"}) {
        feed(std::string(line) + "\r\n");
        if (receiver.counters().errors != ++errors) std::fprintf(stderr, "accepted: %s\n", line);
        REQUIRE(got.empty() && receiver.counters().errors == errors);
    }
    feed(ikonvert_line({126720, 1, counting(n2k::MaxMessageSize + 1)}));
    REQUIRE(got.empty() && receiver.counters().errors == errors + 1);
}

void in_nmea0183() {
    uint8_t buffer[n2k::MaxMessageSize];
    n2k::Message message;
    auto pcdin = [&](const std::string& text) { return n2k::parse_pcdin(text.data(), text.size(), buffer, message); };
    REQUIRE(pcdin("$PCDIN,01F119,00000000,0F,2AAF00D1067414FF"));
    REQUIRE(message.pgn == 127257 && message.source == 15 && Bytes(message.data, message.data + message.size) == (Bytes{0x2a, 0xaf, 0, 0xd1, 6, 0x74, 0x14, 0xff}));
    REQUIRE(pcdin("$PCDIN,01F805,000C72EA,09," + std::string(2 * n2k::MaxMessageSize, 'a')));
    REQUIRE(message.size == n2k::MaxMessageSize && message.data[n2k::MaxMessageSize - 1] == 0xaa);
    for (const std::string& text : {std::string("$PCDIN,01F119,00000000,0F"), std::string("$PCDIN,01F119,00000000,0F,2"), std::string("$PCDIN,01F119,00000000,0F,2G"),
                                    std::string("$PCDIN,F119,00000000,0F,2A"), std::string("$PCDIN,04F119,00000000,0F,2A"), std::string("$PCDIN,01F119,00000000,F,2A"),
                                    std::string("$PCDIN,01F119,00000000,0F,2A,2A"), std::string("$PCDIN"), std::string("$PCDIN,,,,"),
                                    "$PCDIN,01F805,000C72EA,09," + std::string(2 * n2k::MaxMessageSize + 2, 'a')})
        REQUIRE(!pcdin(text));

    n2k::CanFrame frame;
    bool to_bus = true;
    auto mxpgn = [&](const std::string& text) { return n2k::parse_mxpgn(text.data(), text.size(), frame, to_bus); };
    // 20.7479619 N, 105.3783356 W
    REQUIRE(mxpgn("$MXPGN,01F801,2801,C1308AC40C5DE343") && !to_bus);
    REQUIRE(frame.id == can_id(129025, 1, 2) && frame.size == 8);
    REQUIRE(Bytes(frame.data, frame.data + 8) == (Bytes{0x43, 0xe3, 0x5d, 0x0c, 0xc4, 0x8a, 0x30, 0xc1}));
    REQUIRE(mxpgn("$MXPGN,01F113,63FE,030201") && !to_bus && frame.id == can_id(127251, 254, 6) && frame.size == 3 && frame.data[0] == 1);
    REQUIRE(mxpgn("$MXPGN,01F113,B301,030201") && to_bus);
    for (const char* text : {"$MXPGN,01F801,2801,C1308AC40C5DE3", "$MXPGN,01F801,2901,C1308AC40C5DE34343", "$MXPGN,01F801,2801", "$MXPGN,01F801,281,C1308AC40C5DE343",
                             "$MXPGN,1F801,2801,C1308AC40C5DE343", "$MXPGN,FFF801,2801,C1308AC40C5DE343", "$MXPGN,01F801,2801,C1308AC40C5DE34X", "$MXPGN"})
        REQUIRE(!mxpgn(text));
}

void noise() {
    std::mt19937 random(1);
    for (auto format : {n2k::Format::Actisense, n2k::Format::YdRaw, n2k::Format::N2kAscii, n2k::Format::Ikonvert}) {
        n2k::Receiver receiver(format);
        Bytes valid;
        if (format == n2k::Format::Actisense) valid = actisense_93(Fix);
        else if (format == n2k::Format::N2kAscii) append(valid, ascii_line(Fix));
        else if (format == n2k::Format::Ikonvert) append(valid, ikonvert_line(Fix, true));
        else for (const auto& frame : fast_packet(Fix)) append(valid, yd_line(frame));
        size_t bytes = 0;
        for (int i = 0; i < 20000; ++i) {
            Bytes data = valid;
            for (unsigned changes = random() % 4; changes; --changes) data[random() % data.size()] = static_cast<uint8_t>(random());
            data.resize(random() % (data.size() + 1));
            receiver.bytes(data.data(), data.size(), [&](const n2k::Message& m) {
                for (size_t j = 0; j < m.size; ++j) bytes += m.data[j];
                REQUIRE(m.size <= n2k::MaxMessageSize);
            });
        }
        REQUIRE(bytes > 0);
    }
}

// The rest of a message after a reconnect does not belong to the one that was
// interrupted. Datagrams do continue the message of the one before.
void reconnects() {
    const Received next{Fix.pgn, Fix.source, counting(43, 100)};
    const auto before = fast_packet(Fix, 1), after = fast_packet(next, 1);
    for (size_t cut = 1; cut < before.size(); ++cut) {
        std::vector<Received> got;
        n2k::Receiver can(n2k::Format::Can), yd(n2k::Format::YdRaw);
        auto datagram = [&](const n2k::CanFrame& frame) {
            const std::string line = yd_line(frame);
            yd.datagram(reinterpret_cast<const uint8_t*>(line.data()), line.size(), into(got));
        };
        for (size_t i = 0; i < cut; ++i) {
            can.frame(before[i], into(got));
            datagram(before[i]);
        }
        can.reset();
        yd.reset();
        for (size_t i = cut; i < after.size(); ++i) {
            can.frame(after[i], into(got));
            datagram(after[i]);
        }
        REQUIRE(got.empty());
        for (const auto& frame : after) {
            can.frame(frame, into(got));
            datagram(frame);
        }
        REQUIRE((got == std::vector<Received>{next, next}));
    }
}

void set_up() {
    // The command that is sent to an NGT-1 is a correct frame itself.
    uint8_t sum = 0;
    for (size_t i = 2; i < sizeof(n2k::ActisenseReceiveAll) - 2; ++i) sum = static_cast<uint8_t>(sum + n2k::ActisenseReceiveAll[i]);
    REQUIRE(sum == 0);
    REQUIRE(std::string(reinterpret_cast<const char*>(n2k::IkonvertStart), sizeof(n2k::IkonvertStart)) == "$PDGY,N2NET_INIT,ALL\r\n");
}
} // namespace

int main() {
    frames();
    actisense();
    text();
    ikonvert();
    in_nmea0183();
    noise();
    reconnects();
    set_up();
    std::puts("NMEA 2000 format tests passed");
    return 0;
}
