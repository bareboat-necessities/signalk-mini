// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

// What NMEA 2000 gateways send over serial and network links.

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "message.hpp"

namespace n2k {

static constexpr size_t MaxMessageSize = 223; // of a fast-packet message

// Splits the 29-bit CAN identifier. The low byte of a PGN that is addressed to
// one device holds the address, which is not part of the PGN.
inline uint32_t pgn_of_can_id(uint32_t id) {
    const uint32_t pgn = (id >> 8) & 0x3ffff;
    return ((pgn >> 8) & 0xff) < 240 ? pgn & 0x3ff00 : pgn;
}
inline uint8_t source_of_can_id(uint32_t id) { return static_cast<uint8_t>(id); }

// Actisense binary: DLE STX, command, length, payload, checksum, DLE ETX, with
// every DLE in between doubled. NGT-1 and NGX-1 send received messages with
// command 0x93, W2K-1 and NGX-1 with 0xd0, whose length has two bytes.
class ActisenseReader {
public:
    // Calls on_message(const Message&) for each message. Returns how many
    // frames were damaged or too long.
    template<typename F>
    size_t feed(const uint8_t* bytes, size_t count, F&& on_message) {
        size_t errors = 0;
        for (size_t i = 0; i < count; ++i) {
            const uint8_t c = bytes[i];
            if (escape_) {
                escape_ = false;
                if (c == Stx) {
                    if (inside_ && size_) ++errors; // the previous frame has no end
                    inside_ = true;
                    size_ = 0;
                } else if (c == Etx) {
                    if (inside_ && !finish(on_message)) ++errors;
                    inside_ = false;
                } else if (inside_) {
                    if (c != Dle) add(Dle); // not doubled; the checksum decides
                    add(c);
                }
            } else if (c == Dle) {
                escape_ = true;
            } else if (inside_) {
                add(c);
            }
        }
        return errors;
    }

    void reset() {
        inside_ = escape_ = false;
        size_ = 0;
    }

private:
    static constexpr uint8_t Stx = 0x02, Etx = 0x03, Dle = 0x10;
    static constexpr size_t Capacity = 3 + 10 + MaxMessageSize + 1;

    void add(uint8_t c) {
        if (size_ < Capacity) buffer_[size_] = c;
        if (size_ <= Capacity) ++size_;
    }

    // False if the frame is damaged. Other commands are fine, but not for us.
    template<typename F>
    bool finish(F& on_message) const {
        if (size_ < 3 || size_ > Capacity) return false;
        uint8_t sum = 0;
        for (size_t i = 0; i < size_; ++i) sum = static_cast<uint8_t>(sum + buffer_[i]);
        if (sum != 0) return false;
        Message message;
        if (buffer_[0] == 0x93) {
            // priority, PGN (3), destination, source, time (4), length, data
            if (size_ != buffer_[1] + size_t{3} || size_ < 14 || buffer_[12] > size_ - 14) return false;
            message.pgn = buffer_[3] | static_cast<uint32_t>(buffer_[4]) << 8 | static_cast<uint32_t>(buffer_[5]) << 16;
            message.source = buffer_[7];
            message.data = buffer_ + 13;
            message.size = buffer_[12];
        } else if (buffer_[0] == 0xd0) {
            // destination, CAN identifier (4), time (4), control, data. The
            // length counts everything but the checksum.
            if (size_ < 14 || size_ != (buffer_[1] | static_cast<size_t>(buffer_[2]) << 8) + 1) return false;
            const uint32_t id = buffer_[4] | static_cast<uint32_t>(buffer_[5]) << 8 |
                                static_cast<uint32_t>(buffer_[6]) << 16 | static_cast<uint32_t>(buffer_[7]) << 24;
            message.pgn = pgn_of_can_id(id);
            message.source = source_of_can_id(id);
            message.data = buffer_ + 13;
            message.size = size_ - 14;
        } else {
            return true;
        }
        on_message(static_cast<const Message&>(message));
        return true;
    }

    uint8_t buffer_[Capacity]{};
    size_t size_ = 0;
    bool inside_ = false, escape_ = false;
};

// An NGT-1 and NGX-1 pass only some messages on until they get this command,
// "receive all". It configures the gateway; nothing goes to the bus.
inline const uint8_t ActisenseReceiveAll[] = {0x10, 0x02, 0xa1, 0x03, 0x11, 0x02, 0x00, 0x49, 0x10, 0x03};
// Switches a Yacht Devices YDNU-02 to its RAW mode, also without using the bus.
inline const uint8_t YachtDevicesRawMode[] = {'0', '\n'};
// Lets an iKonvert go on the bus, where it takes an address of its own, and
// pass on all messages.
inline const uint8_t IkonvertStart[] = {'$', 'P', 'D', 'G', 'Y', ',', 'N', '2', 'N', 'E', 'T', '_',
                                        'I', 'N', 'I', 'T', ',', 'A', 'L', 'L', '\r', '\n'};

namespace detail {
// Reads space-separated hexadecimal fields from a line.
class HexText {
public:
    HexText(const char* text, size_t size) : at_(text), end_(text + size) {}
    bool done() const { return at_ == end_; }
    bool space() {
        if (done() || *at_ != ' ') return false;
        while (!done() && *at_ == ' ') ++at_;
        return true;
    }
    bool symbol(char& c) {
        if (done()) return false;
        c = *at_++;
        return true;
    }
    // Skips one field, such as a time.
    bool skip() {
        const char* start = at_;
        while (!done() && *at_ != ' ') ++at_;
        return at_ != start;
    }
    // Exactly `digits` digits.
    bool number(unsigned digits, uint32_t& out) {
        uint32_t value = 0;
        for (unsigned i = 0; i < digits; ++i) {
            unsigned digit;
            if (!next(digit)) return false;
            value = value << 4 | digit;
        }
        out = value;
        return true;
    }
    // As many digits as there are, up to `most`.
    bool word(unsigned most, uint32_t& out) {
        uint32_t value = 0;
        unsigned count = 0;
        for (unsigned digit; count < most && next(digit); ++count) value = value << 4 | digit;
        if (!count || (!done() && *at_ != ' ')) return false;
        out = value;
        return true;
    }

private:
    bool next(unsigned& digit) {
        if (done()) return false;
        const char c = *at_;
        if (c >= '0' && c <= '9') digit = static_cast<unsigned>(c - '0');
        else if (c >= 'A' && c <= 'F') digit = static_cast<unsigned>(c - 'A' + 10);
        else if (c >= 'a' && c <= 'f') digit = static_cast<unsigned>(c - 'a' + 10);
        else return false;
        ++at_;
        return true;
    }
    const char* at_;
    const char* end_;
};
} // namespace detail

// Yacht Devices RAW: "17:33:21.107 R 19F51323 01 2F 30 70", one CAN frame. The
// letter is R for a frame from the bus and T for one that the gateway sent.
// Frame is a CanFrame, which needs the library, so this stays independent.
template<typename Frame>
inline bool parse_yd_raw(const char* line, size_t size, Frame& out) {
    detail::HexText text(line, size);
    char direction = 0;
    uint32_t id = 0;
    if (!text.skip() || !text.space() || !text.symbol(direction) || (direction != 'R' && direction != 'T') ||
        !text.space() || !text.number(8, id) || id > 0x1fffffff)
        return false;
    Frame frame;
    frame.id = id;
    while (!text.done()) {
        uint32_t value;
        if (!text.space()) return false;
        if (text.done()) break;
        if (frame.size == 8 || !text.number(2, value)) return false;
        frame.data[frame.size++] = static_cast<uint8_t>(value);
    }
    out = frame;
    return true;
}

// Actisense N2K ASCII: "A173321.107 23FF7 1F513 012F3070002F30709F", a complete
// message: time, source, destination and priority, PGN, data. The data is
// written to `buffer`, which the message refers to.
inline bool parse_n2k_ascii(const char* line, size_t size, uint8_t (&buffer)[MaxMessageSize], Message& out) {
    detail::HexText text(line, size);
    char start = 0;
    uint32_t addresses = 0, pgn = 0;
    if (!text.symbol(start) || start != 'A' || !text.skip() || !text.space() || !text.number(5, addresses) ||
        !text.space() || !text.word(5, pgn) || pgn > 0x3ffff || !text.space())
        return false;
    size_t count = 0;
    while (!text.done() && !text.space()) {
        uint32_t value;
        if (count == MaxMessageSize || !text.number(2, value)) return false;
        buffer[count++] = static_cast<uint8_t>(value);
    }
    if (!text.done()) return false;
    out = Message{};
    out.pgn = pgn;
    out.source = static_cast<uint8_t>(addresses >> 12);
    out.data = buffer;
    out.size = count;
    return true;
}

namespace detail {
// Reads comma-separated fields from a line.
class CommaText {
public:
    CommaText(const char* text, size_t size) : at_(text), end_(text + size) {}
    // False after the last field.
    bool next(const char*& text, size_t& size) {
        if (!at_) return false;
        text = at_;
        while (at_ != end_ && *at_ != ',') ++at_;
        size = static_cast<size_t>(at_ - text);
        at_ = at_ == end_ ? nullptr : at_ + 1;
        return true;
    }
    bool is(const char* expected) {
        const char* text;
        size_t size;
        return next(text, size) && size == strlen(expected) && memcmp(text, expected, size) == 0;
    }
    bool decimal(uint32_t most, uint32_t& out) {
        const char* text;
        size_t size;
        if (!next(text, size) || !size) return false;
        uint32_t value = 0;
        for (size_t i = 0; i < size; ++i) {
            if (text[i] < '0' || text[i] > '9') return false;
            value = value * 10 + static_cast<uint32_t>(text[i] - '0');
            if (value > most) return false;
        }
        out = value;
        return true;
    }
    bool hex(unsigned digits, uint32_t& out) {
        const char* text;
        size_t size;
        return next(text, size) && size == digits && HexText(text, size).number(digits, out);
    }
    // The last field: pairs of digits.
    bool hex_data(uint8_t* data, size_t capacity, size_t& count) {
        const char* text;
        size_t size;
        if (!next(text, size) || at_ || size % 2 || size / 2 > capacity) return false;
        HexText digits(text, size);
        for (count = 0; count < size / 2; ++count) {
            uint32_t value;
            if (!digits.number(2, value)) return false;
            data[count] = static_cast<uint8_t>(value);
        }
        return true;
    }
    // The last field: base64, with or without the padding at its end.
    bool base64_data(uint8_t* data, size_t capacity, size_t& count) {
        const char* text;
        size_t size;
        if (!next(text, size) || at_) return false;
        if (size && size % 4 == 0 && text[size - 1] == '=' && text[--size - 1] == '=') --size;
        if (size % 4 == 1 || size * 3 / 4 > capacity) return false;
        uint32_t bits = 0;
        count = 0;
        for (size_t i = 0; i < size; ++i) {
            const char c = text[i];
            uint32_t value;
            if (c >= 'A' && c <= 'Z') value = static_cast<uint32_t>(c - 'A');
            else if (c >= 'a' && c <= 'z') value = static_cast<uint32_t>(c - 'a' + 26);
            else if (c >= '0' && c <= '9') value = static_cast<uint32_t>(c - '0' + 52);
            else if (c == '+') value = 62;
            else if (c == '/') value = 63;
            else return false;
            bits = bits << 6 | value;
            if (i % 4) data[count++] = static_cast<uint8_t>(bits >> (6 - 2 * (i % 4)));
        }
        return true;
    }

private:
    const char* at_; // null after the last field
    const char* end_;
};
} // namespace detail

// Digital Yacht iKonvert and NavLink2 in RAW mode: a complete message as
// "!PDGY,129029,3,2,255,483.236,UZ9FfR+b", with PGN, priority, source,
// destination, time and data in base64.
inline bool parse_ikonvert(const char* line, size_t size, uint8_t (&buffer)[MaxMessageSize], Message& out) {
    detail::CommaText text(line, size);
    const char* time;
    size_t time_size;
    uint32_t pgn, priority, source, destination;
    size_t count;
    if (!text.is("!PDGY") || !text.decimal(0x3ffff, pgn) || !text.decimal(7, priority) || !text.decimal(255, source) ||
        !text.decimal(255, destination) || !text.next(time, time_size) || !text.base64_data(buffer, MaxMessageSize, count))
        return false;
    out = Message{};
    out.pgn = pgn;
    out.source = static_cast<uint8_t>(source);
    out.data = buffer;
    out.size = count;
    return true;
}

// What these gateways say about themselves once a second. All fields are empty
// while the gateway is not on the bus: "$PDGY,000000,,,,,,,".
inline bool is_ikonvert_answer(const char* line, size_t size) { return size >= 6 && memcmp(line, "$PDGY,", 6) == 0; }
inline bool ikonvert_is_off_bus(const char* line, size_t size) { return size >= 14 && memcmp(line, "$PDGY,000000,,", 14) == 0; }

// NMEA 2000 in an NMEA 0183 sentence, without its checksum. $PCDIN has a
// complete message, "$PCDIN,01F119,00000000,0F,2AAF00D1067414FF", with PGN,
// time, source and data.
inline bool parse_pcdin(const char* sentence, size_t size, uint8_t (&buffer)[MaxMessageSize], Message& out) {
    detail::CommaText text(sentence, size);
    const char* time;
    size_t time_size;
    uint32_t pgn, source;
    size_t count;
    if (!text.is("$PCDIN") || !text.hex(6, pgn) || pgn > 0x3ffff || !text.next(time, time_size) || !text.hex(2, source) ||
        !text.hex_data(buffer, MaxMessageSize, count))
        return false;
    out = Message{};
    out.pgn = pgn;
    out.source = static_cast<uint8_t>(source);
    out.data = buffer;
    out.size = count;
    return true;
}

// $MXPGN has one CAN frame, "$MXPGN,01F801,2801,C1308AC40C5DE343": PGN, then
// send flag (1 bit), priority (3 bits), size (4 bits) and address, then the
// data as one number, so that the last byte of the frame comes first.
// Sets `to_bus` if the sentence asks a gateway to send the frame.
template<typename Frame>
inline bool parse_mxpgn(const char* sentence, size_t size, Frame& out, bool& to_bus) {
    detail::CommaText text(sentence, size);
    uint32_t pgn, attributes;
    size_t count;
    uint8_t data[8];
    if (!text.is("$MXPGN") || !text.hex(6, pgn) || pgn > 0x3ffff || !text.hex(4, attributes) ||
        !text.hex_data(data, sizeof(data), count) || count != (attributes >> 8 & 0xf))
        return false;
    Frame frame;
    frame.id = (attributes >> 12 & 7) << 26 | pgn << 8 | (attributes & 0xff);
    frame.size = static_cast<uint8_t>(count);
    for (size_t i = 0; i < count; ++i) frame.data[i] = data[count - 1 - i];
    to_bus = (attributes & 0x8000) != 0;
    out = frame;
    return true;
}

// Collects the lines of a byte stream. Longer ones than any format has are
// dropped up to their end.
class LineReader {
public:
    static constexpr size_t MaxLineSize = 32 + 2 * MaxMessageSize;

    // Calls on_line(const char*, size_t) for each line that is not empty. The
    // text ends with a zero byte. Returns how many lines were too long.
    template<typename F>
    size_t feed(const uint8_t* bytes, size_t count, F&& on_line) {
        size_t errors = 0;
        for (size_t i = 0; i < count; ++i) {
            const char c = static_cast<char>(bytes[i]);
            if (c == '\r' || c == '\n' || c == '\0') errors += end(on_line);
            else if (size_ < MaxLineSize) line_[size_++] = c;
            else too_long_ = true;
        }
        return errors;
    }
    // Ends the line, as the end of a datagram does.
    template<typename F>
    size_t end(F&& on_line) {
        const bool failed = too_long_;
        line_[size_] = '\0';
        if (size_ && !failed) on_line(static_cast<const char*>(line_), size_);
        reset();
        return failed ? 1 : 0;
    }
    void reset() {
        size_ = 0;
        too_long_ = false;
    }

private:
    char line_[MaxLineSize + 1]{};
    size_t size_ = 0;
    bool too_long_ = false;
};

} // namespace n2k
