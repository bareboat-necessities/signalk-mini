// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace n2k {

// A complete NMEA 2000 message, after fast-packet reassembly.
struct Message {
    uint32_t pgn = 0;
    uint8_t source = 0; // address of the sending device on the bus
    const uint8_t* data = nullptr;
    size_t size = 0;
};

// Reads the fields of a message by bit position, as PGN definitions give them.
// Every function returns false, and leaves `out` alone, when the message is too
// short for the field or the device marked it "not available", "out of range"
// or "reserved": the highest code of a 2 or 3 bit field, the highest two of a
// 4 to 7 bit field and the highest three of a longer one.
class Fields {
public:
    explicit Fields(const Message& message) : data_(message.data), size_(message.data ? message.size : 0) {}

    size_t size() const { return size_; }

    // The bits as they are, without looking at reserved codes.
    bool raw(size_t start, unsigned count, uint64_t& out) const {
        if (!count || count > 64 || start + count > size_ * 8) return false;
        uint64_t value = 0;
        for (unsigned i = 0; i < count;) {
            const size_t bit = start + i;
            const unsigned offset = bit % 8, take = count - i < 8 - offset ? count - i : 8 - offset;
            value |= static_cast<uint64_t>((data_[bit / 8] >> offset) & ((1u << take) - 1)) << i;
            i += take;
        }
        out = value;
        return true;
    }

    bool integer(size_t start, unsigned count, uint32_t& out) const {
        uint64_t value;
        if (count > 32 || !raw(start, count, value) || value > highest(count)) return false;
        out = static_cast<uint32_t>(value);
        return true;
    }

    bool signed_integer(size_t start, unsigned count, int64_t& out) const {
        uint64_t value;
        if (!raw(start, count, value)) return false;
        const uint64_t sign = uint64_t{1} << (count - 1);
        const int64_t result = (value & sign) ? -static_cast<int64_t>(~value & (sign - 1)) - 1 : static_cast<int64_t>(value);
        if (result > static_cast<int64_t>(sign - 1 - reserved(count))) return false;
        out = result;
        return true;
    }

    bool number(size_t start, unsigned count, double resolution, double& out) const {
        uint32_t value;
        if (!integer(start, count, value)) return false;
        out = value * resolution;
        return true;
    }

    bool signed_number(size_t start, unsigned count, double resolution, double& out) const {
        int64_t value;
        if (!signed_integer(start, count, value)) return false;
        out = static_cast<double>(value) * resolution;
        return true;
    }

    // A lookup field whose known codes are 0 to last, which match the values of T.
    template<typename T>
    bool lookup(size_t start, unsigned count, T last, T& out) const {
        uint32_t value;
        if (!integer(start, count, value) || value > static_cast<uint32_t>(last)) return false;
        out = static_cast<T>(value);
        return true;
    }

    // A two-bit switch: 0 is off or no, 1 is on or yes, 2 is an error.
    bool on_off(size_t start, bool& out) const { return lookup(start, 2, true, out); }

    // One bit, which has no "not available" code. False if it is not there.
    bool bit(size_t start) const {
        uint64_t value = 0;
        return raw(start, 1, value) && value;
    }

    // Text of a fixed number of characters, padded with '@', spaces, 0 or 0xff.
    bool text(size_t start_byte, size_t count, char* out, size_t out_size) const {
        if (start_byte + count > size_) return false;
        return copy_text(start_byte, count, out, out_size);
    }

    // Text with a leading length, which counts the two header bytes, and an
    // encoding: 1 is ASCII, 0 is UTF-16. Other characters than ASCII become '?'.
    bool variable_text(size_t start_byte, char* out, size_t out_size) const {
        if (start_byte + 2 > size_) return false;
        const size_t length = data_[start_byte];
        if (length < 2 || start_byte + length > size_) return false;
        if (data_[start_byte + 1] == 1) return copy_text(start_byte + 2, length - 2, out, out_size);
        if (data_[start_byte + 1] != 0) return false;
        size_t n = 0;
        for (size_t i = start_byte + 2; i + 1 < start_byte + length && n + 1 < out_size; i += 2)
            out[n++] = printable(data_[i + 1] ? 0xff : data_[i]);
        out[n] = '\0';
        return n > 0;
    }

private:
    static constexpr uint64_t reserved(unsigned count) { return count >= 8 ? 3 : count >= 4 ? 2 : count >= 2 ? 1 : 0; }
    static constexpr uint64_t highest(unsigned count) { return (uint64_t{1} << count) - 1 - reserved(count); }
    static char printable(uint8_t c) { return c >= 0x20 && c < 0x7f ? static_cast<char>(c) : '?'; }

    bool copy_text(size_t start, size_t count, char* out, size_t out_size) const {
        size_t n = 0;
        while (n < count && data_[start + n] && data_[start + n] != 0xff && data_[start + n] != '@') ++n;
        while (n && data_[start + n - 1] == ' ') --n;
        if (!n || !out_size) return false;
        if (n > out_size - 1) n = out_size - 1;
        for (size_t i = 0; i < n; ++i) out[i] = printable(data_[start + i]);
        out[n] = '\0';
        return true;
    }

    const uint8_t* data_;
    size_t size_;
};

} // namespace n2k
