// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <ArduinoJson.h>
#include <stdio.h>
#include <string.h>

#include "instance_schema.hpp"
#include "signalk_mapper.hpp"
#include "units.hpp"

namespace signalk_mini {

class SignalKJsonStreamWriter {
public:
    using WriteCallback = bool (*)(void* context, const char* data, size_t len);

    SignalKJsonStreamWriter(char* dst, size_t capacity) : dst_(dst), capacity_(capacity) {
        if (dst_ && capacity_ > 0) dst_[0] = '\0';
        else ok_ = false;
    }

    SignalKJsonStreamWriter(WriteCallback callback, void* context)
        : callback_(callback), callback_context_(context) {
        if (!callback_) ok_ = false;
    }

    bool ok() const { return ok_; }
    size_t size() const { return ok_ ? pos_ : 0; }

    // Buffer mode only: drop everything written after `mark` (a previous size())
    // and clear a failure caused by running out of capacity after it.
    bool rewind(size_t mark) {
        if (!dst_ || mark >= capacity_ || mark > pos_) return false;
        pos_ = mark;
        dst_[pos_] = '\0';
        ok_ = true;
        return true;
    }

    bool append_raw(const char* text) {
        if (!text) return append_raw("");
        return append_bytes(text, strlen(text));
    }

    bool append_char(char c) {
        return append_bytes(&c, 1);
    }

    bool append_quoted(const char* text) {
        return append_quoted(text, text ? strlen(text) : 0);
    }

    // Quotes at most `len` bytes of `text` (stopping early at a NUL).
    bool append_quoted(const char* text, size_t len) {
        if (!append_char('"')) return false;
        if (text) {
            for (const char* p = text; p < text + len && *p; ++p) {
                const char c = *p;
                switch (c) {
                case '"': if (!append_raw("\\\"")) return false; break;
                case '\\': if (!append_raw("\\\\")) return false; break;
                case '\b': if (!append_raw("\\b")) return false; break;
                case '\f': if (!append_raw("\\f")) return false; break;
                case '\n': if (!append_raw("\\n")) return false; break;
                case '\r': if (!append_raw("\\r")) return false; break;
                case '\t': if (!append_raw("\\t")) return false; break;
                default:
                    if (static_cast<unsigned char>(c) < 0x20) {
                        char tmp[7];
                        const int n = snprintf(tmp, sizeof(tmp), "\\u%04x", static_cast<unsigned>(static_cast<unsigned char>(c)));
                        if (n != 6 || !append_bytes(tmp, 6)) return false;
                    } else if (!append_char(c)) return false;
                    break;
                }
            }
        }
        return append_char('"');
    }

    bool append_bool(bool value) {
        return append_raw(value ? "true" : "false");
    }

    template<typename JsonValue>
    bool append_json(const JsonValue& value) {
        if (!ok_) return false;
        const size_t required = measureJson(value);
        if (dst_) {
            if (capacity_ == 0 || pos_ + required >= capacity_) return fail();
            const size_t written = serializeJson(value, dst_ + pos_, capacity_ - pos_);
            if (written != required) return fail();
            pos_ += written;
            dst_[pos_] = '\0';
            return true;
        }

        JsonWriterAdapter adapter(*this);
        const size_t written = serializeJson(value, adapter);
        if (written != required || !ok_) return fail();
        return true;
    }

    template<typename Real>
    bool append_real(Real value) {
        char tmp[32];
        // float: 9 digits round-trips; double: 15 (DBL_DIG) keeps decimal input
        // such as NMEA coordinates exact without binary-noise digits.
        const int precision = sizeof(Real) <= sizeof(float) ? 9 : 15;
        const int n = snprintf(tmp, sizeof(tmp), "%.*g", precision, static_cast<double>(value));
        if (n <= 0 || static_cast<size_t>(n) >= sizeof(tmp)) return fail();
        return append_bytes(tmp, static_cast<size_t>(n));
    }

    bool finish_crlf() {
        return append_raw("\r\n");
    }

private:
    class JsonWriterAdapter {
    public:
        explicit JsonWriterAdapter(SignalKJsonStreamWriter& owner) : owner_(owner) {}

        size_t write(uint8_t value) {
            const char c = static_cast<char>(value);
            return owner_.append_bytes(&c, 1) ? 1u : 0u;
        }

        size_t write(const uint8_t* buffer, size_t size) {
            return owner_.append_bytes(reinterpret_cast<const char*>(buffer), size) ? size : 0u;
        }

    private:
        SignalKJsonStreamWriter& owner_;
    };

    bool append_bytes(const char* data, size_t len) {
        if (!ok_ || !data) return false;
        if (len == 0) return true;

        if (dst_) {
            if (capacity_ == 0 || pos_ + len >= capacity_) return fail();
            memcpy(dst_ + pos_, data, len);
            pos_ += len;
            dst_[pos_] = '\0';
            return true;
        }

        if (!callback_ || !callback_(callback_context_, data, len)) return fail();
        pos_ += len;
        return true;
    }

    bool fail() {
        // Keep the bytes written so far so rewind() can recover a partial value.
        ok_ = false;
        return false;
    }

    char* dst_ = nullptr;
    size_t capacity_ = 0;
    WriteCallback callback_ = nullptr;
    void* callback_context_ = nullptr;
    size_t pos_ = 0;
    bool ok_ = true;
};

template<typename Real>
inline bool signalk_json_write_scalar_value(SignalKJsonStreamWriter& out, SignalKMappedValueKind kind, Real number, bool boolean, const char* text) {
    if (kind == SignalKMappedValueKind::Number) return out.append_real(number);
    if (kind == SignalKMappedValueKind::Bool) return out.append_bool(boolean);
    if (kind == SignalKMappedValueKind::Text) return out.append_quoted(text ? text : "");
    return false;
}

inline bool signalk_json_write_alert(SignalKJsonStreamWriter& out, const ship_data_model::DeviceAlertReport& alert) {
    const bool active = alert.state == ship_data_model::AlertState::active;
    return out.append_raw("{\"state\":") && out.append_quoted(active ? instance_text(alert.severity) : "normal") &&
           out.append_raw(!active || alert.acknowledged ? ",\"method\":[]" :
                          alert.silenced ? ",\"method\":[\"visual\"]" : ",\"method\":[\"visual\",\"sound\"]") &&
           out.append_raw(",\"message\":") && out.append_quoted(alert.text) &&
           (!alert.location[0] || (out.append_raw(",\"location\":") && out.append_quoted(alert.location))) && out.append_char('}');
}

template<typename Real>
inline bool signalk_json_write_mapped_scalar(SignalKJsonStreamWriter& out, const SignalKMappedValue<Real>& value) {
    if (value.kind == SignalKMappedValueKind::Alert) return value.alert && signalk_json_write_alert(out, *value.alert);
    if (value.kind == SignalKMappedValueKind::Number && value.has_coordinate) return out.append_real(value.coordinate);
    return signalk_json_write_scalar_value(out, value.kind, value.number, value.boolean, value.text);
}

template<typename Real>
inline int signalk_write_scalar_delta(char* dst,
                                      size_t dst_size,
                                      const char* context,
                                      const char* timestamp,
                                      const char* source_label,
                                      const char* path,
                                      SignalKMappedValueKind kind,
                                      Real number,
                                      bool boolean,
                                      const char* text) {
    if (!dst || dst_size == 0 || !path || !timestamp) return 0;
    SignalKJsonStreamWriter out(dst, dst_size);
    if (!out.append_raw("{\"context\":")) return 0;
    if (!out.append_quoted(context ? context : "vessels.self")) return 0;
    if (!out.append_raw(",\"updates\":[{\"timestamp\":")) return 0;
    if (!out.append_quoted(timestamp)) return 0;
    if (!out.append_raw(",\"source\":{\"label\":")) return 0;
    if (!out.append_quoted(source_label ? source_label : "signalk-mini")) return 0;
    if (!out.append_raw("},\"values\":[{\"path\":")) return 0;
    if (!out.append_quoted(path)) return 0;
    if (!out.append_raw(",\"value\":")) return 0;
    if (!signalk_json_write_scalar_value(out, kind, number, boolean, text)) return 0;
    if (!out.append_raw("}]}]}")) return 0;
    if (!out.finish_crlf()) return 0;
    return out.ok() ? static_cast<int>(out.size()) : 0;
}

template<typename Real>
inline int signalk_write_scalar_delta(char* dst,
                                      size_t dst_size,
                                      const char* source_label,
                                      const char* path,
                                      SignalKMappedValueKind kind,
                                      Real number,
                                      bool boolean,
                                      const char* text) {
    char timestamp[32];
    if (!format_signalk_timestamp_utc(timestamp, sizeof(timestamp))) return 0;
    return signalk_write_scalar_delta(dst,
                                      dst_size,
                                      "vessels.self",
                                      timestamp,
                                      source_label,
                                      path,
                                      kind,
                                      number,
                                      boolean,
                                      text);
}

} // namespace signalk_mini
