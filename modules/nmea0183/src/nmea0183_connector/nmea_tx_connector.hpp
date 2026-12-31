// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stdio.h>
#include <string.h>
#include <stdlib.h>
#include <ship_data_model.hpp>
#include <seatalk.hpp>
#ifdef ARDUINO
#include <Arduino.h>
#endif
#include "nmea0183_helpers.hpp"

namespace nmea0183_connector {

inline void format_real(char* out, size_t out_size, float value, unsigned decimals = 1) {
    if (!out || out_size == 0) return;
#ifdef ARDUINO
    dtostrf(value, 0, decimals, out);
    char* first = out;
    while (*first == ' ') ++first;
    if (first != out) memmove(out, first, strlen(first) + 1);
#else
    snprintf(out, out_size, "%.*f", static_cast<int>(decimals), static_cast<double>(value));
#endif
}

inline float format_wrap_360_deg(float angle_deg) {
    while (angle_deg >= 360.0f) angle_deg -= 360.0f;
    while (angle_deg < 0.0f) angle_deg += 360.0f;
    return angle_deg;
}

inline size_t make_sentence(char* out, size_t out_size, const char* body, char start_char = '$') {
    if (!out || out_size == 0 || !body) return 0;
    uint8_t cs = nmea_checksum_body(body);
    int n = snprintf(out, out_size, "%c%s*%c%c\r\n", start_char, body, to_hex(cs >> 4), to_hex(cs));
    if (n < 0) return 0;
    return static_cast<size_t>(n) < out_size ? static_cast<size_t>(n) : out_size - 1;
}

inline size_t make_hdt(char* out, size_t out_size, float heading_deg, const char* talker = "II") {
    char h[24];
    char body[64];
    format_real(h, sizeof(h), heading_deg, 1);
    snprintf(body, sizeof(body), "%sHDT,%s,T", talker, h);
    return make_sentence(out, out_size, body);
}

inline size_t make_hdm(char* out, size_t out_size, float heading_deg, const char* talker = "II") {
    char h[24];
    char body[64];
    format_real(h, sizeof(h), heading_deg, 1);
    snprintf(body, sizeof(body), "%sHDM,%s,M", talker, h);
    return make_sentence(out, out_size, body);
}

inline size_t make_mwv(char* out, size_t out_size, float angle_deg, float speed_kn, bool apparent = true, const char* talker = "II") {
    char a[24];
    char s[24];
    char body[80];
    format_real(a, sizeof(a), angle_deg, 1);
    format_real(s, sizeof(s), speed_kn, 1);
    snprintf(body, sizeof(body), "%sMWV,%s,%c,%s,N,A", talker, a, apparent ? 'R' : 'T', s);
    return make_sentence(out, out_size, body);
}

inline size_t make_rsa(char* out, size_t out_size, float nmea_rudder_deg, const char* talker = "II") {
    char r[24];
    char body[80];
    format_real(r, sizeof(r), nmea_rudder_deg, 1);
    snprintf(body, sizeof(body), "%sRSA,%s,A,,V", talker, r);
    return make_sentence(out, out_size, body);
}

inline size_t make_vhw(char* out, size_t out_size, float water_speed_kn, const char* talker = "II") {
    char s[24];
    char body[80];
    format_real(s, sizeof(s), water_speed_kn, 1);
    snprintf(body, sizeof(body), "%sVHW,,,,,%s,N,,K", talker, s);
    return make_sentence(out, out_size, body);
}

inline size_t make_xdr_pitch(char* out, size_t out_size, float pitch_deg, const char* talker = "AP") {
    char v[24];
    char body[80];
    format_real(v, sizeof(v), pitch_deg, 3);
    snprintf(body, sizeof(body), "%sXDR,A,%s,D,PTCH", talker, v);
    return make_sentence(out, out_size, body);
}

inline size_t make_xdr_roll(char* out, size_t out_size, float roll_deg, const char* talker = "AP") {
    char v[24];
    char body[80];
    format_real(v, sizeof(v), roll_deg, 3);
    snprintf(body, sizeof(body), "%sXDR,A,%s,D,ROLL", talker, v);
    return make_sentence(out, out_size, body);
}

inline size_t make_rot(char* out, size_t out_size, float rate_deg_min, const char* talker = "AP") {
    char v[24];
    char body[80];
    format_real(v, sizeof(v), rate_deg_min, 3);
    snprintf(body, sizeof(body), "%sROT,%s,A", talker, v);
    return make_sentence(out, out_size, body);
}

inline void format_lat_lon_ddmm(char* out, size_t out_size, double degrees_value, char positive_hemi, char negative_hemi, char& hemi) {
    if (!out || out_size == 0) return;
    const double a = degrees_value < 0.0 ? -degrees_value : degrees_value;
    int deg_i = static_cast<int>(a);
    // Round to the printed 1e-4 minute resolution first so 59.99995' carries into the degree.
    long minutes_e4 = static_cast<long>((a - static_cast<double>(deg_i)) * 600000.0 + 0.5);
    if (minutes_e4 >= 600000L) {
        ++deg_i;
        minutes_e4 -= 600000L;
    }
    hemi = degrees_value >= 0.0 ? positive_hemi : negative_hemi;
    // NMEA 0183 uses ddmm.mmmm for latitude and dddmm.mmmm for longitude.
    const int degree_digits = (positive_hemi == 'E' || positive_hemi == 'W') ? 3 : 2;
    snprintf(out, out_size, "%0*d%02ld.%04ld", degree_digits, deg_i, minutes_e4 / 10000L, minutes_e4 % 10000L);
}

inline size_t make_rmc(char* out,
                       size_t out_size,
                       const char* sentence_id,
                       const char* utc_time,
                       bool valid,
                       double lat_deg,
                       double lon_deg,
                       float speed_kn,
                       float track_deg,
                       const char* date_ddmmyy) {
    char lat[20];
    char lon[20];
    char speed[20];
    char track[20];
    char body[128];
    char ns = 'N';
    char ew = 'E';
    format_lat_lon_ddmm(lat, sizeof(lat), lat_deg, 'N', 'S', ns);
    format_lat_lon_ddmm(lon, sizeof(lon), lon_deg, 'E', 'W', ew);
    format_real(speed, sizeof(speed), speed_kn, 2);
    float tr = track_deg > 0.0f ? track_deg : 360.0f + track_deg;
    format_real(track, sizeof(track), tr, 2);
    snprintf(body, sizeof(body), "%s,%s,%c,%s,%c,%s,%c,%s,%s,%s,,,A",
             sentence_id ? sentence_id : "GPRMC",
             utc_time ? utc_time : "000000.000",
             valid ? 'A' : 'V',
             lat, ns,
             lon, ew,
             speed,
             track,
             date_ddmmyy ? date_ddmmyy : "010180");
    return make_sentence(out, out_size, body);
}

template<typename Real>
inline size_t make_ap_rmc(char* out,
                          size_t out_size,
                          const ship_data_model::DataModel<Real>& model,
                          const char* utc_time,
                          const char* date_ddmmyy,
                          const char* gps_id = "APRMC") {
    const auto& fix = model.gnss.fix;
    bool valid = fix.fix_lat_deg.valid && fix.fix_lon_deg.valid;
    const double lat = static_cast<double>(fix.fix_lat_deg.value);
    const double lon = static_cast<double>(fix.fix_lon_deg.value);
    float speed = fix.speed_kn.valid ? static_cast<float>(fix.speed_kn.value) : 0.0f;
    float track = fix.track_deg.valid ? static_cast<float>(fix.track_deg.value) : 0.0f;
    return make_rmc(out, out_size, gps_id, utc_time, valid, lat, lon, speed, track, date_ddmmyy);
}

inline size_t make_ap_hdm(char* out, size_t out_size, float heading_lowpass_deg) {
    return make_hdm(out, out_size, heading_lowpass_deg, "AP");
}

inline size_t make_ap_mwv(char* out, size_t out_size, float direction_deg, float speed_kn, bool apparent = true) {
    return make_mwv(out, out_size, format_wrap_360_deg(direction_deg), speed_kn, apparent, "AP");
}

inline size_t make_ap_rsa(char* out, size_t out_size, float rudder_deg) {
    return make_rsa(out, out_size, -rudder_deg, "AP");
}

inline size_t format_seatalk_frame_hex(char* out, size_t out_size, const seatalk::SeaTalkFrame& frame) {
    if (!out || out_size == 0 || frame.length == 0) return 0;
    size_t pos = 0;
    for (uint8_t i = 0; i < frame.length; ++i) {
        if (pos + 2 >= out_size) return 0;
        out[pos++] = to_hex(frame.bytes[i] >> 4);
        out[pos++] = to_hex(frame.bytes[i]);
    }
    out[pos] = '\0';
    return pos;
}

inline size_t make_seatalk_frame(char* out, size_t out_size, const seatalk::SeaTalkFrame& frame) {
    char hex[48];
    char body[64];
    if (format_seatalk_frame_hex(hex, sizeof(hex), frame) == 0) return 0;
    snprintf(body, sizeof(body), "STALK,%s", hex);
    return make_sentence(out, out_size, body);
}

inline size_t make_seatalk_depth_m(char* out, size_t out_size, float depth_m, bool alarm = false) {
    seatalk::SeaTalkFrame frame;
    return seatalk::make_depth_m(frame, depth_m, alarm) ? make_seatalk_frame(out, out_size, frame) : 0;
}

inline size_t make_seatalk_apparent_wind_angle_deg(char* out, size_t out_size, float angle_deg) {
    seatalk::SeaTalkFrame frame;
    return seatalk::make_apparent_wind_angle_deg(frame, angle_deg) ? make_seatalk_frame(out, out_size, frame) : 0;
}

inline size_t make_seatalk_apparent_wind_speed_kn(char* out, size_t out_size, float speed_kn) {
    seatalk::SeaTalkFrame frame;
    return seatalk::make_apparent_wind_speed_kn(frame, speed_kn) ? make_seatalk_frame(out, out_size, frame) : 0;
}

inline size_t make_seatalk_speed_through_water_kn(char* out, size_t out_size, float speed_kn) {
    seatalk::SeaTalkFrame frame;
    return seatalk::make_speed_through_water_kn(frame, speed_kn) ? make_seatalk_frame(out, out_size, frame) : 0;
}

inline size_t make_seatalk_pilot_key(char* out, size_t out_size, seatalk::SeaTalkPilotKey key, bool long_press = false) {
    seatalk::SeaTalkFrame frame;
    return seatalk::make_pilot_key(frame, key, long_press) ? make_seatalk_frame(out, out_size, frame) : 0;
}

} // namespace nmea0183_connector
