// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <ship_data_model.hpp>
#include "types.hpp"

namespace signalk_mini {

// One time anchor per receiver. A time without a date is resolved to the
// nearest day, but only while that receiver's own date is still unambiguous.
class FixHistory {
public:
    template<typename Fix>
    bool accept(Fix& fix, const Fix& before, SourceId id, uint64_t now, bool& resolves_position) {
        resolves_position = false;
        using ship_data_model::DayUs;
        auto& h = receiver(id);
        const bool timed = fix.timestamp_s.revision != before.timestamp_s.revision;
        const bool position = fix.fix_lat_deg.revision != before.fix_lat_deg.revision;
        const bool loss = fix.fix_valid.revision != before.fix_valid.revision && !fix.fix_valid.value;
        if (timed) {
            const int64_t tod = static_cast<int64_t>(fix.timestamp_s.value * 1e6 + 0.5);
            const bool recent = h.time >= 0 && now - h.received < DayUs / 2;
            int64_t delta = tod - h.time;
            // When either side lacks a date, compare the nearest time of day.
            // This also covers the first dated sentence after midnight.
            if (recent && (!fix.utc_us.valid || !h.year)) {
                if (delta < -DayUs / 2) delta += DayUs;
                if (delta > DayUs / 2) delta -= DayUs;
                if (h.year) fix.set_time((h.time + delta) / 1e6, now, h.year, h.month, h.day);
            }
            if (recent && fix.utc_us.valid && h.year)
                delta = fix.utc_us.value - (ship_data_model::midnight_us(h.year, h.month, h.day) + h.time);
            if (recent && delta < 0) return false;
            if (!recent || delta != 0) h.position_seen = h.undated_position = false;
            resolves_position = h.undated_position && fix.utc_us.valid && !loss;
            if (resolves_position) h.undated_position = false;
            if (position && h.position_seen) {
                // A complementary sentence can add quality/speed but cannot
                // renew the fix, revive a lost fix, or switch receivers.
                fix.fix_lat_deg = before.fix_lat_deg;
                fix.fix_lon_deg = before.fix_lon_deg;
                fix.fix_valid = before.fix_valid;
            }
            h.time = tod;
            h.year = fix.utc_us.valid ? fix.date_year.value : 0;
            h.month = fix.date_month.value;
            h.day = fix.date_day.value;
            h.received = now;
            if (position || loss) h.position_seen = true;
        }
        if (loss) {
            h.position_seen = true;
            h.undated_position = false;
        }
        if (position && fix.fix_lat_deg.revision != before.fix_lat_deg.revision) {
            h.undated_position = timed && !fix.utc_us.valid;
            if (timed && fix.utc_us.valid) fix.position_utc_us = fix.utc_us;
            else fix.position_utc_us.valid = false;
            if (fix.fix_alt_hae_m.revision == before.fix_alt_hae_m.revision) fix.fix_alt_hae_m.valid = false;
        }
        return true;
    }

private:
    struct Epoch {
        int64_t time = -1;
        uint64_t received = 0;
        int16_t year = 0;
        uint8_t month = 0, day = 0;
        SourceId source = 0;
        bool position_seen = false, undated_position = false;
    };
#ifdef ARDUINO
    Epoch epochs_[8]{};
    Epoch& receiver(SourceId id) {
        auto* oldest = &epochs_[0];
        for (auto& h : epochs_) {
            if (h.source == id) return h;
            if (h.received < oldest->received) oldest = &h;
        }
        *oldest = Epoch{};
        oldest->source = id;
        return *oldest;
    }
#else
    Epoch epochs_[256]{};
    Epoch& receiver(SourceId id) { return epochs_[id]; }
#endif
};

} // namespace signalk_mini
