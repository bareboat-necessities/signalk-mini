// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>

namespace ship_data_model {

// One value of a numbered device (engine, battery, tank...). Different devices
// can report different values of the same instance, so each value keeps its own
// origin. The bookkeeping is a base class so that code handling it is shared by
// all value types.
struct InstanceState {
    uint64_t last_update_us = 0;
    bool valid = false;
    bool fresh = false;   // set since the last ModelStore::mark_instance()
    bool pending = false; // marked, waiting to be published
    uint8_t origin = 0;   // ModelStore receiver number; 0 means none

    void clear() { *this = InstanceState{}; }
};

template<typename T>
struct InstanceValue : InstanceState {
    T value{};

    void set(const T& v, uint64_t now_us) {
        value = v;
        valid = true;
        fresh = true;
        last_update_us = now_us;
    }
};

enum class NoInstanceKind : uint8_t { none };

struct InstanceRecordBase {
    bool occupied = false;
    uint8_t instance = 0;
};

template<typename KindType = NoInstanceKind>
struct InstanceRecord : InstanceRecordBase {
    using Kind = KindType;
    Kind kind{};

    // Kinds that exist only once on a vessel can ignore the instance.
    static uint8_t key(Kind, uint8_t instance) { return instance; }
};

// Fixed table of records keyed by instance, and by kind where a record has one.
// A full table rejects new instances instead of evicting a live one.
template<typename RecordType, size_t Capacity>
struct InstanceTable {
    using Record = RecordType;
    using Kind = typename Record::Kind;
    static_assert(Capacity > 0 && Capacity < UINT16_MAX, "Unsupported instance table size");

    Record records[Capacity]{};
    uint32_t rejected_count = 0;

    static constexpr size_t capacity() { return Capacity; }

    size_t count() const {
        size_t n = 0;
        for (const Record& record : records) n += record.occupied ? 1u : 0u;
        return n;
    }

    const Record* find(uint8_t instance, Kind kind = Kind{}) const {
        const uint8_t key = Record::key(kind, instance);
        for (const Record& record : records)
            if (record.occupied && record.kind == kind && record.instance == key) return &record;
        return nullptr;
    }

    // Finds or creates a record. Returns nullptr when the table is full.
    Record* touch(uint8_t instance, Kind kind = Kind{}) {
        const uint8_t key = Record::key(kind, instance);
        Record* unused = nullptr;
        for (Record& record : records) {
            if (!record.occupied) {
                if (!unused) unused = &record;
            } else if (record.kind == kind && record.instance == key) {
                return &record;
            }
        }
        if (!unused) {
            ++rejected_count;
            return nullptr;
        }
        unused->occupied = true;
        unused->instance = key;
        unused->kind = kind;
        return unused;
    }

    size_t slot(const Record& record) const { return static_cast<size_t>(&record - records); }
};

} // namespace ship_data_model
