// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stdio.h>
#include <type_traits>

#include "instance_schema.hpp"
#include "signalk_mapper.hpp"

namespace signalk_mini {

// One Signal K value of an instance record. `suffix` is its path under the
// record prefix; it and value.text are valid only inside the callback.
template<typename Real>
struct SignalKInstanceLeaf {
    const char* suffix = nullptr;
    bool present = false; // false when the device has not reported this value
    bool pending = false;
    uint8_t origin = 0;
    SignalKMappedValue<Real> value;
};

static constexpr size_t InstancePathCapacity = 96;

// Joins a record prefix and a leaf suffix. Returns false if it does not fit.
inline bool instance_path(char (&dst)[InstancePathCapacity], const char* prefix, const char* suffix) {
    const int len = snprintf(dst, sizeof(dst), "%s.%s", prefix, suffix);
    return len > 0 && static_cast<size_t>(len) < sizeof(dst);
}

template<typename Real, typename T>
bool map_instance_value(const T& value, SignalKMappedValue<Real>& out) {
    if constexpr (std::is_same<T, bool>::value) {
        out.kind = SignalKMappedValueKind::Bool;
        out.boolean = value;
    } else if constexpr (std::is_enum<T>::value) {
        out.kind = SignalKMappedValueKind::Text;
        out.text = instance_text(value);
        return out.text != nullptr;
    } else {
        out.kind = SignalKMappedValueKind::Number;
        out.number = static_cast<Real>(value);
    }
    return true;
}

// Calls f(leaf) for every value the record can publish, present or not, always
// in the same order, so a position in this sequence identifies a value.
template<typename Real, typename Record, typename F>
void for_each_instance_leaf(const Record& record, F&& f) {
    InstanceSchema<Record>::fields(record, [&](const char* group, const char* name, const auto& field) {
        if (!name) return;
        SignalKInstanceLeaf<Real> leaf;
        leaf.pending = field.pending;
        leaf.origin = field.origin;
        leaf.value.last_update_us = field.last_update_us;
        char suffix[48];
        leaf.suffix = suffix;
        using T = std::decay_t<decltype(field.value)>;
        if constexpr (std::is_same<T, ship_data_model::SwitchStates>::value) {
            leaf.value.kind = SignalKMappedValueKind::Number;
            for (unsigned i = 0; i < ship_data_model::SwitchesPerBank; ++i) {
                leaf.present = field.valid && ((field.value.known >> i) & 1u);
                snprintf(suffix, sizeof(suffix), "%u.state", i + 1);
                leaf.value.number = static_cast<Real>((field.value.on >> i) & 1u);
                f(static_cast<const SignalKInstanceLeaf<Real>&>(leaf));
                snprintf(suffix, sizeof(suffix), "%u.order", i + 1);
                leaf.value.number = static_cast<Real>(i + 1);
                f(static_cast<const SignalKInstanceLeaf<Real>&>(leaf));
            }
        } else {
            snprintf(suffix, sizeof(suffix), group[0] ? "%s.%s" : "%s%s", group, name);
            leaf.present = map_instance_value(field.value, leaf.value) && field.valid;
            f(static_cast<const SignalKInstanceLeaf<Real>&>(leaf));
        }
    });
}

} // namespace signalk_mini
