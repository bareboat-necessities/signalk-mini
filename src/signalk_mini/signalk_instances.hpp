// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <type_traits>

#include "instance_schema.hpp"
#include "signalk_value.hpp"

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

// Record types are handled through these few functions per type instead of
// templates at every call site, which keeps the ESP32 firmware small.
template<typename Real>
struct InstanceOps {
    using LeafCallback = void (*)(void* context, const SignalKInstanceLeaf<Real>& leaf);
    using StateCallback = void (*)(void* context, ship_data_model::InstanceState& state);

    int (*prefix)(const ship_data_model::InstanceRecordBase& record, char* dst, size_t size);
    void (*leaves)(const ship_data_model::InstanceRecordBase& record, LeafCallback callback, void* context);
    void (*states)(ship_data_model::InstanceRecordBase& record, StateCallback callback, void* context);
    void (*reset)(ship_data_model::InstanceRecordBase& record);
};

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

// Sends one value to a leaf callback. The type-specific part is the overload
// of operator(); everything else is shared.
template<typename Real>
class InstanceLeafEmitter {
public:
    InstanceLeafEmitter(typename InstanceOps<Real>::LeafCallback callback, void* context)
        : callback_(callback), context_(context) {}

    template<typename T>
    void operator()(const char* group, const char* name, const ship_data_model::InstanceValue<T>& field) {
        if (!name) return;
        SignalKInstanceLeaf<Real> leaf;
        leaf.present = map_instance_value(field.value, leaf.value) && field.valid;
        char suffix[48];
        snprintf(suffix, sizeof(suffix), group[0] ? "%s.%s" : "%s%s", group, name);
        emit(leaf, suffix, field);
    }

    void operator()(const char*, const char*, const ship_data_model::InstanceValue<ship_data_model::SwitchStates>& field) {
        SignalKInstanceLeaf<Real> leaf;
        leaf.value.kind = SignalKMappedValueKind::Number;
        char suffix[16];
        for (unsigned i = 0; i < ship_data_model::SwitchesPerBank; ++i) {
            leaf.present = field.valid && ((field.value.known >> i) & 1u);
            snprintf(suffix, sizeof(suffix), "%u.state", i + 1);
            leaf.value.number = static_cast<Real>((field.value.on >> i) & 1u);
            emit(leaf, suffix, field);
            snprintf(suffix, sizeof(suffix), "%u.order", i + 1);
            leaf.value.number = static_cast<Real>(i + 1);
            emit(leaf, suffix, field);
        }
    }

    void operator()(const char*, const char* name, const ship_data_model::InstanceValue<ship_data_model::DeviceAlertReport>& field) {
        SignalKInstanceLeaf<Real> leaf;
        leaf.present = field.valid && field.value.state != ship_data_model::AlertState::unknown;
        leaf.value.kind = SignalKMappedValueKind::Alert;
        leaf.value.alert = &field.value;
        emit(leaf, name, field);
    }

private:
    void emit(SignalKInstanceLeaf<Real>& leaf, const char* suffix, const ship_data_model::InstanceState& state) {
        leaf.suffix = suffix;
        leaf.pending = state.pending;
        leaf.origin = state.origin;
        leaf.value.last_update_us = state.last_update_us;
        callback_(context_, leaf);
    }

    typename InstanceOps<Real>::LeafCallback callback_;
    void* context_;
};

template<typename Real, typename Record>
const InstanceOps<Real>& instance_ops() {
    using Schema = InstanceSchema<Record>;
    static constexpr InstanceOps<Real> Ops{
        [](const ship_data_model::InstanceRecordBase& record, char* dst, size_t size) {
            return Schema::prefix(static_cast<const Record&>(record), dst, size);
        },
        [](const ship_data_model::InstanceRecordBase& record, typename InstanceOps<Real>::LeafCallback callback, void* context) {
            Schema::fields(static_cast<const Record&>(record), InstanceLeafEmitter<Real>(callback, context));
        },
        [](ship_data_model::InstanceRecordBase& record, typename InstanceOps<Real>::StateCallback callback, void* context) {
            Schema::fields(static_cast<Record&>(record),
                           [&](const char*, const char*, ship_data_model::InstanceState& state) { callback(context, state); });
        },
        [](ship_data_model::InstanceRecordBase& record) { static_cast<Record&>(record) = Record{}; }};
    return Ops;
}

static constexpr size_t InstancePathCapacity = 96;

// An occupied record of any instance table. Valid until the model changes.
template<typename Real>
class InstanceRef {
public:
    InstanceRef() = default;
    InstanceRef(const ship_data_model::InstanceRecordBase* record, const InstanceOps<Real>& ops) : record_(record), ops_(&ops) {}
    explicit operator bool() const { return record_ != nullptr; }

    void prefix(char (&dst)[InstancePathCapacity]) const { ops_->prefix(*record_, dst, sizeof(dst)); }

    // Calls f(leaf) for every value the record can publish, present or not,
    // always in the same order, so a position in this sequence identifies a value.
    template<typename F>
    void for_each_leaf(F&& f) const {
        using Callback = std::remove_reference_t<F>;
        ops_->leaves(*record_, [](void* context, const SignalKInstanceLeaf<Real>& leaf) {
            (*static_cast<Callback*>(context))(leaf);
        }, const_cast<void*>(static_cast<const void*>(&f)));
    }

protected:
    const ship_data_model::InstanceRecordBase* record_ = nullptr;
    const InstanceOps<Real>* ops_ = nullptr;
};

template<typename Real>
class MutableInstanceRef : public InstanceRef<Real> {
public:
    MutableInstanceRef() = default;
    MutableInstanceRef(ship_data_model::InstanceRecordBase* record, const InstanceOps<Real>& ops) : InstanceRef<Real>(record, ops) {}

    // Calls f(state) for the bookkeeping of every value, published or not.
    template<typename F>
    void for_each_state(F&& f) const {
        using Callback = std::remove_reference_t<F>;
        this->ops_->states(*mutable_record(), [](void* context, ship_data_model::InstanceState& state) {
            (*static_cast<Callback*>(context))(state);
        }, const_cast<void*>(static_cast<const void*>(&f)));
    }
    void reset() const { this->ops_->reset(*mutable_record()); }

private:
    ship_data_model::InstanceRecordBase* mutable_record() const { return const_cast<ship_data_model::InstanceRecordBase*>(this->record_); }
};

// One instance table without its record type.
template<typename Real>
struct InstanceTableRef {
    ship_data_model::InstanceRecordBase* first = nullptr;
    size_t stride = 0;
    size_t capacity = 0;
    const InstanceOps<Real>* ops = nullptr;

    MutableInstanceRef<Real> at(size_t slot) const {
        if (slot >= capacity) return {};
        auto* record = reinterpret_cast<ship_data_model::InstanceRecordBase*>(reinterpret_cast<char*>(first) + slot * stride);
        return record->occupied ? MutableInstanceRef<Real>(record, *ops) : MutableInstanceRef<Real>();
    }
};

template<typename Real>
InstanceTableRef<Real> instance_table(ship_data_model::DataModel<Real>& model, ModelField field) {
    auto ref = [](auto& table) {
        using Record = typename std::remove_reference_t<decltype(table)>::Record;
        return InstanceTableRef<Real>{&table.records[0], sizeof(Record), table.capacity(), &instance_ops<Real, Record>()};
    };
    switch (field) {
    case ModelField::PropulsionEngines: return ref(model.propulsion.engines);
    case ModelField::ElectricalBatteries: return ref(model.batteries.banks);
    case ModelField::ElectricalChargers: return ref(model.electrical.chargers);
    case ModelField::ElectricalInverters: return ref(model.electrical.inverters);
    case ModelField::ElectricalConverters: return ref(model.electrical.converters);
    case ModelField::ElectricalAcBuses: return ref(model.electrical.ac_buses);
    case ModelField::ElectricalDcSources: return ref(model.electrical.dc_sources);
    case ModelField::ElectricalSwitchBanks: return ref(model.electrical.switch_banks);
    case ModelField::Tanks: return ref(model.fluids.tanks);
    case ModelField::EnvironmentZones: return ref(model.env.zones);
    case ModelField::DeviceAlerts: return ref(model.notifications.device_alerts);
    default: return {};
    }
}

// Calls f(ref, position) for every occupied record. Positions are unique
// across tables and below InstanceSlotCount.
template<typename Real, typename F>
void for_each_instance(ship_data_model::DataModel<Real>& model, F&& f) {
    size_t base = 0;
    for (size_t i = static_cast<size_t>(FirstInstanceField); i <= static_cast<size_t>(LastInstanceField); ++i) {
        const auto table = instance_table(model, static_cast<ModelField>(i));
        for (size_t slot = 0; slot < table.capacity; ++slot)
            if (const auto record = table.at(slot)) f(record, base + slot);
        base += table.capacity;
    }
}

template<typename Real, typename F>
void for_each_instance(const ship_data_model::DataModel<Real>& model, F&& f) {
    for_each_instance(const_cast<ship_data_model::DataModel<Real>&>(model),
                      [&](const InstanceRef<Real>& record, size_t position) { f(record, position); });
}

// Joins a record prefix and a leaf suffix. Returns false if it does not fit.
inline bool instance_path(char (&dst)[InstancePathCapacity], const char* prefix, const char* suffix) {
    const int len = snprintf(dst, sizeof(dst), "%s.%s", prefix, suffix);
    return len > 0 && static_cast<size_t>(len) < sizeof(dst);
}

} // namespace signalk_mini
