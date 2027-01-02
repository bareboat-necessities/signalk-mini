// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stdint.h>
#include <ship_data_model.hpp>
#include "types.hpp"

namespace signalk_mini {

enum class SignalKObjectKind : uint8_t {
    None,
    Position,
    Attitude,
    DateTime,
    Current,
    AisTargets,
    AisOwnVessel,
    AisSafety,
    AisDataLinkStatus,
    Dsc,
    InmarsatSafetyNet,
    Navtex,
    Alerts,
    Mob,
    LegacyComm,
};

enum class SignalKMappedValueKind : uint8_t { Number, Bool, Text, Object, Alert };

template<typename Real>
struct SignalKMappedValue {
    const char* path = nullptr;
    SignalKMappedValueKind kind = SignalKMappedValueKind::Number;
    SignalKObjectKind object_kind = SignalKObjectKind::None;
    bool include_ais_navigation = true;
    bool include_pitch = true, include_roll = true, include_yaw = true;
    Real number{};
    // Set for latitude/longitude values; `coordinate` keeps full double precision
    // and takes precedence over `number` when serializing.
    bool has_coordinate = false;
    ship_data_model::Coordinate coordinate{};
    bool boolean = false;
    const char* text = nullptr;
    const ship_data_model::DeviceAlertReport* alert = nullptr; // a Signal K notification
    SourceId source_id = 0;
    uint64_t peer = 0;
    uint64_t last_update_us = 0;
};

} // namespace signalk_mini
