// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// Included before every NMEA2000 library source on MSVC, which has no
// __attribute__. The library uses it only to mark deprecated functions.

#pragma once

#define __attribute__(x)
