// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

// The NMEA2000 library. Include it only through this header: outside Arduino
// the library defines short macros such as F(), which must not reach our code.

#if defined(_MSC_VER) && !defined(__clang__)
#pragma push_macro("__attribute__")
#undef __attribute__
#define __attribute__(x)
#endif
#ifndef ARDUINO
#pragma push_macro("F")
#pragma push_macro("PROGMEM")
#pragma push_macro("pgm_read_byte")
#pragma push_macro("pgm_read_word")
#pragma push_macro("pgm_read_dword")
#undef F
#undef PROGMEM
#undef pgm_read_byte
#undef pgm_read_word
#undef pgm_read_dword
#endif

#include "../third_party/nmea2000/N2kMsg.h"
#include "../third_party/nmea2000/N2kTypes.h"
#include "../third_party/nmea2000/N2kMessages.h"
#include "../third_party/nmea2000/NMEA2000.h"
#include "../third_party/nmea2000/N2kGroupFunctionDefaultHandlers.h"

#ifndef ARDUINO
#pragma pop_macro("pgm_read_dword")
#pragma pop_macro("pgm_read_word")
#pragma pop_macro("pgm_read_byte")
#pragma pop_macro("PROGMEM")
#pragma pop_macro("F")
#endif
#if defined(_MSC_VER) && !defined(__clang__)
#pragma pop_macro("__attribute__")
#endif
