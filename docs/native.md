# Native C++ library

The [offline example](../examples/native/main.cpp) feeds NMEA lines and SeaTalk
and UBX bytes through the same typed store as the daemon. It requires C++17
and no event loop, sockets, device, JSON library or server. Each model uses
either float or double instrument values and double coordinates in degrees.
Field suffixes specify units (knots, metres, degrees and seconds). Supply
monotonic microseconds at receipt. Use one input object per byte stream.

## Build and install

```sh
cmake -S . -B offline -DSIGNALK_MINI_DAEMON=OFF
cmake --build offline
ctest --test-dir offline --output-on-failure
cmake --install offline --prefix "$PWD/prefix"
cmake -S examples/native -B consumer -DCMAKE_PREFIX_PATH="$PWD/prefix"
cmake --build consumer
```

The example consumer requests C++20. In an installed client use

```cmake
find_package(SignalKMini CONFIG REQUIRED COMPONENTS nmea0183 ubx)
target_link_libraries(chart PRIVATE SignalKMini::nmea0183 SignalKMini::ubx)
```

For source builds replace the find call with
`add_subdirectory(path/to/signalk-mini)` or use CMake FetchContent with a
pinned tag or revision. The daemon and example default off in a subdirectory.
A standalone Linux build defaults to the daemon, which also requires libconfig.
Use a fresh build directory when switching profiles.

| Target under SignalKMini:: | Public header | Dependencies |
|---|---|---|
| model | ship_data_model.hpp | C++17 |
| store | signalk_mini/model_store.hpp | model |
| seatalk | signalk_mini/seatalk_input.hpp | store |
| nmea0183 | signalk_mini/nmea0183_input.hpp | seatalk for tunneled frames, includes AIS |
| ubx | signalk_mini/ubx_input.hpp | store |
| n2k | signalk_mini/nmea2000_input.hpp | store |
| gpsd | signalk_mini/gpsd_input.hpp | store, ArduinoJson 7 |
| publishing | signalk_mini/publisher.hpp | store, ArduinoJson 7 |
| transport | signalk_mini/connector_runtime.hpp | Linux (pkg-config) or Windows (Libevent CMake config), libevent, all input targets |

Enable `SIGNALK_MINI_JSON` for GPSD and publishing or
`SIGNALK_MINI_TRANSPORT` for transport including GPSD. The daemon enables
both. Request optional targets as package components. JSON builds use an
existing ArduinoJson target or package, fetching 7.4.3 only if absent.
Set `FETCHCONTENT_SOURCE_DIR_ARDUINOJSON` to a local checkout for offline JSON builds.

## Source and licensing

Signal K Mini and the six local modules under `modules/` are licensed
under the [MIT License](https://github.com/bareboat-necessities/signalk-mini/blob/main/LICENSE).

The initial submodule manifest at 791cff8 identifies Bareboat Necessities'
pypilot-data-model, pypilot-nmea0183-connector and pypilot-event-loop.
Their copied sources entered this tree at b9b3b83 and have local changes.
SeaTalk, UBX and GPSD entered this tree at cfb9d96, cd70a37 and f35cfe3.

The NMEA 2000 input contains the
[NMEA2000 library](https://github.com/ttlappalainen/NMEA2000) by Timo Lappalainen
under the MIT License, see `modules/n2k/src/third_party/nmea2000`.
ArduinoJson is MIT licensed, libevent uses BSD-style terms and libconfig
uses LGPL terms. Retain the upstream notices and check the exact versions
distributed with an application.

See [navigation selection](navigation.md) and the optional [receive-only Signal K client](signalk-client.md).

## Client integration and redistribution review

For client-enabled C++20 consumption see [the chart adapter](../examples/native/chart.cpp).
It maps optional fields, source age and UTC independently using a small local
stand-in for the chart API. The [mapping helper](../examples/native/chart_mapping.hpp)
uses fresh numeric quality when available. Without it, a valid position
confirmed by an active RMC at the same epoch maps to a standard fix.
Heading changes leave the original position time and receipt intact.
Run `python3 ci/client.py` from the checkout to
build the C++17 client and exercise both installed and source C++20 targets.
The [client requirements](signalk-client.md) apply only with the client enabled.

**Bundling remains a separate maintainer decision.** Confirm the rights and
required notices for Mini and each copied module listed above, including
local modifications, before distributing BBN binaries. Record the applicable
grants or obtain authorization from the relevant rightsholders. For packaged
dependencies retain the MIT notices of ArduinoJson and the NMEA2000 library, the libevent copyright and
BSD-style terms, the libconfig LGPL materials when bundling the daemon,
and the curl copyright and permission notice when shipping libcurl. Inventory
the actual TLS, compression and other dependencies of the chosen libcurl
build and satisfy their respective terms. A successful SDK build or CI run
does not resolve this review.
