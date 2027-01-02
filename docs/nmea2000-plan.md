# NMEA 2000 connector plan

Plan for issue #28: a native `protocol = "nmea2000"` connector in `modules/n2k`
for Linux, Windows and ESP32, covering SocketCAN, Actisense and Yacht Devices.

"Same cases as regular Signal K" is read here as the connection types and PGN
mappings of the Node Signal K server (`signalk-server`, `canboatjs`,
`n2k-signalk`). Those projects are Apache-2.0. We use them as the reference for
behavior and do not copy their code.

## Summary

- Use [ttlappalainen/NMEA2000](https://github.com/ttlappalainen/NMEA2000) (MIT)
  for fast-packet reassembly, address claim and heartbeat. Write the gateway
  formats, CAN drivers, PGN field parsing and model mapping ourselves.
- **Extend `ship_data_model` first.** `BatteriesData`, `ElectricalData` and
  `FluidsData` are empty, and propulsion holds one engine, so most non-navigation
  PGNs have nowhere to go. This needs no NMEA 2000 code and is useful by itself.
- The first version only receives. Transmit to the bus is a later phase and stays opt-in through
  `access.allow_tx`, which already defaults to `false`.

## Library

Version 4.25.1, commit `eecaea54bbbac0641d88d565f31ac9b9675cb0dd`.

| Checked | Result |
|---|---|
| GCC, C++17 | Builds. Two nodes over an in-memory bus claimed addresses and passed a 43-byte fast-packet 129029 with the coordinates intact |
| Windows, mingw-w64 | All library sources compile. Outside Linux and ESP32 it needs the application to supply `millis()` |
| Windows, MSVC (our CI compiler) | Fails as is: `__attribute__`, GNU `args...` macros and variable-length arrays. Passes in CI with adjusted copies that CMake makes in the build directory. `Seasmart.cpp` is left out |
| ESP32 driver (`NMEA2000_esp32`) | **Not usable.** It includes `driver/periph_ctrl.h`, removed in the ESP-IDF 6 that our pinned Arduino core 4.0.0 is built on |
| Arduino Library Manager | Not listed, so `depends=` cannot install it |
| Memory | `tNMEA2000` has no destructor and never frees its buffers. A node must be created once and kept |
| Releases | No git tags, so it can only be pinned by commit |

Because of the last two rows, and because the OpenWrt build is offline, vendor an
unmodified copy under `modules/n2k/src/third_party/` with its license and commit.
Our wrapper header neutralizes `__attribute__` around the include on MSVC only.

The library is `.cpp` files, while our modules are header-only. `SignalKMini::n2k`
therefore becomes our first compiled CMake target, and the exported package can no
longer claim `ARCH_INDEPENDENT`.

## Architecture

```text
CAN frames:  SocketCAN │ ESP32 TWAI │ YD RAW text
                └──────────┴────────────┘
                           ▼
              tNMEA2000 subclass (fast packet, address claim)
                           ▼
                        tN2kMsg ◄── complete messages: Actisense binary, N2K ASCII,
                           ▼                            $PCDIN, iKonvert
              modules/n2k decoder ──► ship_data_model
                           ▼
              Nmea2000Input (commit_fix, mark_changed) ──► publisher
```

The library asks for frames through the virtual methods `CANOpen`, `CANGetFrame`
and `CANSendFrame`, so each frame source is a small backend. Formats that already
carry whole messages skip that layer and go directly to the decoder.

| Location | Contents |
|---|---|
| `modules/n2k/src/n2k/` | Frame and message types, format codecs, library adapter, PGN decoder |
| `modules/async-event-loop/` | `LinuxCanStream` (SocketCAN descriptor on libevent), `ArduinoTwaiStream` (ESP-IDF `esp_twai.h`, ISR to queue) |
| `src/signalk_mini/nmea2000_input.hpp` | Model commit and change marking, like `UbxInput` |
| `connector_runtime.hpp`, `config.hpp`, `linux/config_loader.hpp` | New `can` transport and `nmea2000` settings |

Each bus device becomes its own `ReceiverId` peer, derived from its source address.
Two GPS units behind one gateway then stay separate sources, as they do in Signal K.
Peer 0 means "the connector", and 0 is also a valid NMEA 2000 address, so the peer is
stored as address + 1 and the label shows the real address. If an address claim
shows that a different device took the address, disconnect the old peer.

## Connections to support

| Signal K server type | Here: transport + `format` | Linux | Windows | ESP32 | Phase |
|---|---|:-:|:-:|:-:|:-:|
| `canbus` (SocketCAN) | `can` | ✓ | — | — | 3 |
| Built-in CAN (not in Node server) | `can` | — | — | ✓ | 4 |
| `ngt-1` (NGT-1, NGX-1) | `serial` + `actisense` | ✓ | ✓ | sketch¹ | 3 |
| `ydwg02` TCP, UDP | `tcp_client`, `udp` + `ydraw` | ✓ | ✓ | TCP only² | 3 |
| `ydwg02-usb` (YDNU-02) | `serial` + `ydraw` | ✓ | ✓ | sketch¹ | 3 |
| `w2k-1` ASCII, Actisense | `tcp_client` + `n2k_ascii`, `actisense` | ✓ | ✓ | ✓ | 3 |
| `$PCDIN`, `$MXPGN` in NMEA 0183 | existing NMEA 0183 connectors | ✓ | ✓ | ✓ | 6 |
| `ikonvert`, `navlink2` | `serial`, `tcp_client`, `udp` | ✓ | ✓ | TCP only² | 6 |
| `maretron-ipg`, `n2k-ip-gateway`, `canboat-csv` | `tcp_client` | on request | on request | on request | — |

¹ The configured serial connector on Arduino always uses `Serial`. A sketch can feed
`app.nmea2000()` from any UART, as the existing sketches do for NMEA 0183.
² `UdpListenerStream` is a stub on Arduino.

Windows has no SocketCAN, so it connects through gateways. Vendor CAN adapter SDKs
are out of scope.

```text
enabled = true;
label = "n2k-can0";
protocol = "nmea2000";
transport = "can";

access: { allow_rx = true; allow_tx = false; };
can: { interface = "can0"; };            # ESP32 uses tx_pin and rx_pin
nmea2000: { format = "can"; };           # can, actisense, ydraw, n2k_ascii
```

The interface must already be up at 250 kbit/s. The daemon does not configure it.
Reconnect backoff exists only for TCP clients today and is extended to CAN and serial,
so that an unplugged USB gateway recovers.

An NGT-1 must be told to forward all PGNs before it sends anything useful. That writes
to the gateway, not to the bus, so it is allowed when `allow_tx = false`.

## Ship data model

Existing conventions stay: unit suffix in the name, `Stamped<T>` values, no heap in
the parser path. NMEA 2000 "not available" values never overwrite a field.

### New instance tables

A bounded `InstanceTable<Record, Capacity>` holds records keyed by instance, and by
type for tanks. Each value keeps its owner (source and peer) and whether it changed
since the last publish. A full table rejects new instances and counts them.

| Record | Fields | PGNs | Signal K prefix | Capacity native / ESP32 |
|---|---|---|---|---|
| `EngineData` | speed rpm, boost pressure, trim; oil pressure and temperature, coolant temperature and pressure, alternator voltage, fuel rate and pressure, run time, load, torque, status bits | 127488, 127489 | `propulsion.<id>` | 8 / 2 |
| `TransmissionData` (in engine) | gear, oil pressure and temperature, status bits | 127493 | `propulsion.<id>.transmission` | |
| Engine trip (in engine) | fuel used, average, economy, instantaneous economy | 127497 | `propulsion.<id>.trip` | |
| `BatteryData` | voltage, current, temperature, state of charge and health, time remaining, ripple, nominal voltage, capacity, chemistry | 127506, 127508, 127513 | `electrical.batteries.<n>` | 16 / 4 |
| `ChargerData` | operating state, mode, enabled, equalization | 127507, 127510 | `electrical.chargers.<n>` | 8 / 2 |
| `InverterData` | operating state, enabled, AC output | 127504, 127509, 127511 | `electrical.inverters.<n>` | 8 / 2 |
| `AcPhaseData` | voltage, current, frequency, real and reactive power, power factor | 127503, 127504 | `...phase.<A,B,C>` | 3 per record |
| `DcSourceData` | voltage, current | 127751 | `electrical.dc.<n>` | 8 / 2 |
| `SwitchBankData` | 28 switch states | 127501 | `electrical.switches.bank.<n>` | 8 / 2 |
| `TankData` | type, level, capacity | 127505 | `tanks.<type>.<n>` | 16 / 6 |
| `ZoneEnvData` | temperature, humidity, pressure, set temperature | 130312–130314, 130316 | `environment.inside.<zone>` and others | 16 / 6 |

Measured in phase 1: the ESP32 tables take 3.8 KB, with one AC bus on ESP32, and
16 KB of flash. The firmwares now use 59% and 71% of the application partition.

The current `propulsion.revolutions` (RPM sentence and SeaTalk) stays as it is and
keeps publishing `propulsion.main`, so existing clients see no change.
NMEA 2000 engines use `propulsion.port`, `starboard` or the instance, as
`n2k-signalk` does.

### New scalar fields

| Area | Fields | PGNs |
|---|---|---|
| GNSS | magnetic course over ground, GNSS type, integrity | 129026, 129029 |
| Sea | water speed reference type, transducer to keel | 128259, 128267 |
| Environment | outside humidity source, wind chill, heat index | 130310–130316 |
| Steering | rudder instance, trim tabs | 127245, 130576 |
| Motion | yaw, heave | 127257, 127252 |
| AIS | altitude, draft, ETA, antenna offsets | 129038–129041, 129793–129798, 129809, 129810 |
| `SensorSource` | `nmea2000` | all |

### Publishing instance data

`ModelField` maps to one fixed path, and the per-source value table compares path
pointers, so neither can express `batteries.3`. AIS already solves this: one
`ModelField` plus a slot in the change queue. Generalize that:

1. Add one `ModelField` per table and let `mark_changed` take a slot.
2. Add an instance delta writer that builds the path in a stack buffer and sends only
   the changed fields.
3. Extend the current-value snapshot, full-model writer, REST traversal and
   disconnect handling to walk the tables.

If two devices report the same instance, the newest value wins. Publishing both under
Signal K `values` for instance paths is left for later.

## PGN coverage

We parse all fields ourselves. The library parses 44 of the 64 PGNs that
`n2k-signalk` has a numbered mapping for, and it does not recognise the "error" and
"reserved" codes. Separate code also lets the library build the test messages.

1. **Navigation** (phase 2): 126992, 127245, 127250, 127251, 127257, 127258, 128259,
   128267, 128275, 129025, 129026, 129029, 129283, 129284, 129539, 129540, 130306,
   130310, 130311, 129291, 130577.
2. **Engines, power, tanks, environment** (phase 2): the PGNs in the table above.
3. **AIS** (phase 2): 129038–129041, 129793, 129794, 129798, 129801, 129802, 129809,
   129810. Both protocols share the target update logic.
4. **Later** (phase 6): 127750 converters, 129285 route, 126983 and 126985 alerts,
   129808 DSC, 127237 heading to steer, J1939 engine PGNs, and the autopilots of
   Raymarine and Simrad. Left out: 130567 watermakers, Raymarine and Simrad alarms,
   Fusion and other Navico PGNs.

Points that need explicit tests:

- 130306 wind has five references. Apparent, true relative to the boat or water, and
  true or magnetic north each go to a different field.
- A positive 128267 offset is transducer to surface. A negative one is to keel.
- 129025 has no time and no fix status. It must not revive a fix that 129029 declared
  lost, and it must share that device's receiver identity.
- 127250 heading and 129026 course may be true or magnetic.
- Fast-packet PGNs unknown to the library must be registered, or YD RAW and CAN
  reassembly drops them.

Phase 3 publishes after each message rather than after each read. The publisher
skips a position that another device's message replaced before it was sent.

## Phases

Each phase is one or more pull requests and leaves all platforms building.
All are merged: phases 1 (#97), 2 (#98), 3 (#99), 4 (#100), 5 (#101) and 6 (the
connection formats in #102, the later PGNs in #103). Tests with real devices are
still to do.

NMEA 2000 messages are only stored in the data model. Signal K subscribers get their
updates from the model, as with every other input; nothing is converted directly.

Phase 5 sends through CAN interfaces only. A program decides what to send; the
server does not turn Signal K values into PGNs. Sending through gateways is open.

Phase 4 uses our own stream over the `esp_twai_onchip.h` driver of ESP-IDF. The
firmware grew by 62 KB, to 62% of flash on ESP32-S3 and 75% on AtomS3R, so there
is no build switch. It ran in Espressif's emulator; a real bus is still to do.

| # | Work | Done when |
|---|---|---|
| 1 | Data model: instance tables, new scalars, slots, publishing, REST | Tests publish two engines and several batteries and tanks; existing output is unchanged; ESP32 size measured |
| 2 | Vendored library, `modules/n2k` decoder, `Nmea2000Input`, shared AIS logic | Decoder tests pass from captured messages on GCC, MSVC and ESP32 builds |
| 3 | Linux and Windows connectors: SocketCAN, Actisense, YD RAW, N2K ASCII; config and docs | Runtime tests replay each format over TCP, UDP or a pseudo-terminal through to Signal K deltas |
| 4 | ESP32 TWAI backend, pins in the sketches, CI | Firmware builds for both boards; checked on a real bus |
| 5 | Transmit: node mode, address claim, product information, heartbeat, sending PGNs | Two nodes exchange data on a virtual bus; nothing is sent when `allow_tx = false` |
| 6 | iKonvert, NavLink2, `$PCDIN`, `$MXPGN`, later PGNs | Per-format and per-PGN tests |

## Testing

- **Decoder:** build messages with the library's `SetN2k*` functions, plus real
  captures. Messages built by the same library cannot reveal a shared mistake, so
  captures are compared with the results of `n2k-signalk`. Phase 2 did this locally
  with the captures and generated messages for most PGNs; it is not part of CI.
- **Streams:** split input at every byte, lost and reordered fast-packet frames, bad
  checksums, oversized lengths and two devices interleaved.
- **CAN:** an in-memory bus always runs. Add a `vcan` test that is skipped where the
  kernel module is missing.
- **Hardware:** CI cannot prove NGT-1, YDWG-02, SocketCAN adapter or ESP32 transceiver
  behavior. Each needs one check on a real bus.

## Risks

| Risk | Response |
|---|---|
| ESP32 flash and RAM | The library is about 110 KB of code on x86-64 before unused parts are removed. Record firmware size in phases 1, 2 and 4, and disable the connector at build time if needed |
| ESP32 limits of 8 `FixHistory` receivers and 8 source values | Only devices that send a position use `FixHistory`. Report overflow and raise limits only if measured |
| A faulty transmitter can disturb a boat's bus | Transmit is separate, opt-in and last |
