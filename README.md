# signalk-mini

Lightweight low-latency C++ Signal K mini server for Arduino, Linux and Windows.

[Latest release](https://github.com/bareboat-necessities/signalk-mini/releases/latest) • [Installation and CI](docs/binaries.md) • [Runtime checks](docs/runtime-checks.md)

This stage vendors only source trees from the uploaded modules:

- `modules/async-event-loop/src`
- `modules/nmea0183/src`
- `modules/data-model/src`
- `modules/seatalk/src`
- `modules/ubx/src`
- `modules/n2k/src`, which contains the [NMEA2000 library](https://github.com/ttlappalainen/NMEA2000) by Timo Lappalainen

The main project code is split under `src/signalk_mini/`.

The mini server base is in `signalk_mini/server.hpp`. It has one event loop, one mandatory main Signal K TCP server, connector configuration, runtime connection registries, backpressure handling, NMEA line input, typed model updates, and Signal K delta publishing.

`MiniSignalKServer` in `signalk_mini/server.hpp` owns the event loop, typed model store and publisher, validates configuration, and delegates to:

- `signalk_stream_server.hpp`: Signal K TCP and WebSocket stream listeners, hello, subscribe handling, current-value snapshots and delta fan-out
- `signalk_http.hpp`: read-only HTTP endpoints on the WebSocket listener (root page, discovery, REST API)
- `connector_runtime.hpp`: configured connectors, transports, reconnect backoff, protocol input and SeaTalk transmit

Project direction:

- strongly typed internal data model, not Signal K as store
- Signal K as an output adapter layer
- `template<typename Real>` through core paths
- unit suffixes preserved in data model field names
- latitude/longitude always stored as `double` (`ship_data_model::Coordinate`), even when `Real` is `float`
- ArduinoJson v7 at the JSON/protocol boundary
- Linux daemon configuration uses libconfig `.conf`, not JSON

## Naming

Connectors are configuration entries. They describe a protocol plus transport, such as `nmea0183` over `udp`.

Connections are runtime objects. One connector can create zero, one, or many runtime connections. For example, one TCP server connector can accept many TCP connections. UDP listeners do not create TCP-style connections; they receive datagrams on a socket.

Connector config is separated into common connector identity, access flags, protocol-specific settings, and transport-specific settings. For example, NMEA0183 checksum settings belong to the NMEA0183 protocol block, while UDP listen host/port belong to the UDP transport block.

Signal K delta source labels are resolved from the connector that produced a model change when possible. Direct sketch-owned input falls back to the publisher source label.

## Defaults

The built-in default connector listens for NMEA0183 UDP datagrams on all local interfaces:

```text
protocol = "nmea0183";
transport = "udp";
listen_host = "0.0.0.0";
listen_port = 10110;
```

Port `10110` is the de facto NMEA0183-over-IP port used for NMEA0183 navigational data over TCP or UDP. Binding to `0.0.0.0:10110` receives packets sent directly to the host and ordinary IPv4 broadcast packets reaching that interface.

## Linux config

Default config discovery when no explicit config is provided:

```text
~/.signalk-mini/signalk-mini.conf
/etc/signalk-mini/signalk-mini.conf
```

If neither file exists, the Linux binary attempts to create a default config at:

```text
~/.signalk-mini/signalk-mini.conf
```

Example:

```text
examples/linux/signalk-mini.conf
```

The config has one mandatory main Signal K server and optional connectors. Each connector combines protocol plus transport, for example:

```text
enabled = true;
label = "nmea0183-udp-10110";
protocol = "nmea0183";
transport = "udp";

access: {
  allow_rx = true;
  allow_tx = false;
};

nmea0183: {
  validate_checksum = false;
};

udp: {
  listen_host = "0.0.0.0";
  listen_port = 10110;
  allow_broadcast = true;
};
```

or:

```text
enabled = true;
label = "nmea0183-serial";
protocol = "nmea0183";
transport = "serial";

access: {
  allow_rx = true;
  allow_tx = false;
};

nmea0183: {
  validate_checksum = true;
};

serial: {
  device = "/dev/ttyUSB0";
  baud = 4800;
};
```

For NMEA0183, omitted `validate_checksum` defaults by transport:

- `serial`: `true`
- `tcp_client`, `tcp_server`, `udp`: `false`

Implemented NMEA0183 transports in this stage:

- `udp`
- `tcp_client`
- `tcp_server`
- `serial`

## UBX GNSS connectors

Native u-blox UBX input is available with `protocol = "ubx"` over `serial`, `tcp_client`, `tcp_server`, or `udp`. The initial implementation is receive-only and accepts NAV-PVT, NAV-DOP, NAV-SAT, MON-VER, ACK-ACK, and ACK-NAK messages. It applies complete values directly to the typed GNSS model; raw frames are not retained.

```text
enabled = true;
label = "ublox-main";
protocol = "ubx";
transport = "serial";

access: {
  allow_rx = true;
  allow_tx = false;
};

ubx: {
  configure_receiver = false;
};

serial: {
  device = "/dev/ttyACM0";
  baud = 115200;
};
```

TCP client connectors use bounded reconnect backoff by default. The policy can be configured for NMEA0183, SeaTalk 1, or UBX TCP clients:

```text
reconnect: {
  enabled = true;
  initial_delay_ms = 1000;
  maximum_delay_ms = 30000;
};
```

## Native GPSD connector

Native GPSD input is available on Linux with `protocol = "gpsd"` and `transport = "tcp_client"`. The connector sends the GPSD JSON WATCH command after each connection, parses newline-delimited reports incrementally, and automatically re-subscribes after reconnecting.

Supported reports:

- `VERSION` for daemon/protocol diagnostics
- `TPV` for fix mode, UTC date/time, position, MSL/HAE altitude, speed, track, climb, and error estimates
- `SKY` for DOP and bounded satellite observations
- `GST` for position error estimates
- `WATCH`, `DEVICE`, and `DEVICES` for session state

```text
enabled = true;
label = "gpsd-main";
protocol = "gpsd";
transport = "tcp_client";

access: {
  allow_rx = true;
  allow_tx = false;
};

tcp_client: {
  host = "127.0.0.1";
  port = 2947;
};

gpsd: {
  device = "/dev/ttyACM0";
  include_sky = true;
  include_gst = true;
};

reconnect: {
  enabled = true;
  initial_delay_ms = 1000;
  maximum_delay_ms = 30000;
};
```

The optional `device` filter keeps one connector mapped to one logical GPS source. Leave it unset for a single-device GPSD daemon. GPSD reports are parsed into the typed GNSS model; raw JSON is not retained. Oversized or malformed records are discarded without corrupting the following report.

## NMEA 2000 connectors

NMEA 2000 input is available on Linux, Windows and [ESP32](#nmea-2000-on-esp32) with `protocol = "nmea2000"`. By default it only listens: it sends nothing to the bus and does not claim an address. See [below](#sending-to-nmea-2000) for sending. `nmea2000.format` says what the connection carries:

| `format` | Typical device | `transport` |
|---|---|---|
| `can` | SocketCAN interface on Linux, built-in controller on ESP32 | `can` |
| `actisense` | Actisense NGT-1, W2K-1 in its binary mode | `serial` (115200 baud), `tcp_client`, `udp` |
| `ydraw` | Yacht Devices YDNU-02, or YDEN-02 and YDWG-02 in RAW mode | `serial` (38400 baud), `tcp_client`, `udp` |
| `n2k_ascii` | Actisense W2K-1 in N2K ASCII mode | `tcp_client`, `udp`, `serial` (115200 baud) |
| `ikonvert` | Digital Yacht iKonvert in RAW mode | `serial` (230400 baud), `tcp_client`, `udp` |
| `navlink2` | Digital Yacht NavLink2 in RAW mode; the same format as `ikonvert` | `tcp_client`, `udp` |

```text
enabled = true;
label = "n2k";
protocol = "nmea2000";
transport = "can";

access: {
  allow_rx = true;
  allow_tx = false;
};

nmea2000: {
  format = "can";
};

can: {
  interface = "can0";
};
```

Set up the CAN interface before the server uses it, with `ip link set can0 up type can bitrate 250000` or systemd-networkd. Network gateways are set to one of these formats on their own web page.

Every device on the bus is a source of its own: the label `n2k-35` stands for the device at address 35 of connector `n2k`. When a device gives up its address, or the connection is lost, its values go away.

A serial or CAN device that is missing at start, or unplugged later, is opened again as soon as it returns, with the delays of the `reconnect` block. An NGT-1 is told to pass on all messages, and a YDNU-02 to use RAW mode. An iKonvert or NavLink2 that is not on the bus is told to go there (`$PDGY,N2NET_INIT,ALL`); it then claims an address of its own, as the other gateways do without being told. Over `udp` the server sends it nothing. Batteries, engines, tanks and similar devices are published by instance, such as `electrical.batteries.0.voltage`.

### NMEA 2000 in NMEA 0183 sentences

Some gateways and multiplexers put NMEA 2000 messages between their NMEA 0183 sentences. An `nmea0183` connector reads them from `$PCDIN` (a complete message) and `$MXPGN` (one CAN frame) on all its transports, without any setting. The devices are sources of their own here, too: `mux-n2k-35` is the one at address 35 behind connector `mux`, and `mux-2-n2k-35` if sender 2 of a connector with several senders reports it.

`$MXPGN` is read with the last byte of the frame first, as ShipModul MiniPlex writes it. Actisense gateways do the same from firmware 3.121; update older ones, or use another format, because their `$MXPGN` data would give wrong values.

Besides navigation, engines, electrical systems, tanks, environment and AIS, these messages are understood:

- **Alerts** (126983 and 126985) become Signal K notifications, `notifications.nmea.<type>.<category>.<system>.<id>`. An alert whose text has not been heard yet is published with its number.
- **DSC calls** of a VHF radio (129808) go where those of NMEA 0183 go, `notifications.dsc`.
- **Active route** (129285): the names of the route and of the two waypoints of the current leg.
- **Combined chargers and inverters** (127750): `electrical.converters.<connection>`.
- **Autopilots**: the heading to steer (127237), and the state, target heading and target wind angle that Raymarine (65345, 65359, 65360, 65379, 126720) and Simrad (65305, 65341) pilots report.
- **SAE J1939 engines** at the addresses 0 and 1, which become the engines 0 and 1: speed, load, torque, temperatures, pressures, fuel rate, alternator voltage and hours.

### Sending to NMEA 2000

A `can` connector with `allow_tx = true` makes the server a device of its own on the bus. It claims an address, tells other devices who it is when they ask, and sends a heartbeat every minute. It does not send Signal K values by itself: a program that contains the server decides what to send. Sending through gateways (`serial`, `tcp_client`, `udp`) is not available; `allow_tx` is an error there.

```text
access: {
  allow_rx = true;
  allow_tx = true;
};

nmea2000: {
  format = "can";
  address = 110;       # wanted address, 0 to 251
  unique_number = 0;   # 1 to 2097151, or 0 for one made from the names
};
```

If another device has the address, the server takes the next free one. Two devices on one bus must not have the same `unique_number`. With 0 it is made from `identity.self`, the server name and the connector label, so give two servers on one bus different labels or numbers.

`transmit_nmea2000()` sends a message. The `SetN2k...()` functions of the [NMEA2000 library](https://github.com/ttlappalainen/NMEA2000), which is included, fill it:

```cpp
#include <n2k/library.hpp>

tN2kMsg message;
SetN2kPGN127508(message, /*instance*/ 1, /*volts*/ 12.6, /*amperes*/ 3.2, /*kelvin*/ 293.15);
if (!app.transmit_nmea2000(message)) { /* not sent */ }
```

It returns false, and sends nothing, without `allow_tx`, in the first half second until the address is claimed, and while too many earlier messages still wait for the bus. `app.nmea2000_address(connector)` is the current address, or `n2k::NoAddress`. Messages that the bus does not take within a second are dropped, so that old values do not arrive later.

Other devices may act on what you send. The server identifies itself with manufacturer code 2046, which belongs to no manufacturer, and is not certified by NMEA. Try it on a bench before you use it on a boat, and do not rely on it for steering or other safety functions.

## Signal K typed-model projection

Signal K values are projected directly from `DataModel<Real>`. The server does not retain a second JSON tree and does not cache serialized value strings. A `SignalKTypedModelView` reads the current `Stamped<T>` values and compact source/presence metadata, then serializers build bounded deltas or a caller-supplied full-model buffer on demand.

Replace the example `identity.self` UUID with a stable UUID for the vessel, or use a valid `vessels.urn:mrn:imo:mmsi:<mmsi>` context. The built-in UUID is only a syntactically valid development default.

Core object-valued paths are emitted in schema form:

- `navigation.position` is one object containing `latitude`, `longitude`, and optional `altitude`.
- `navigation.attitude` is one object containing available `roll`, `pitch` and `yaw` values in radians.
- `navigation.datetime` is one ISO-8601 UTC string.
- AIS targets are published under separate `vessels.urn:mrn:imo:mmsi:<mmsi>` contexts rather than under `vessels.self.navigation.ais.targets`.

`SignalKMiniApp::write_full_model(dst, capacity)` serializes a current full-model view directly from the typed store. The caller owns the output buffer. Live current-value snapshots use the normal bounded publisher buffer and do not consume the model-change queue.

## Delivery to slow clients and memory use

Every delta is built in one fixed JSON buffer (384 bytes on ESP32, 1 KB on Linux). When the next value does not fit, the current delta is sent and a new one starts; an object too large for an empty delta is sent member by member under sub-paths, and text that still cannot fit is shortened (`truncated_value_count`).

A frame is written to a client only if it fits whole into that client's transmit buffer, so a client never receives part of a delta. A client that cannot take a delta is skipped and caught up from the typed model as it drains: it receives the current values, not a backlog. It keeps receiving live deltas that fit meanwhile. The initial snapshot uses the same path, so it is not limited by the transmit buffer. A client whose queued output does not drain at all for `publisher.stalled_client_timeout_ms` (default 15000; 0 disables) is disconnected. `signalk.max_client_queue_bytes` lowers the bytes queued per client below the backpressure high-water mark (768 bytes on Arduino, 32 KiB on Linux, which 0 uses).

Per-client RAM for this is 16 bytes; no per-client queue of deltas is kept. Diagnostics: `stream_catch_up_count()`, `stalled_client_close_count()`, `dropped_publish_count()`.

WebSocket clients receive current values after hello by default. Add `?subscribe=none` to suppress the initial snapshot. Raw TCP clients receive the current typed snapshot when they send the existing subscribe-all request. `publisher.current_value_timeout_ms` can exclude stale values; `0` retains the latest valid typed value indefinitely.

## Read-only Signal K REST API

When the HTTP/WebSocket listener is enabled, the server advertises and serves a minimal read-only Signal K v1 REST API at:

```text
/signalk/v1/api/
```

The API root returns the current full Signal K document. The model can also be traversed by path, for example:

```text
/signalk/v1/api/version
/signalk/v1/api/self
/signalk/v1/api/sources
/signalk/v1/api/vessels
/signalk/v1/api/vessels/self/navigation
/signalk/v1/api/vessels/self/navigation/position
```

`vessels/self` is a REST alias for the stable vessel key configured by `identity.self`; the actual UUID- or MMSI-based key is also accepted. Unknown or currently unavailable paths return `404`. The API is intentionally read-only, and methods other than `GET` return `405 Method Not Allowed`.

REST responses are generated directly from the typed model. The server first counts the selected JSON representation, and when the response fits the client's transmit buffer it sends a `Content-Length` header and streams the same typed projection through a small fixed buffer. It does not retain a second Signal K tree or allocate a complete response body.

A response larger than the client's transmit buffer (on ESP32 the full model is much larger than the 1 KB TCP buffer) is resumed as the client drains. Each pass regenerates the response from the typed model and skips what was already sent, resuming at leaf values, so a value that changed in between is sent as its newer value. Such responses have no `Content-Length` and end when the connection closes. If a value appears or expires in the part already sent, the response is aborted rather than sending invalid JSON. Up to one resumed response at a time on Arduino and four on Linux; further large requests get `503` with `Retry-After`.

When two or more sources report the same path (for example two GPS receivers), REST adds a Signal K `values` object with each source's latest value, keyed by source ref (`connector0`, `connector1`, ...). Each source's deltas carry that source's own value. A path becomes multi-source the first time a second source overwrites it, so the first source's entry appears with its next update. The table holds 8 entries on Arduino (32 bytes each) and 32 on Linux; the oldest is replaced when full.

## Minimal Signal K subscribe-all

The main Signal K TCP server sends a hello line immediately after a client connects. Deltas are not sent to that client until it sends a minimal subscribe-all line.

signalk-mini streams everything or nothing; it does not implement per-path Signal K subscriptions. To receive all deltas, send one line after reading hello:

```text
{"subscribe":"all"}\r\n
```

Also accepted:

```text
subscribe all\r\n
subscribe\r\n
*\r\n
```

A Signal K unsubscribe message (`{"context":"*","unsubscribe":[{"path":"*"}]}`, or a line starting with `unsubscribe`) stops the stream for that connection.

After subscribing, the server publishes all model-change deltas for that connection. It also publishes a server clock delta once per second so a client can verify that the connection is alive even when no NMEA0183 or SeaTalk data is arriving.

The clock is stored internally in the typed model as:

```text
model.comm.server.clock_s
```

It is published on the Signal K TCP stream as:

```text
communication.server.clock
```

Example session with `nc`:

```bash
nc 127.0.0.1 20223
```

Expected first line from the server:

```json
{"name":"signalk-mini","version":"1.8.2","self":"vessels.urn:mrn:signalk:uuid:00000000-0000-4000-8000-000000000001","roles":["master","main"],"timestamp":"2026-07-18T06:00:00.000Z"}
```

Then type or send:

```text
{"subscribe":"all"}
```

Expected clock delta shape:

```json
{"context":"vessels.urn:mrn:signalk:uuid:00000000-0000-4000-8000-000000000001","updates":[{"timestamp":"2026-07-18T06:00:00.000Z","source":{"label":"signalk-mini"},"values":[{"path":"communication.server.clock","value":1760000000}]}]}
```

One-shot shell example that subscribes and prints deltas:

```bash
printf '{"subscribe":"all"}\r\n' | nc 127.0.0.1 20223
```

Python example that reads hello, subscribes, and prints clock deltas:

```python
import json
import socket

with socket.create_connection(("127.0.0.1", 20223)) as s:
    f = s.makefile("rw", newline="\n")
    hello = json.loads(f.readline())
    print("hello:", hello)

    f.write('{"subscribe":"all"}\r\n')
    f.flush()

    while True:
        msg = json.loads(f.readline())
        for update in msg.get("updates", []):
            for value in update.get("values", []):
                if value.get("path") == "communication.server.clock":
                    print("server clock:", value.get("value"))
```

## Arduino / MCU strategy

On MCU targets, board-specific sketch code owns hardware I/O for now. The core app owns the Signal K TCP server, the typed model, and delta publishing. The sketch polls UART/I2C/pins or other board APIs and feeds the typed protocol facade directly, for example:

```cpp
app.nmea0183().feed_line(line, signalk_mini::SourceId(1), micros(), true);
app.ubx().feed_octets(bytes, length, signalk_mini::SourceId(2), micros());
```

Use `make_sketch_owned_io_config(...)` for this mode. It disables configured core connectors by setting `connectors = nullptr` and `connector_count = 0`, while keeping the Signal K TCP server and publisher enabled.

### NMEA 2000 on ESP32

The CAN controller in the ESP32 (TWAI) receives NMEA 2000 through a CAN transceiver. Arduino core 4.0.0 is used in CI; a core without the `esp_twai_onchip.h` driver reports the connector as unsupported. Both example sketches have the connector, off by default. To turn it on, put these lines in `signalk_atoms3r_wifi_secret.h` or `signalk_esp32s3_wifi_secret.h` next to the sketch:

```cpp
#define SIGNALK_N2K_CAN 1
```

For other pins than these defaults, also define `SIGNALK_CAN_TX_PIN` and `SIGNALK_CAN_RX_PIN` there.

| Sketch | Default TX, RX | Transceiver |
|---|---|---|
| AtomS3R | 5, 6 | M5Stack Atomic CAN Base |
| ESP32-S3 | 4, 5 | any transceiver with 3.3 V logic; choose free pins of your board |

TX goes to TXD of the transceiver and RX to its RXD. In a sketch of your own, use `make_nmea2000_can_connector(rx_pin, tx_pin)`:

```cpp
const signalk_mini::ConnectorConfig connectors[] = {signalk_mini::make_nmea2000_can_connector(6, 5)};
config.connectors = connectors;
config.connector_count = 1;
```

- The controller is in listen-only mode unless the connector has `access.allow_tx = true`: it sends nothing, not even the acknowledge bit. A frame that no other device acknowledges is not received, so a test on the bench needs at least two other devices on the bus.
- An NMEA 2000 network has its own terminators. Do not add one at the transceiver.
- 256 frames are buffered, about 140 ms of a full bus, while the sketch does other work. `app.nmea2000_message_count()` counts messages, and `app.nmea2000_error_count()` frames that came when this buffer was full. Both also count `$PCDIN` and `$MXPGN`.
- The gateway formats work over `tcp_client`. `udp` and `serial` are not available for NMEA 2000 on ESP32.
- To [send](#sending-to-nmea-2000), copy the connector, set `access.allow_tx = true` in the copy and call `app.transmit_nmea2000(message)`. After too many errors the controller leaves the bus, and the connector opens it again with the delays of its `reconnect` settings.
- A model on ESP32 holds 2 engines, 4 batteries and 6 tanks.

### Other connectors

The AtomS3R sketch uses sketch-owned input for NMEA 0183. Core UDP/TCP/serial connector runtime support is still Linux-first; Arduino WiFi TCP serving is enabled for the main Signal K server, but Arduino UDP listener connectors are not enabled by the core connector abstraction yet.

## Build

```bash
cmake -S . -B build
cmake --build build --parallel
ctest --test-dir build --output-on-failure --parallel "$(nproc)"
```

CMake options used by CI:

- `-DSIGNALK_MINI_STRICT_WARNINGS=ON`: build with `-Wall -Wextra -Werror`
- `-DSIGNALK_MINI_SANITIZE=ON`: build with AddressSanitizer and UndefinedBehaviorSanitizer

Linux build dependencies: libevent, libconfig, pkg-config.

Default TCP/UDP ports:

- Signal K TCP server: `20223`
- NMEA0183 UDP listener: `0.0.0.0:10110`

### AIS traffic and streams

Use a different source ID for each input and pass a stable peer ID as the last
argument to `Nmea0183Input::feed_line` for multiplexed inputs. Call
`disconnect(source, peer)` before reusing a peer ID. The daemon does this
for TCP and distinguishes IPv4 UDP senders by address and port.

Desktop traffic storage grows on demand up to `SIGNALK_MINI_AIS_CAPACITY`
(default 4096). Set this compile definition consistently across translation
units. Arduino or `SIGNALK_MINI_FIXED_AIS` uses 16 inline slots. Read a
target by `table.find(mmsi)` (negative means absent), then index
`table.targets`. Use `slots()` for iteration. References can be invalidated
on the next input. Use `touch(mmsi, now_us)` for indexed insertion.
Set `table.observer` and `table.context` for synchronous update, stale,
expiry and eviction callbacks. Avoid reentry. Call
`ais_mark_targets_stale_older_than` and `ais_expire_targets_older_than`
with monotonic cutoffs appropriate to the application. Position age and
static report age are independent. On desktop, each target retains the latest
type 12/14 safety text (up to 95 characters), its source, monotonic receipt
time and destination (zero for broadcast). This is received text, not proof
of distress. Type 21 records virtual aid status. Types 5 and 24B populate
length and beam in metres from paired offsets or dimensions-only reports, excluding auxiliary craft
mother ship IDs. An unavailable coordinate leaves quality flags with the
previous fix. VDO updates the own vessel separately.

See the [native C++ library guide](docs/native.md) for offline parsing and CMake targets.

## License

Signal K Mini and its local modules are licensed under the [MIT License](LICENSE).

Copyright (c) 2026 Mikhail Grushinskiy
