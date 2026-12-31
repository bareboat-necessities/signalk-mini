# Receive-only Signal K

Enable `SIGNALK_MINI_CLIENT=ON` for the optional `SignalKMini::client` target.
It needs ArduinoJson 7 and libcurl **8.14 or newer** built with WebSockets
and asynchronous DNS. The earlier 7.86 minimum used by some consumers
does not meet Mini's requirement. Debian uses pkg-config. Windows uses
CMake's `CURL::libcurl` target and the vcpkg `curl[websockets]` feature.
The client checks the loaded runtime before connecting. The offline SDK
does not discover or link libcurl. For installed use, request the `client` component. A
native process can keep `SIGNALK_MINI_DAEMON=OFF`. The client sends HTTP
GETs, a WebSocket upgrade and subscriptions. It has no equipment command or
delta transmit API.

```cpp
#include <signalk_mini/signalk_client.hpp>
using namespace signalk_mini;

// After successful curl_global_init(CURL_GLOBAL_DEFAULT)
NavigationState<double> nav;
ModelStore<double> store;
store.set_navigation(&nav);
SignalKInput<double> input(store, 200, 24);
SignalKEndpoint remote;
remote.discovery = "https://boat.example/signalk";
remote.paths = {"navigation.position", "navigation.headingTrue",
                "navigation.speedOverGround", "environment.depth.belowTransducer"};
SignalKClient<double> client(input, remote);
// On each I/O tick
client.poll();
```

Keep the owner objects alive and call curl_global_cleanup after destroying
all clients. Use the [snapshot handoff](navigation.md) with monotonic
microseconds from std::chrono::steady_clock. Call `poll()` frequently from the
owner thread. Each tick advances libcurl multi without waiting for discovery,
REST or the WebSocket upgrade. A completed REST response is decoded on that
thread. The default limit is 4 MiB per message and at most 32 WebSocket
reads per tick. There is no background writer. Each setup request has a
five-second timeout. Retry delay defaults to one second and is clamped to
10 ms through 60 s. Reconnection drops partial messages, repeats discovery
and REST and subscribes once on a fresh socket. Call `client.cancel()` on
the owner thread to stop permanently, including during setup. Destruction
also cancels. With a threaded DNS backend, libcurl may let an outstanding
system lookup finish independently of the closed handle. That lookup has
no access to the store. Keep the input and store alive until client shutdown. Inspect `failures()` for connection
failures and `input.rejected()` for rejected values.

Discovery reads the Signal K v1 endpoints at the configured URL. It requires
the same authority and matching TLS policy. To use separate servers, leave
discovery empty and supply both `api` (full model REST URL) and `stream`
(WebSocket URL). Set `bearer_token` from a secure credential source only
for trusted endpoints over HTTPS/WSS. The client does not follow redirects.
The default path list is a wildcard. Mini sends all subscribed vessel data
even with a narrower list. Selective servers receive the requested list.

The decoder supports the self position, fix loss, horizontal accuracy,
heading, course and speeds, wind, depth and offsets, and remote AIS contexts
identified by an MMSI. Self is resolved from REST and hello messages. JSON
null invalidates the corresponding source. Angles and speeds are converted
from radians and m/s into the model's degrees and knots. The decoder accepts
UTC Z timestamps, checks ten seconds of history and two seconds of future
skew by default, and requires timestamps on cached positions. A server that
re-stamps historical data without supplying measurement time can obscure
its age. Synchronize both clocks. Use `initial` and `delta` directly with
explicit monotonic and UTC clocks for offline replay.

For the own vessel, REST and deltas share one last accepted UTC timestamp
per source and quantity, bounded by the configured source limit. Older
values and nulls are rejected before they can change receipt age or emit
events. A null or reconnect keeps that timestamp. Equal timestamps on
scalar fields follow arrival order. Untimed values and nulls also follow
arrival order and leave the last UTC timestamp in place. Repeated position
epochs still follow the [fix selection rules](navigation.md).

Reserve a disjoint ID range per endpoint, here 200 through 223. IDs remain
assigned to the reported `$source` for the lifetime of the decoder. Without
it, the identity uses the label and optional `source.src` device identifier.
Identities longer than 127 bytes and excess sources are rejected.
Keep them distinct from locally configured connector IDs. Use
`input.label(id)` to inspect the origin. Remote fields participate in native
selection but are excluded from publisher queues and server snapshots.

## Received measurements

Self measurements include `navigation.magneticVariation`, `magneticDeviation`,
`rateOfTurn`, `attitude` (roll and pitch) and `verticalSpeed`, plus numeric
`navigation.gnss` fields `methodQuality`, `fixType`, `horizontalDilution`,
`horizontalAccuracy` and `satellites`. The decoder also accepts Mini's
method quality strings for codes 0 through 8, including `GNSS Fix` (1).
Angular values are radians on the wire.
Own rate of turn becomes degrees per second. Relative wind uses
`environment.wind.angleApparent` and `angleTrueWater`. The geographic paths
are `directionTrue` and `directionMagnetic`. Speeds use `speedApparent`
and `speedTrue`. See [measurement units and validity](navigation.md).

## Other vessels

Traffic is keyed by a nine-digit MMSI in `vessels.urn:mrn:imo:mmsi:...`.
The resolved self context, self MMSI and local AIS own-vessel MMSI are
excluded. Both initial REST leaves and deltas update the existing target
table. A missing field supplies no observation. A null clears only a field
owned by that source. Older UTC updates to that field are rejected, even
after a null. Untimed deltas follow arrival order. Position, dynamic and
static receipt clocks are independent. Static data cannot refresh a fix.
Remote motion is suppressed in REST and outgoing deltas even when a local
report supplied the target's coordinates.

| Path | Stored value |
|---|---|
| name, communication.callsignVhf, navigation.destination.commonName | Bounded vessel name, callsign and destination. Empty means unavailable |
| navigation.position | Latitude and longitude in degrees |
| navigation.speedOverGround | m/s to knots |
| navigation.courseOverGroundTrue, navigation.headingTrue | Radians to degrees |
| navigation.rateOfTurn | Radians/s to **degrees/minute** for AIS |
| navigation.state, navigation.status | AIS numeric status or recognized state text such as `moored` and `at anchor` |
| design.length.overall, design.beam | Overall length and beam in metres. Also accepts a length object with `overall` |
| design.aisShipType | Numeric ship type or an object containing `id` |
| sensors.ais.class, ais.class | A or B. Check `class_known` |
| sensors.ais.type, ais.type | `vessel`, `AtoN`, `SAR` or `baseStation`. Check `special_known` |

Other paths, unrecognized classifications, unavailable codes and malformed
coordinates supply no inferred values. The client does not derive antenna
offsets, draft or other dimensions from length or beam.
