# Receive-only Signal K

Enable `SIGNALK_MINI_CLIENT=ON` for the optional `SignalKMini::client` target.
It needs ArduinoJson 7 and a pkg-config visible libcurl 8.14 or newer with
WebSockets enabled. For installed use, request the `client` component. A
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
microseconds from std::chrono::steady_clock. Connection setup runs on the
I/O thread with a five-second timeout per request. Poll frequently for
nonblocking data and retries. A failed session repeats discovery, initial
state and subscription after `retry_us`. Inspect `failures()` for connection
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

Reserve a disjoint ID range per endpoint, here 200 through 223. IDs remain
assigned to the reported source label for the lifetime of the decoder.
Keep them distinct from locally configured connector IDs. Use
`input.label(id)` to inspect the origin. Remote fields participate in native
selection but are excluded from publisher queues and server snapshots.
