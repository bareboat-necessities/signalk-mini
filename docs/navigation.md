# Selecting navigation measurements

Attach the optional state before feeding inputs. Use distinct source IDs for
independent receivers, including GPSD devices. The store borrows the state.
Declare it before the store or detach with `set_navigation(nullptr)`.

```cpp
using namespace signalk_mini;
NavigationState<double> selection;
ModelStore<double> store;
store.set_navigation(&selection);
selection.set_priority(10, 100);
selection.set_priority(11, 50);
selection.set_freshness(Quantity::Position, 3000000);
selection.set_recovery(1000000);
// On each I/O tick, including ticks without new input
const auto frame = store.snapshot(monotonic_microseconds);
const auto& position = frame[Quantity::Position];
if (position.valid) draw(position.value, position.longitude_deg);
```

One I/O thread owns all input, store, selection, event, and publisher calls.
Pass a **copy** of the returned snapshot over a synchronized queue or a
mutex-protected mailbox to the UI. Never share references into a mutable
model across threads. Copy AIS records by MMSI before handing them off.
Call `frame.changed(q, previous)` for the selected measurements. Keep a
separate uint64_t cursor initialized to zero for each event consumer on the
I/O thread. `selection.events_since(cursor, callback)` advances only that
cursor and returns the number missed. Copy events in the callback and avoid
reentering the store. The publisher continues to drain its own change queue
and output per-source values. Selection does not rewrite that history.

Higher priority wins, then the most recently recorded value. Each quantity
expires independently after five seconds by default. Recovery delays switching
away from a healthy incumbent until a challenger has remained available for
the configured interval. Loss or disconnect allows immediate fallback.
Accuracy and quality are restricted to the selected receiver. UTC identifies
a dated position, while age uses monotonic receipt time. Invalid samples can
retain historical numbers. Always check validity. Use `latest(id, q)` for a
source's last sample, `status(id)` for link and error counters, and
`connection` and `error` for transport events in native applications.
An unreported link is unknown. Configured TCP client links report transitions.
SeaTalk single-axis packets lack an epoch and remain available through
`last_decoded()` only in store inputs.

Storage is bounded at 32 sources and 256 events on desktop or 4 and 16 on
Arduino. Excess source writes increment `source_overflows` in the snapshot.
`queue_overflows` counts dropped publisher changes. Poll with a monotonic
clock even when no data arrives to detect timeouts.
