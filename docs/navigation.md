# Selecting navigation measurements

Attach the optional state before feeding inputs. Assign distinct source IDs to
independent connectors. The store borrows the state.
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

## Receiver and fallback rules

`Measurement::receiver()` returns `ReceiverId{source, peer}`. Passing just a
`SourceId` uses peer zero. The connector ID remains stable. TCP listeners
allocate a session number on accept and UDP uses the IPv4 address and port
as an opaque key. A GPSD input without a device filter assigns a peer to
each device name. Use `device_name(peer)` during that session. A configured
GPSD device keeps its dedicated connector ID. For replay, pass the peer as
the last argument of `feed_line` and call `disconnect(id, peer, now_us)`
before reusing it. The runtime handles TCP disconnect automatically.

Use `latest({10, peer}, q)`, `status({10, peer})` and the `peer` member of
each navigation event for diagnostics. Store changes expose the peer through
the optional third output argument to `changes().pop(change, &slot, &peer)`.
Peer-specific Signal K values carry a numeric suffix. Priorities default to
zero, with zero recovery delay. Set connector priority first, then any
peer-specific priority. Priorities for a released peer end with its session.

* The selected position determines the receiver for SOG, true COG, vertical
  speed, horizontal accuracy, quality, fix type, HDOP and satellites used.
  Missing fields stay invalid. Loss, disconnection or timeout removes
  dependent data immediately at the next snapshot. UTC completion and
  unrelated reports do not reset position age. Heading always comes from a
  heading instrument.
* Standalone VTG can supply motion without a fix. Once a receiver has a
  fresh position, its VTG readings follow that fix and expire with it.
  A checksum-valid VTG with mode `N` withdraws that receiver's speed and
  course immediately and leaves its position alone. A valid legacy VTG
  without a mode can restore motion. To deliberately allow
  another receiver's motion alongside a fix, use
  `selection.set_independent_motion({12, peer})` and configure its priority.
  Check `Measurement::independent` and the actual receiver. Speed through
  water and compass measurements keep their own lifetimes.
* Depth below the transducer, keel and surface are separate readings in
  metres. Only a fresh offset from the selected transducer is eligible.
  DPT offsets are signed, positive toward the waterline and negative toward
  the keel. Missing calibration stays unknown. No depth is synthesized.
* MWV R and T are signed apparent and boat-relative true angles respectively.
  Port is negative and starboard positive. VWR and VWT follow the same
  convention. MWD bearings use [0,360) degrees from true or magnetic north.
  A checksum-valid MWV V clears the reporting pair and queues two Signal K
  nulls. Invalid syntax or checksum leaves healthy data intact.

| Quantity | Measurement |
|---|---|
| MagneticVariationDeg, MagneticDeviationDeg | Signed degrees, east positive |
| RateOfTurnDegS | Degrees per second, positive to starboard |
| RollDeg, PitchDeg | Signed degrees as reported |
| VerticalSpeedMs | Metres per second, positive up |
| Hdop, SatellitesUsed | Dimensionless dilution and count |
| FixType, FixQuality | Numeric codes from the receiver protocol, e.g. GSA mode and GGA quality |
| ApparentWindDeg, TrueWindAngleDeg | Degrees from bow |
| TrueWindDirectionDeg, TrueWindDirectionMagneticDeg | Geographic bearings. TrueWindDeg remains an alias for the true bearing |
| ApparentWindKn, TrueWindKn | Knots |

The fixed fix-history table holds 256 logical receivers on desktop and eight
on Arduino. A full table rejects a new identity and increments the overflow
counter instead of reassigning an active receiver. The smaller optional
selection limit includes configured IDs.

UDP has no close event. Before dispatching a datagram, the runtime releases
senders idle longer than the longest configured navigation lifetime (five
seconds by default) or the publisher's current-value timeout, whichever is
longer. A returning sender starts with empty history. Native callers feeding
datagrams directly can use `store.disconnect({id, peer}, now_us)` to release
a sender. UBX frames can span consecutive datagrams from one sender. Switching
senders discards a partial frame to avoid joining bytes from different devices.

The first UDP listener with reception enabled reserves one shared sender
table with the same capacity as fix history. Each entry holds a receiver ID
and monotonic timestamp (24 bytes on the host ABI, up to 6 KiB on desktop
or 192 bytes with the Arduino profile).

Measured sizes in bytes with GCC 14 on Debian amd64, double precision.
The Arduino column uses the host ABI with `ARDUINO` defined. Actual board
alignment and pointer widths can differ.

| Object | c5199e5 native | Native | c5199e5 Arduino profile | Arduino profile |
|---|---:|---:|---:|---:|
| ModelStore | 57,240 | 68,960 | 48,904 | 51,408 |
| Optional NavigationState | 36,536 | 66,552 | 5,016 | 9,368 |
| NavigationSnapshot | 800 | 1,544 | 800 | 1,544 |
| One AIS target | 352 | 568 | 352 | 352 |

The native table grows on demand up to its configured capacity. The fixed
Arduino table stays at 16 entries. The queue carries peers in a parallel
array to retain the compact ModelChange layout. Budget memory for each
snapshot copy and allocate long-lived state outside small task stacks.
