# Signal K typed-store projection

`signalk-mini` keeps the strongly typed `DataModel<Real>` as its only retained vessel-state store.

The Signal K layer does not retain a second JSON tree and does not cache serialized values as strings. `SignalKTypedModelView<Real>` reads valid typed fields directly from the current model and supplies descriptors to bounded serializers. Object-valued Signal K data, including `navigation.position`, `navigation.attitude`, `navigation.datetime`, and `environment.current`, is composed only while a delta or full-model snapshot is being written.

This design keeps MCU memory use predictable:

- typed values are stored once;
- only compact field-presence and source bookkeeping is retained;
- freshness for unstamped text and object projections is derived from aggregate timestamps already present in the typed model;
- snapshot output uses caller-provided fixed-capacity buffers;
- reading a snapshot does not consume the live model-change queue;
- no dynamic Signal K DOM is required;
- no serialized-value cache exists alongside the typed model.

When multiple typed fields map to the same Signal K path, the view selects the freshest valid field and uses a deterministic field-order tie break. Configured expiry is applied while walking scalar values, text values, structured objects, and AIS contexts, so a new client does not receive stale targets or stale alternate-unit values.

Object completeness is enforced before projection. In particular, `navigation.position` requires both latitude and longitude; altitude is included only when available. Partial coordinates are not advertised as a current Signal K position.

New TCP or WebSocket clients can receive current values by walking this live view. The values are therefore always generated from the authoritative typed store rather than from stale serialized copies.

The read-only REST API uses the same live projection. It counts the selected JSON subtree to determine `Content-Length`, then walks the typed model again and streams the response through a small fixed buffer. It does not retain a complete REST response or reconstruct the model in a dynamic JSON DOM.

## Numbered devices

Engines, batteries, chargers, inverters, AC buses, DC sources, switch banks, tanks and environment zones are stored in fixed-size `InstanceTable`s in the data model. `instance_schema.hpp` lists the Signal K path of each value. Paths and state names follow [n2k-signalk](https://github.com/SignalK/n2k-signalk), for example `propulsion.port.oilPressure`, `electrical.batteries.3.capacity.stateOfCharge` and `tanks.fuel.0.currentLevel`. Values are stored in the SI units that Signal K uses. One difference: `nominalVoltage` is a number in volts, not text such as `12V`.

A decoder finds or creates a record, sets the values it received and reports the record:

```cpp
auto& banks = store.model().batteries.banks;
if (auto* battery = banks.touch(instance)) {
    battery->voltage_v.set(12.6f, now_us);
    store.mark_instance(ModelField::ElectricalBatteries, banks.slot(*battery), receiver, now_us);
}
```

- Only the values set since the last report are sent.
- Each value remembers its receiver, so two devices can describe the same battery. If both send the same value, the newest wins; per-source `values` are not kept for numbered devices.
- When a receiver disconnects, its values are removed. A record with no values left is freed.
- A full table rejects new instances and counts them in `rejected_count`.
- Engine and transmission status bits, battery ripple voltage and zone set temperature are kept in the model but not published.

| Table | Linux, Windows | ESP32 |
|---|---:|---:|
| Engines | 8 | 2 |
| Batteries | 16 | 4 |
| Chargers, inverters, DC sources, switch banks (each) | 8 | 2 |
| AC buses | 8 | 1 |
| Tanks | 16 | 6 |
| Environment zones | 16 | 6 |
| Devices reporting at the same time | 64 | 12 |

The NMEA 0183 and SeaTalk engine data stays in `propulsion.revolutions` and is still published under `propulsion.main`.
