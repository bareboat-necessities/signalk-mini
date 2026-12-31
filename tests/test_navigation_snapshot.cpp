#include "replay.hpp"

int main() {
    NavigationState<double> nav;
    Feed f;
    f.store.set_navigation(&nav);
    nav.set_priority(10, 10);
    nav.set_recovery(1500000);
    nav.set_freshness(Quantity::Position, 8000000);
    nav.set_freshness(Quantity::HeadingTrueDeg, 1500000);
    auto read = [&] { return f.store.snapshot(f.now); };
    const auto pos = Quantity::Position;
    require(f.send("GPRMC,123519,A,4800.000,N,01131.000,E,5,84,311226,,,A"));
    require(f.send("GPGGA,123520,4900.000,N,01131.000,E,1,08,0.9,30,M,0,M,,",11));
    const auto first = read();
    check(first[pos].value == 48 && first[pos].source == 10, "Priority beats latest receipt");
    SeaTalkInput<double> frames(f.store);
    const uint8_t half[] = {0x50, 0x02, 0x39, 0x28, 0x0f};
    require(frames.feed_datagram(half, sizeof(half), 12, f.now));
    check(f.store.model().gnss.fix.fix_lat_deg.value == 49 && !read().changed(pos,first),
          "A SeaTalk half cannot corrupt the current pair");
    require(f.send("HEHDT,179.2,T"));
    require(f.send("IIHDM,80.0,M",11));
    require(f.send("IIMWV,315.0,R,12.2,N,A"));
    const auto instruments = read();
    check(!instruments.changed(pos,first) && !instruments[Quantity::HeadingTrueDeg].valid &&
          instruments[Quantity::HeadingMagneticDeg].value == 80 &&
          instruments[Quantity::ApparentWindDeg].value == -45, "Independent ages and headings");
    require(f.send("GPRMC,123521,V,,,,,,,311226,,,N"));
    const auto fallback = read();
    check(fallback[pos].source == 11 && fallback[pos].valid && fallback[Quantity::FixQuality].value == 1,
          "Loss immediately selects the healthy secondary");
    require(f.send("GPRMC,123522,A,4800.000,N,01131.000,E,5,84,311226,,,A"));
    check(read()[pos].source == 11, "Hold down recovery");
    f.now += 1600000;
    check(read()[pos].source == 10, "Recover after stable interval");
    ModelChange change;
    while (f.store.changes().pop(change)) {}
    uint64_t a = 0, b = 0;
    unsigned losses = 0;
    nav.events_since(a,[&](NavigationEvent e){ losses += e.kind == NavigationEventKind::Loss; });
    nav.events_since(b,[&](NavigationEvent e){ losses += e.kind == NavigationEventKind::Loss; });
    check(a == b && losses == 2, "Independent event consumers coexist with publisher");
    require(!f.input.feed_line("$GPRMC,0,V*00",10,f.now));
    check(nav.status(10).errors == 1, "Parse errors");
    f.now += 9000000;
    require(f.send("GPVTG,90,T,,M,3,N,5.56,K"));
    check(!read()[pos].valid && read()[Quantity::SpeedOverGroundKn].valid, "Speed cannot refresh position");
    for (unsigned i=0; i<nav.EventLimit+1; ++i) nav.error(11,f.now);
    check(nav.events_since(a,[](NavigationEvent){}) > 0, "Lagging reader reports event overflow");
    nav.connection(11,LinkState::Disconnected,f.now);
    check(nav.status(11).connection == LinkState::Disconnected, "Link state");
    std::printf("Selection %zu bytes, snapshot %zu bytes\n", sizeof(nav), sizeof(first));
    return risks ? 1 : 0;
}
