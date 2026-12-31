#include "replay.hpp"
#include "../examples/native/chart_mapping.hpp"
using Q = Quantity;

template<class Real>
void replay() {
    NavigationState<Real> nav;
    ReplayFeed<Real> f;
    f.store.set_navigation(&nav);
    auto read = [&] { return f.store.snapshot(f.now); };
    require(f.send("GPRMC,123519,A,4800.000,N,01131.000,E,8.5,084.4,311226,003.1,W"));
    auto state = chart_state(read());
    check(state.position && state.fix == Quality::standard, "Valid autonomous RMC alone maps to a usable fix");
    require(f.send("GPGGA,123520,4800.000,N,01131.000,E,1,08,0.9,30,M,0,M,,"));
    require(f.send("GPVTG,272.0,T,,M,18.0,N,33.336,K,N"));
    auto s = read();
    check(s[Q::Position].valid && !s[Q::SpeedOverGroundKn].valid &&
          !s[Q::CourseTrueDeg].valid, "Invalid VTG clears motion only");
    require(f.send("GPRMC,123521,V,,,,,,,311226,,,N"));
    state = chart_state(read());
    check(!state.position && state.fix == Quality::lost &&
          !state.speedOverGroundKnots && !state.courseOverGroundTrue, "No invalid motion after loss");
    require(f.send("SDDPT,12.5,-1.5",10));
    f.now -= 1000000; // Feed::send advances by 1 second. Both receipts now have equal timestamps.
    require(f.send("SDDPT,8.5,INVALID",11));
    s = read();
    const auto d=s[Q::DepthTransducerM], off=s[Q::DepthOffsetM];
    check(d.valid && ((d.source==10 && d.value==12.5 && off.valid && off.source==10 && off.value==-1.5)
          || (d.source==11 && d.value==8.5 && !off.valid)), "Malformed offset never migrates to B");
    require(f.send("SDDPT,8.5,0.5",11));
    s=read();
    check(s[Q::DepthOffsetM].valid && s[Q::DepthOffsetM].source==11 &&
          s[Q::DepthOffsetM].value==0.5, "Valid calibration recovers");
}

template<class Real>
void chart_replay() {
    NavigationState<Real> nav;
    ReplayFeed<Real> f;
    f.store.set_navigation(&nav);
    nav.set_freshness(Q::FixQuality, 1500000);
    auto read = [&] { return chart_state(f.store.snapshot(f.now)); };
    require(f.send("GPGGA,123520,4800.000,N,01131.000,E,4,08,0.9,30,M,0,M,,"));
    require(f.send("GPRMC,123521,A,4800.000,N,01131.000,E,5,84,311226,,,A"));
    check(read().fix == Quality::enhanced, "Fresh GGA quality takes priority");
    require(f.send("GPRMC,123522,A,4800.000,N,01131.000,E,5,84,311226,,,A"));
    auto before = read();
    require(f.send("HEHDT,45,T",11));
    auto after = read();
    check(before.fix == Quality::standard && after.timestamp == before.timestamp &&
          after.sourceAge == seconds(1), "Expired GGA with active RMC keeps its own age and UTC");
    require(f.send("GPGGA,123523,4800.000,N,01131.000,E,6,08,0.9,30,M,0,M,,"));
    check(read().fix == Quality::degraded, "Estimated fix stays degraded");
    require(f.send("GPGGA,123524,,,,,0,00,,,,,,,"));
    check(read().fix == Quality::lost && !read().position, "Explicit no fix");
    require(f.send("GPRMC,123525,A,4800.000,N,01131.000,E,5,84,311226,,,A"));
    check(read().fix == Quality::standard, "Active RMC recovers");
    f.now += 5000001;
    check(read().fix == Quality::lost && !read().position, "Position timeout");
}

template<class Real>
void motion_replay() {
    NavigationState<Real> nav;
    ReplayFeed<Real> f;
    f.store.set_navigation(&nav);
    auto read = [&] { return f.store.snapshot(f.now); };
    constexpr auto speed = Q::SpeedOverGroundKn, course = Q::CourseTrueDeg;
    constexpr auto invalid = "GPVTG,272,T,,M,18,N,33.336,K,N";
    constexpr auto legacy = "GPVTG,90,T,,M,3,N,5.56,K";
    nav.set_priority(10, 10);
    require(f.send("GPRMC,123519,A,4800.000,N,01131.000,E,5,84,311226,,,A"));
    require(f.send(legacy,11));
    require(f.send("GPVTG,120,T,,M,7,N,12.964,K,A"));
    auto good = read();
    check(good[speed].value == 7 && !good[speed].independent, "VTG follows its own fix");
    check(!f.send("GPVTG,12bad,T,,M,7,N,12.964,K,N") &&
          !f.input.feed_line("$GPVTG,120,T,,M,7,N,12.964,K,N*00",10,f.now,false) &&
          !read().changed(speed,good) && !read().changed(course,good), "Bad VTG cannot erase motion");
    require(f.send("GPRMC,123520,V,,,,,,,311226,,,N"));
    auto backup = read();
    check(!nav.latest(10,speed).valid && !nav.latest(10,course).valid &&
          backup[speed].valid && backup[speed].source == 11 && backup[course].value == 90,
          "Fix loss falls back to standalone legacy VTG");
    require(f.send(invalid,11));
    check(!read()[speed].valid && !read()[course].valid, "Invalid backup cannot supply motion");
    uint64_t cursor = 0;
    bool lost_speed = false, lost_course = false;
    nav.events_since(cursor,[&](NavigationEvent e) {
        if (e.kind != NavigationEventKind::Loss || e.source != 11) return;
        lost_speed |= e.quantity == speed;
        lost_course |= e.quantity == course;
    });
    check(lost_speed && lost_course, "Both motion loss events delivered");
    require(f.send("GPRMC,123521,A,4800.000,N,01131.000,E,5,84,311226,,,A"));
    require(f.send(legacy,11));
    require(f.send(invalid,10));
    check(read()[Q::Position].valid && !read()[speed].valid && nav.latest(11,speed).valid,
          "Invalid primary leaves position and backup intact");
    nav.set_independent_motion(11);
    check(read()[speed].source == 11 && read()[speed].valid, "Independent override alongside fix");
    require(f.send(legacy));
    check(read()[speed].source == 10 && read()[course].valid, "Primary VTG recovers");
}

template<class Real>
void reacquire_position() {
    NavigationState<Real> nav;
    ReplayFeed<Real> f;
    f.store.set_navigation(&nav);
    require(f.send("GPGGA,123520,4800.000,N,01131.000,E,1,08,0.9,30,M,0,M,,"));
    f.now += 5000000;
    require(f.send("GPVTG,90,T,,M,3,N,5.56,K"));
    const auto before = f.store.snapshot(f.now);
    require(!before[Q::Position].valid && before[Q::SpeedOverGroundKn].independent);
    require(f.send("GPGGA,123527,4800.000,N,01131.000,E,1,08,0.9,30,M,0,M,,"));
    const auto fixed = f.store.snapshot(f.now);
    require(fixed[Q::Position].valid);
    require(f.send("GPGGA,123528,,,,,0,00,,,,,,,"));
    const auto lost = f.store.snapshot(f.now);
    for (auto q : {Q::SpeedOverGroundKn, Q::CourseTrueDeg}) {
        check(fixed[q].valid && !fixed[q].independent && fixed[q].revision == before[q].revision &&
              fixed[q].received_us == before[q].received_us && !lost[q].valid,
              "Fresh standalone VTG joins a reacquired fix until explicit loss");
    }
}

template<class Real>
void same_tick() {
    NavigationState<Real> nav;
    ReplayFeed<Real> f;
    f.store.set_navigation(&nav);
    auto send = [&](const char* body, uint64_t peer) {
        f.now = 0;
        require(f.send(body,10,'$',peer));
    };
    for (uint64_t a : {1,2}) {
        const auto b = 3-a;
        send("SDDPT,12.5,-1.5",a);
        auto marks = f.store.marked_change_count();
        send("SDDPT,8.5,INVALID",b);
        send("SDDPT,8.5,",b);
        check(f.store.receiver_for(ModelField::SeaDepthOffsetM).peer == a &&
              f.store.marked_change_count() == marks+2, "Untouched offsets are never marked");
        send("SDDPT,8.5,0.5",b);
        check(f.store.snapshot(f.now)[Q::DepthOffsetM].peer == b, "Peer offset recovers");
    }
    send("HCHDG,091.5,1,W,003.0,E",1);
    send("HCHDG,090.0,,,,",2);
    send("IIMWD,280,T,275,M,12,N,6.17,M",1);
    send("IIMWD,,T,270,M,,N,,M",2);
    send("WIMDA,29.91,I,1.013,B,18.2,C,,C,,,,C,,T,,M,,N,,M",2);
    send("GPGSV,1,1,01,04,40,083,45",1);
    send("GPGSV,1,1,01,05,,,",2);
    check(f.store.receiver_for(ModelField::GnssSatellitePrn0).peer == 2 &&
          f.store.receiver_for(ModelField::GnssSatelliteSnrDb0).peer == 1 &&
          !f.store.model().gnss.sky_view.observations[0].cn0_valid,
          "Omitted satellite measurements stay absent");
    send("GNGFA,123519,A,A,0.9,1.8,2.0,1.0,33.0,1.2,0.8,1.5,1,7",1);
    send("GNGFA,123519,A,A,,2.0",2);
    send("GPGGA,123520,4800.000,N,01131.000,E,1,08,0.9,30,M,5,M,,",1);
    send("GPGGA,123520,4900.000,N,01131.000,E,1,,,20,M,,M,,",2);
    auto s = f.store.snapshot(f.now);
    check(s[Q::MagneticVariationDeg].peer == 1 && s[Q::TrueWindDirectionDeg].peer == 1 &&
          s[Q::TrueWindKn].peer == 1 && !s[Q::HorizontalAccuracyM].valid &&
          !s[Q::Hdop].valid && !f.store.model().gnss.fix.fix_alt_hae_m.valid,
          "Same-tick optional heading, wind, GNSS and derived altitude stay separate");
}

template<class Real>
void run() {
    replay<Real>();
    chart_replay<Real>();
    motion_replay<Real>();
    reacquire_position<Real>();
    same_tick<Real>();
}

int main() {
    run<float>();
    run<double>();
    return risks ? 1 : 0;
}
