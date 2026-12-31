#include "replay.hpp"
using Q = Quantity;

struct Rig {
    NavigationState<double> nav;
    Feed f;
    Rig() { f.store.set_navigation(&nav); }
    NavigationSnapshot read() { return f.store.snapshot(f.now); }
};
bool near(double a, double b) { return std::abs(a-b) < 0.001; }

int main() {
    const char* a="GPRMC,123519,A,4800.000,N,01131.000,E,8.5,084.4,311226,003.1,W";
    const char* b="GPRMC,123519,A,4900.000,N,01131.000,E,2.5,184.4,311226,003.1,W";
    {
        Rig r;
        r.nav.set_priority(10,100);
        require(r.f.send(a,10));
        require(r.f.send("GPGGA,123520,4900.000,N,01131.000,E,1,08,0.9,30,M,0,M,,",11));
        require(r.read()[Q::Position].source==10);
        require(r.f.send("GPRMC,123521,V,,,,,,,311226,,,N",10));
        auto s=r.read();
        check(s[Q::Position].valid && s[Q::Position].source==11 &&
              near(s[Q::Position].value,49), "Backup position selected");
        check(!s[Q::SpeedOverGroundKn].valid && !s[Q::CourseTrueDeg].valid,
              "No motion from a receiver that lost its fix");
    }
    {
        Rig r;
        require(r.f.send(a,10,'$',1));
        require(r.f.send(b,10,'$',2));
        auto s=r.read();
        auto p=s[Q::Position], v=s[Q::SpeedOverGroundKn], c=s[Q::CourseTrueDeg];
        check(p.valid && v.valid && c.valid &&
              ((near(p.value,48) && near(v.value,8.5) && near(c.value,84.4)) ||
               (near(p.value,49) && near(v.value,2.5) && near(c.value,184.4))),
              "Two peers at one epoch yield one coherent fix");
    }
    {
        Rig r;
        r.nav.set_priority(10,100);
        r.nav.set_freshness(Q::DepthTransducerM,1500000);
        require(r.f.send("SDDPT,12.5,-1.5",10));
        require(r.f.send("SDDPT,8.5,",11));
        require(r.read()[Q::DepthOffsetM].valid);
        r.f.now+=700000;
        auto s=r.read();
        auto d=s[Q::DepthTransducerM];
        check(d.valid && d.source==11 && near(d.value,8.5) && !s[Q::DepthOffsetM].valid,
              "No offset from the previous transducer");
    }
    {
        Rig r;
        require(r.f.send("IIMWV,315.0,R,12.2,N,A",11));
        require(r.read()[Q::ApparentWindKn].valid);
        require(r.f.send("IIMWV,315.0,R,12.2,N,V",11));
        unsigned loss = 0;
        uint64_t cursor = 0;
        r.nav.events_since(cursor,[&](NavigationEvent event) {
            if (event.kind != NavigationEventKind::Loss || event.source != 11) return;
            if (event.quantity == Q::ApparentWindKn) loss |= 1;
            if (event.quantity == Q::ApparentWindDeg) loss |= 2;
        });
        check(loss == 3, "Both wind losses reach event readers");
        auto s=r.read();
        check(!s[Q::ApparentWindKn].valid && !s[Q::ApparentWindDeg].valid,
              "Explicit invalid wind clears both measurements immediately");
    }
    {
        Rig r;
        require(r.f.send("HCHDG,091.5,,,003.0,W",11));
        auto s=r.read();
        check(s[Q::HeadingMagneticDeg].valid && near(s[Q::HeadingMagneticDeg].value,91.5)
              && !s[Q::HeadingTrueDeg].valid, "Magnetic heading stays magnetic");
        check(s[Q::MagneticVariationDeg].valid && near(s[Q::MagneticVariationDeg].value,-3),"West variation reaches the snapshot as -3 degrees");
        require(r.f.send("IIMWD,280,T,275,M,12,N,6.17,M"));
        require(r.f.send("IIMWV,050.0,T,12.2,N,A"));
        const auto wind = r.read();
        check(wind[Q::TrueWindAngleDeg].valid && near(wind[Q::TrueWindAngleDeg].value,50) &&
              wind[Q::TrueWindDirectionDeg].valid && near(wind[Q::TrueWindDirectionDeg].value,280),
              "280 degrees true and 50 degrees relative coexist");
    }
    {
        Rig r;
        require(r.f.send(a,10,'$',1));
        const auto first = r.read();
        require(r.f.send(b,10,'$',2));
        require(r.read()[Q::Position].peer == 2);
        r.f.input.disconnect(10,2,r.f.now);
        const auto survivor = r.read();
        check(survivor[Q::Position].peer == 1 && !survivor.changed(Q::Position, first) &&
              survivor[Q::SpeedOverGroundKn].peer == 1, "Peer disconnect preserves survivor receipt");
        require(r.f.send(b,10,'$',2));
        require(r.read()[Q::Position].peer == 2);
        require(r.f.send("GPRMC,123520,V,,,,,,,311226,,,N",10,'$',2));
        uint64_t cursor = 0;
        bool lost = false;
        r.nav.events_since(cursor, [&](NavigationEvent e) {
            if (e.kind == NavigationEventKind::Loss && e.peer == 2) lost = true;
        });
        check(lost && r.read()[Q::Position].peer == 1, "Reused peer has isolated history and loss events");
    }
    {
        Rig r;
        r.nav.set_priority(10,100);
        require(r.f.send(a,10));
        require(r.read()[Q::Position].valid);
        const auto previous = r.read();
        r.nav.set_independent_motion(10);
        require(r.read().changed(Q::SpeedOverGroundKn, previous));
        r.f.input.disconnect(10);
        require(!r.read()[Q::Position].valid);
        require(r.f.send("GPGGA,123520,4800.000,N,01131.000,E,1,08,0.9,30,M,0,M,,",10));
        require(r.f.send(b,11));
        const auto s = r.read();
        check(s[Q::Position].valid && s[Q::Position].source == 10 && near(s[Q::Position].value,48) &&
              r.nav.status(10).connection == LinkState::Connected && !s[Q::SpeedOverGroundKn].valid,
              "Default peer reconnects with configured priority and no stale motion");
    }
    {
        Rig r;
        for (size_t i = 1; i <= r.nav.SourceLimit; ++i) require(r.f.send(a,10,'$',i));
        require(!r.f.send(b,10,'$',99));
        check(r.read().source_overflows == 1 && r.read()[Q::Position].peer == r.nav.SourceLimit,
              "Identity overflow cannot alias a receiver");
        r.f.input.disconnect(10,1,r.f.now);
        require(r.f.send(b,10,'$',99));
        require(r.read()[Q::Position].peer == 99);
    }
    {
        Rig r;
        r.nav.set_freshness(Q::Position, 1500000);
        require(r.f.send(a));
        require(r.f.send("HEHDT,45,T",11));
        r.f.now += 600000;
        check(!r.read()[Q::SpeedOverGroundKn].valid && r.read()[Q::HeadingTrueDeg].valid, "Fix expiry leaves compass intact");
        require(r.f.send("GPVTG,90,T,,M,3,N,5.56,K",12));
        require(r.read()[Q::SpeedOverGroundKn].valid);
        require(r.f.send("GPGGA,123520,4900.000,N,01131.000,E,1,08,0.9,30,M,0,M,,",10));
        require(!r.read()[Q::SpeedOverGroundKn].valid);
        r.nav.set_independent_motion(12);
        const auto v = r.read()[Q::SpeedOverGroundKn];
        check(v.valid && v.independent && v.source == 12 && near(v.value,3), "Explicit independent VTG override");
    }
    {
        Rig r;
        r.nav.set_priority(10, 20);
        r.nav.set_freshness(Q::DepthTransducerM,1500000);
        require(r.f.send("SDDPT,12.5,-1.5",10));
        require(r.f.send("SDDPT,8.5,0.5",11));
        r.f.now += 600000;
        auto off = r.read()[Q::DepthOffsetM];
        check(off.valid && off.source == 11 && near(off.value,0.5) && off.age_us(r.f.now) == 600000, "Matching signed offset on fallback");
    }
    {
        Rig r;
        require(r.f.send("SDDBK,32.8,f,10.0,M,5.5,F",12));
        require(r.f.send("SDDBS,19.7,f,6.0,M,3.3,F",13));
        const auto frame = r.read();
        const auto keel = frame[Q::DepthKeelM], surface = frame[Q::DepthSurfaceM];
        check(keel.valid && keel.source == 12 && near(keel.value,10) && keel.age_us(frame.now_us) == 1000000 &&
              surface.valid && surface.source == 13 && near(surface.value,6) && !surface.age_us(frame.now_us) &&
              !frame[Q::DepthTransducerM].valid && !frame[Q::DepthOffsetM].valid,
              "Keel and waterline readings retain independent references and ages");
    }
    return risks ? 1 : 0;
}
