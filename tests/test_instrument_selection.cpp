#include "replay.hpp"
#include <signalk_mini/gpsd_input.hpp>
#include <signalk_mini/publisher.hpp>
using Q = Quantity;

struct Rig {
    NavigationState<double> nav;
    Feed f;
    Rig() { f.store.set_navigation(&nav); }
    NavigationSnapshot read() { return f.store.snapshot(f.now); }
};
bool near(double a, double b) { return std::abs(a-b) < 0.001; }

template<class Real>
void instruments() {
    NavigationState<Real> nav;
    ModelStore<Real> db;
    db.set_navigation(&nav);
    Nmea0183Input<Real> nmea(db);
    GpsdInput<Real> gps(db);
    const char* reports =
        R"({"class":"TPV","device":"a","time":"2026-12-31T00:00:00Z","mode":3,"lat":48,"lon":4,"climb":-2,"speed":5,"eph":2,"epv":3})" "\n"
        R"({"class":"TPV","device":"b","time":"2026-12-31T00:00:00Z","mode":2,"lat":49,"lon":4})" "\n";
    require(gps.feed_octets(reinterpret_cast<const uint8_t*>(reports), strlen(reports), 12, 100));
    require(db.receiver_for(ModelField::GnssFixAccuracyVerticalM).peer == 1);
    auto s = db.snapshot(100);
    check(s[Q::Position].peer == 2 && s[Q::Position].value == 49 && s[Q::FixType].value == 2 &&
          !s[Q::VerticalSpeedMs].valid && !s[Q::HorizontalAccuracyM].valid, "GPSD device separation at equal UTC and receipt");
    nav.set_priority({12,1}, 100);
    s = db.snapshot(101);
    check(s[Q::Position].peer == 1 && s[Q::VerticalSpeedMs].valid && s[Q::VerticalSpeedMs].value == -2 &&
          s[Q::HorizontalAccuracyM].value == 2 && s[Q::FixType].value == 3, "Vertical m/s and accuracy follow preferred GPSD device");
    gps.on_disconnected(102);
    check(!db.snapshot(102)[Q::Position].valid, "Disconnect releases GPSD devices");
    uint64_t now = 200;
    auto send = [&](const char* body) {
        char line[128];
        std::snprintf(line, sizeof line, "$%s*%02X", body, unsigned(nmea0183_connector::nmea_checksum_body(body)));
        require(nmea.feed_line(line, 11, now));
    };
    auto sample = [&](const char* gga) {
        send("HCHDG,091.5,001.5,W,003.0,E");
        send("TIROT,-90,A");
        send("IIXDR,A,-12.5,D,ROLL,A,4.5,D,PTCH");
        send(gga);
        send("GNGSA,A,3,04,05,09,12,24,25,29,31,,,,,1.8,1.0,1.5,1,7");
        send("IIMWD,280,T,275,M,12,N,6.17,M");
        send("IIMWV,315,T,11,N,A");
    };
    sample("GPGGA,123520,4900.000,N,01131.000,E,1,08,0.9,30,M,0,M,,");
    const auto before = db.snapshot(250);
    const auto stale = db.snapshot(5000201);
    auto verify = [&](Q q, double value) {
        const auto& m = before[q];
        require(m.valid && m.source == 11 && m.age_us(250) == 50 && near(m.value, value) && !stale[q].valid);
    };
    verify(Q::MagneticVariationDeg, 3);
    verify(Q::MagneticDeviationDeg, -1.5);
    verify(Q::RateOfTurnDegS, -1.5);
    verify(Q::PitchDeg, 4.5);
    verify(Q::RollDeg, -12.5);
    verify(Q::Hdop, 1);
    verify(Q::SatellitesUsed, 8);
    verify(Q::FixType, 3);
    verify(Q::TrueWindAngleDeg, -45);
    verify(Q::TrueWindDirectionDeg, 280);
    verify(Q::TrueWindDirectionMagneticDeg, 275);
    now = 6000000;
    sample("GPGGA,123521,4900.000,N,01131.000,E,1,08,0.9,30,M,0,M,,");
    for (auto q : {Q::MagneticVariationDeg,Q::MagneticDeviationDeg,Q::RateOfTurnDegS,Q::PitchDeg,Q::RollDeg,
                   Q::Hdop,Q::SatellitesUsed,Q::FixType,Q::TrueWindAngleDeg,Q::TrueWindDirectionDeg,Q::TrueWindDirectionMagneticDeg})
        require(db.snapshot(now)[q].valid);
    send("TIROT,-90,V");
    send("IIMWV,315,T,11,N,V");
    s = db.snapshot(now);
    check(!s[Q::RateOfTurnDegS].valid && !s[Q::TrueWindAngleDeg].valid && !s[Q::TrueWindKn].valid &&
          s[Q::TrueWindDirectionDeg].valid && s[Q::TrueWindDirectionMagneticDeg].valid, "Invalidation respects wind reference");
    send("IIVWT,42,R,7,N,3.6,M,13,K");
    send("TIROT,60,A");
    s = db.snapshot(now);
    check(s[Q::TrueWindAngleDeg].valid && near(s[Q::TrueWindAngleDeg].value, 42) &&
          s[Q::RateOfTurnDegS].valid && near(s[Q::RateOfTurnDegS].value, 1), "Starboard wind and ROT recover");
}

int main() {
    instruments<float>();
    instruments<double>();
    {
        Rig r;
        r.nav.set_priority(10, 20);
        require(r.f.send("IIMWV,045,R,5,N,A",11));
        require(r.f.send("IIMWV,315,R,12,N,A",10));
        require(r.f.send("IIMWV,045,R,5,N,V",11));
        require(!r.f.input.feed_line("$IIMWV,315,R,12,N,V*00",10,r.f.now,false));
        require(!r.f.send("IIMWV,315oops,R,12,N,V",10));
        require(r.read()[Q::ApparentWindKn].source == 10 && r.read()[Q::ApparentWindKn].valid);
        require(r.f.send("IIMWV,045,R,5,N,A",11));
        require(r.f.send("IIMWV,315,R,12,N,V",10));
        const auto s = r.read();
        check(s[Q::ApparentWindKn].source == 11 && near(s[Q::ApparentWindKn].value,5) &&
              s[Q::ApparentWindDeg].source == 11 && s[Q::ApparentWindDeg].valid, "Wind fallback after primary loss");
        SignalKMiniConfig config;
        SignalKPublisher<double> pub(r.f.store,config);
        struct Sink {
            std::string data;
            void write_signal_k_delta(const char* bytes, size_t n) { data.append(bytes,n); }
        } sink;
        pub.publish_pending(sink);
        check(sink.data.find(R"("path":"environment.wind.angleApparent","value":null)") != std::string::npos &&
              sink.data.find(R"("path":"environment.wind.speedApparent","value":null)") != std::string::npos,
              "Signal K nulls for both lost readings");
    }
    {
        Rig r;
        require(r.f.send("TIROT,60,A"));
        require(!r.f.send("TIROT,60oops,V"));
        require(near(r.read()[Q::RateOfTurnDegS].value, 1) && r.read()[Q::RateOfTurnDegS].valid);
        require(!r.f.send("IIMWD,280,T,1e30,M,12,N,6.17,M"));
        require(!r.f.send("IIMWD,361,T,275,M,12,N,6.17,M"));
        require(r.f.send("WIMDA,29.91,I,1.013,B,18.2,C,16.7,C,72.5,12.3,9.4,C,123.4,T,121.1,M,7.8,N,4.0,M"));
        require(r.f.store.model().wind.truewind.speed_m_s.valid);
        require(r.f.send("IIMWV,045,T,5,N,V"));
        const auto& wind = r.f.store.model().wind.truewind;
        check(!wind.speed_m_s.valid && !wind.speed_kn.valid, "True wind loss clears both speed units");
    }
    {
        Rig r;
        require(r.f.send("IIMWV,045,R,5,N,A",10,'$',1));
        const auto first = r.f.now;
        require(r.f.send("IIMWV,315,R,12,N,A",10,'$',2));
        r.f.input.disconnect(10,2,r.f.now);
        SignalKMiniConfig cfg;
        SignalKTypedModelView<double> view(r.f.store,cfg,r.f.now);
        SignalKMappedValue<double> speed;
        check(view.current_value(ModelField::WindApparentSpeedKn,speed) && speed.peer == 1 &&
              speed.last_update_us == first && near(speed.number,knots_to_mps(5.0)), "REST uses surviving wind and its original age");
    }
    {
        Rig r;
        SignalKMiniConfig cfg;
        SignalKPublisher<double> pub(r.f.store,cfg);
        struct Sink {
            std::string data;
            void write_signal_k_delta(const char* bytes, size_t n) { data.append(bytes,n); }
        } sink;
        require(r.f.send("GPVTG,90,T,,M,3,N,5.56,K",10,'$',1));
        require(r.f.send("GPVTG,120,T,,M,7,N,12.964,K,A",10,'$',2));
        require(r.f.send("GPVTG,272,T,,M,18,N,33.336,K,N",10,'$',2));
        pub.publish_pending(sink);
        check(sink.data.find(R"("path":"navigation.speedOverGround","value":null)") != std::string::npos &&
              sink.data.find(R"("path":"navigation.courseOverGroundTrue","value":null)") != std::string::npos &&
              r.f.store.receiver_for(ModelField::GnssSpeedKn).peer == 1 &&
              near(r.f.store.model().gnss.fix.speed_kn.value,3), "VTG loss publishes nulls and restores surviving peer");
    }
    {
        Rig r;
        require(r.f.send("GPGSV,1,1,01,04,40,083,45",10,'$',1));
        auto report = [&](const char* first) {
            require(r.f.send(first,10,'$',2));
            require(r.f.send("GPGSV,2,2,05,09,30,040,30",10,'$',2));
        };
        report("GPGSV,2,1,05,05,40,083,,06,50,020,48,07,40,030,46,08,30,040,44");
        SignalKMiniConfig cfg;
        SignalKMappedValue<double> snr;
        auto current_snr = [&] {
            SignalKTypedModelView<double> view(r.f.store,cfg,r.f.now);
            return view.current_value(ModelField::GnssSatelliteSnrDb0,snr);
        };
        check(!current_snr(), "Missing first satellite SNR cannot come from the final fragment");
        report("GPGSV,2,1,05,05,40,083,42,06,50,020,48,07,40,030,46,08,30,040,44");
        check(current_snr() && snr.peer == 2 && snr.number == 42, "First satellite SNR recovers with its peer");
    }
    return risks ? 1 : 0;
}
