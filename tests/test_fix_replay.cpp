#include "replay.hpp"
int main() {
    std::printf("Bytes for DataModel<double> %zu, ModelStore<double> %zu\n",
                sizeof(ship_data_model::DataModel<double>), sizeof(ModelStore<double>));
    const char* rmc = "GPRMC,123519.250,A,4807.038,N,01131.000,E,022.4,084.4,311226,003.1,W";
    {
        Feed f;
        require(f.send("IIMWV,315.0,R,12.2,N,A") && f.send("SDDPT,12.5,-1.5") && f.send("HEHDT,179.2,T"));
        const auto& m = f.store.model();
        check(m.wind.apparent.direction_deg.value == -45 && std::abs(m.wind.apparent.speed_kn.value-12.2)<0.001
              && m.sea.depth_m.value == 12.5 && m.sea.depth_offset_m.value == -1.5
              && std::abs(m.ins.imu.heading_deg.value-179.2)<0.001, "Wind, depth/offset and heading decode");
    }
    {
        Feed f;
        require(f.send(rmc));
        const auto& g = f.store.model().gnss.fix;
        const double t = g.timestamp_s.value;
        std::printf("RMC timestamp_s %.3f, expected UTC 2026-12-31 12:35:19.250\n", t);
        const bool dated = g.date_year.value == 2026 && g.date_month.value == 12 && g.date_day.value == 31;
        check(std::abs(t-1798720519.250)<0.001 || (dated && std::abs(t-45319.250)<0.001),
              "RMC preserves UTC to millisecond precision");
        f.send("GPRMC,123520.250,V,,,,,,,311226,,,N");
        check(!g.fix_valid.valid || !g.fix_valid.value, "Void RMC clears fix validity");
    }
    {
        Feed f;
        require(f.send("GPGGA,123522.00,4807.038,N,01131.000,E,1,08,0.9,10.0,M,46.9,M,,"));
        f.send("GPGGA,123523.00,,,,,0,00,99.99,,,,,,");
        const auto& g = f.store.model().gnss.fix;
        check(!g.fix_valid.valid || !g.fix_valid.value, "Zero-quality GGA clears fix validity");
    }
    {
        Feed f;
        require(f.send(rmc, 10));
        f.send("GPRMC,123521.250,A,4707.038,N,,,,,311226,,,A", 11);
        const auto& g = f.store.model().gnss.fix;
        check(!(g.fix_valid.valid && g.fix_valid.value && g.fix_lat_deg.valid && g.fix_lon_deg.valid
                && g.fix_lat_deg.last_update_us != g.fix_lon_deg.last_update_us),
              "Incomplete RMC cannot produce a mixed position");
        check(!g.fix_lon_deg.valid || f.store.source_id_for(ModelField::GnssFixLonDeg) == 10,
              "Omitted longitude retains correct source if kept");
    }
    {
        Feed f;
        require(f.send(rmc));
        const auto& g = f.store.model().gnss.fix;
        check(g.position_utc_us.valid && g.position_utc_us.value == 1798720519250000LL, "Unix microseconds");
        const auto received = g.fix_lat_deg.last_update_us;
        require(f.send(rmc));
        require(f.send("GPRMC,123518.100,A,4700.000,N,01131.000,E,,,311226,,,A"));
        require(f.send("GPRMC,123520.000,V,,,,,,,311226,,,N", 11));
        require(!f.input.feed_line("$GPRMC,123520.000,V,,,,,,,311226,,,N*00", 10, f.now));
        require(!f.send("GPGGA,123521,4860.0,N,01131.0,E,1,08,0.9,10,M,0,M,,"));
        check(g.fix_valid.value && g.fix_lat_deg.last_update_us == received, "Reject duplicate, delayed, malformed and unrelated reports");
        require(f.send("GPZDA,235959.900,31,12,2026,00,00"));
        require(f.send("GPGGA,000000.123456,4807.0,N,01131.0,E,1,08,0.9,10,M,0,M,,"));
        check(g.date_year.value == 2027 && g.position_utc_us.value == 1798761600123456LL, "Midnight rollover");
        require(f.send("GPGGA,000001,4807.0,N,01131.0,E,1,08,0.9,10,M,0,M,,", 12));
        check(!g.date_year.valid && !g.utc_us.valid && !g.position_utc_us.valid, "Unknown date stays unknown");
    }
    {
        Feed f;
        const auto& g = f.store.model().gnss.fix;
        require(f.send("GPGGA,235959,4807.0,N,01131.0,E,1,08,0.9,10,M,0,M,,"));
        require(f.send("GPRMC,000000.250,A,4900.000,N,01131.000,E,,,010127,,,A"));
        check(g.position_utc_us.valid && g.position_utc_us.value == 1798761600250000LL &&
              g.fix_lat_deg.value == 49, "First dated fix after an undated midnight rollover");
    }
    {
        NavigationState<double> nav;
        Feed f;
        f.store.set_navigation(&nav);
        require(f.send("GPGGA,123519.250,4807.038,N,01131.0,E,1,08,0.9,10,M,0,M,,"));
        const auto initial = f.store.snapshot(f.now);
        const auto received = f.now;
        require(f.send(rmc));
        const auto& g = f.store.model().gnss.fix;
        const auto frame = f.store.snapshot(f.now);
        check(g.position_utc_us.valid && g.position_utc_us.value == 1798720519250000LL &&
              g.fix_lat_deg.last_update_us == received && frame[Quantity::Position].received_us == received &&
              frame[Quantity::Position].utc_us == g.position_utc_us.value && frame.changed(Quantity::Position,initial),
              "A dated sentence completes UTC without renewing the coordinates");
    }
    {
        NavigationState<double> nav;
        Feed f;
        f.store.set_navigation(&nav);
        require(f.send("GPGGA,123519.250,4807.038,N,01131.0,E,1,08,0.9,10,M,0,M,,",10));
        require(f.send("GPGGA,123519.250,4907.038,N,01131.0,E,1,08,0.9,10,M,0,M,,",11));
        require(f.send("GPZDA,123519.250,31,12,2026,00,00",10));
        check(!f.store.model().gnss.fix.position_utc_us.valid &&
              nav.latest(10,Quantity::Position).utc_us == 1798720519250000LL &&
              nav.latest(11,Quantity::Position).utc_us == -1 && f.store.snapshot(f.now)[Quantity::Position].source == 11,
              "ZDA resolves only the matching receiver without changing source priority");
    }
    return risks ? 1 : 0;
}
