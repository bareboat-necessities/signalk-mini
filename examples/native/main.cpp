#include <signalk_mini/nmea0183_input.hpp>
#include <signalk_mini/seatalk_input.hpp>
#include <signalk_mini/ubx_input.hpp>
#include <cstdio>
#include <string>

template<class Real>
bool replay() {
    signalk_mini::ModelStore<Real> store;
    signalk_mini::Nmea0183Input<Real> lines(store);
    signalk_mini::SeaTalkInput<Real> frames(store);
    signalk_mini::UbxInput<Real> binary(store);
    uint64_t now = 0;
    auto feed = [&](const char* body, char prefix = '$') {
        char checksum[4];
        std::snprintf(checksum, sizeof(checksum), "*%02X",
                      static_cast<unsigned>(nmea0183_connector::nmea_checksum_body(body)));
        const std::string line = prefix + std::string(body) + checksum;
        return lines.feed_line(line.c_str(), 10, ++now);
    };
    const uint8_t depth[] = {0x00, 0x02, 0x00, 0xd2, 0x00};
    const uint8_t poll[] = {0xb5, 0x62, 0x0a, 0x04, 0, 0, 0x0e, 0x34};
    binary.feed_octets(poll, sizeof(poll), 12, ++now); // no measurement in a poll
    if (!frames.feed_datagram(depth, sizeof(depth), 11, ++now) ||
        !feed("GPRMC,123519.250,A,4807.038,N,01131.000,E,022.4,084.4,311226,,,A") ||
        !feed("HEHDT,179.2,T") || !feed("IIMWV,315.0,R,12.2,N,A") ||
        !feed("AIVDM,1,1,,A,11mg=5@P0oreDP8GD@44lRmD0000,0", '!')) return false;
    const auto& m = store.model();
    const auto& fix = m.gnss.fix;
    if (!fix.fix_valid.value || !m.ins.imu.heading_deg.valid || !m.wind.apparent.speed_kn.valid ||
        !m.sea.depth_m.valid || m.ais.targets.target_count.value != 1) return false;
    std::printf("%.7f %.7f, true heading %.1f deg, apparent wind %.1f kn, depth %.2f m, AIS %d\n",
                fix.fix_lat_deg.value, fix.fix_lon_deg.value, m.ins.imu.heading_deg.value,
                m.wind.apparent.speed_kn.value, m.sea.depth_m.value, int(m.ais.targets.targets[0].mmsi.value));
    return true;
}

int main() { return replay<float>() && replay<double>() ? 0 : 1; }
