#include <signalk_mini.hpp>
#include <arpa/inet.h>
#include <unistd.h>
#include <chrono>
#include <thread>
#include <string>
#include <cmath>

using namespace signalk_mini;
using Q = Quantity;
#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr,"Failed line %d: %s\n",__LINE__,#x); std::exit(1); } } while (0)

static sockaddr_in loopback(int type) {
    int fd = socket(AF_INET,type,0);
    REQUIRE(fd >= 0);
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    socklen_t length = sizeof address;
    REQUIRE(bind(fd,reinterpret_cast<sockaddr*>(&address),length) == 0);
    REQUIRE(getsockname(fd,reinterpret_cast<sockaddr*>(&address),&length) == 0);
    close(fd);
    return address;
}

static void replay(bool tcp, bool reverse) {
    const int type = tcp ? SOCK_STREAM : SOCK_DGRAM;
    auto address = loopback(type);
    ConnectorConfig connector;
    connector.enabled = true;
    connector.protocol.kind = ConnectorProtocol::Nmea0183;
    connector.transport.kind = tcp ? ConnectorTransport::TcpServer : ConnectorTransport::Udp;
    connector.transport.udp.listen_host = "127.0.0.1";
    connector.transport.udp.listen_port = ntohs(address.sin_port);
    connector.transport.tcp_server.port = ntohs(address.sin_port);
    SignalKMiniConfig config;
    config.signalk.host = "127.0.0.1";
    config.signalk.port = ntohs(loopback(SOCK_STREAM).sin_port);
    config.signalk.websocket.enabled = false;
    config.connectors = &connector;
    config.connector_count = 1;
    NavigationState<float> nav;
    SignalKMiniApp<float> app(config);
    app.store().set_navigation(&nav);
    REQUIRE(app.begin());
    int peers[2];
    for (auto& fd : peers) {
        fd = socket(AF_INET,type,0);
        REQUIRE(fd >= 0 && connect(fd,reinterpret_cast<sockaddr*>(&address),sizeof address) == 0);
    }
    auto send_line = [&](int peer, const char* body) {
        char line[128];
        const int n = std::snprintf(line,sizeof line,"$%s*%02X\r\n",body,unsigned(nmea0183_connector::nmea_checksum_body(body)));
        REQUIRE(send(peers[peer],line,n,0) == n);
    };
    auto wait = [&](int peer) {
        using namespace std::chrono;
        const auto deadline = steady_clock::now() + seconds(2);
        NavigationSnapshot frame;
        do {
            app.tick();
            frame = app.store().snapshot(duration_cast<microseconds>(steady_clock::now().time_since_epoch()).count());
            const auto& p = frame[Q::Position];
            if (p.valid && p.value == 48+peer) {
                const auto& speed = frame[Q::SpeedOverGroundKn];
                const auto& course = frame[Q::CourseTrueDeg];
                REQUIRE(p.peer && speed.valid && speed.peer == p.peer && course.valid && course.peer == p.peer);
                REQUIRE(std::abs(speed.value - (peer ? 2.5 : 8.5)) < 0.001);
                REQUIRE(std::abs(course.value - (peer ? 184.4 : 84.4)) < 0.001);
                return frame;
            }
            std::this_thread::sleep_for(milliseconds(2));
        } while (steady_clock::now() < deadline);
        REQUIRE(false);
        return frame;
    };
    const char* fixes[] = {
        "GPRMC,123519,A,4800.000,N,01131.000,E,8.5,084.4,311226,003.1,W",
        "GPRMC,123519,A,4900.000,N,01131.000,E,2.5,184.4,311226,003.1,W"
    };
    const int first = reverse ? 1 : 0, second = 1-first;
    send_line(first,fixes[first]);
    const auto before = wait(first);
    send_line(second,fixes[second]);
    REQUIRE(wait(second)[Q::Position].peer != before[Q::Position].peer);
    if (!tcp) send_line(second,"GPRMC,123520,V,,,,,,,311226,,,N");
    close(peers[second]);
    const auto after = wait(first);
    for (auto q : {Q::Position,Q::SpeedOverGroundKn,Q::CourseTrueDeg})
        REQUIRE(!after.changed(q,before) && after[q].received_us == before[q].received_us);
    close(peers[first]);
}

static void retire_udp_senders() {
    UdpSenders senders;
    ModelStore<float> store;
    NavigationState<float> nav;
    store.set_navigation(&nav);
    Nmea0183Input<float> nmea(store);
    uint64_t now = 1;
    auto retire = [&](ReceiverId id) { nmea.disconnect(id.source, id.peer, now); };
    const char* line = "$GPRMC,123519,A,4800.000,N,01131.000,E,8.5,084.4,311226,003.1,W";
    for (size_t i = 1; i <= FixHistory::Capacity + 1; ++i) {
        REQUIRE(senders.touch({10,i}, now, nav.longest_freshness(), retire));
        REQUIRE(nmea.feed_line(line, 10, now, false, ship_data_model::SensorSource::tcp, i));
        REQUIRE(store.snapshot(now)[Q::Position].peer == i);
        now += nav.longest_freshness() + 1;
    }
    REQUIRE(store.snapshot(now).source_overflows == 0);
}

int main() {
    retire_udp_senders();
    for (bool tcp : {false,true})
        for (bool reverse : {false,true}) replay(tcp, reverse);
}
