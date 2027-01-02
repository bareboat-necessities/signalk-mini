#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <string>
#include <unistd.h>

#include <signalk_mini/config.hpp>
#include "../linux/config_loader.hpp"

#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1); } } while (0)

static std::string write_config() {
    char path[] = "/tmp/signalk-mini-ubx-config-XXXXXX";
    const int fd = ::mkstemp(path);
    REQUIRE(fd >= 0);
    ::close(fd);
    std::ofstream out(path);
    out <<
        "identity = { server_name=\"test\"; server_version=\"0.1\"; signalk_version=\"1.8.2\"; self=\"vessels.urn:mrn:signalk:uuid:11111111-2222-4333-8444-555555555555\"; };\n"
        "publisher = { send_current_values_on_connect=false; current_value_timeout_ms=5000; };\n"
        "signalk = { host=\"127.0.0.1\"; port=20223; websocket={enabled=false;}; };\n"
        "connectors = (\n"
        " { enabled=true; label=\"ubx-net\"; protocol=\"ubx\"; transport=\"tcp_client\";\n"
        "   tcp_client={host=\"127.0.0.1\";port=4242;}; ubx={configure_receiver=false;};\n"
        "   reconnect={enabled=true;initial_delay_ms=25;maximum_delay_ms=200;}; },\n"
        " { enabled=false; label=\"gpsd\"; protocol=\"gpsd\"; transport=\"tcp_client\";\n"
        "   tcp_client={host=\"127.0.0.1\";port=2947;}; gpsd={device=\"/dev/ttyACM0\";include_sky=false;include_gst=true;}; },\n"
        " { enabled=true; label=\"can\"; protocol=\"nmea2000\"; transport=\"can\"; can={interface=\"vcan1\";}; access={allow_tx=true;}; nmea2000={format=\"can\"; address=35; unique_number=1234;}; },\n"
        " { enabled=true; label=\"ngt\"; protocol=\"nmea2000\"; transport=\"serial\"; serial={device=\"/dev/a\";}; nmea2000={format=\"actisense\";}; },\n"
        " { enabled=true; label=\"ydnu\"; protocol=\"nmea2000\"; transport=\"serial\"; serial={device=\"/dev/b\";}; nmea2000={format=\"ydraw\";}; },\n"
        " { enabled=true; label=\"w2k\"; protocol=\"nmea2000\"; transport=\"udp\"; udp={listen_port=2002;}; nmea2000={format=\"n2k_ascii\";}; },\n"
        " { enabled=true; label=\"ikonvert\"; protocol=\"nmea2000\"; transport=\"serial\"; serial={device=\"/dev/c\";}; nmea2000={format=\"ikonvert\";}; },\n"
        " { enabled=true; label=\"navlink\"; protocol=\"nmea2000\"; transport=\"tcp_client\"; tcp_client={host=\"127.0.0.1\";port=2000;}; nmea2000={format=\"navlink2\";}; }\n"
        ");\n";
    out.close();
    return path;
}

int main() {
    const std::string path = write_config();
    signalk_mini_linux::ConfigLoader loader;
    std::string error;
    REQUIRE(loader.load_file(path.c_str(), error));
    ::unlink(path.c_str());
    REQUIRE(loader.config.connector_count == 8);
    REQUIRE(std::string(loader.config.identity.signalk_version) == "1.8.2");
    REQUIRE(std::string(loader.config.identity.self) == "vessels.urn:mrn:signalk:uuid:11111111-2222-4333-8444-555555555555");
    REQUIRE(!loader.config.publisher.send_current_values_on_connect);
    REQUIRE(loader.config.publisher.current_value_timeout_ms == 5000);

    const auto& ubx = loader.config.connectors[0];
    REQUIRE(ubx.protocol.kind == signalk_mini::ConnectorProtocol::Ubx);
    REQUIRE(!ubx.protocol.ubx.configure_receiver);
    REQUIRE(ubx.transport.kind == signalk_mini::ConnectorTransport::TcpClient);
    REQUIRE(std::string(ubx.transport.tcp_client.host) == "127.0.0.1");
    REQUIRE(ubx.transport.tcp_client.port == 4242);
    REQUIRE(ubx.reconnect.enabled);
    REQUIRE(ubx.reconnect.initial_delay_ms == 25);
    REQUIRE(ubx.reconnect.maximum_delay_ms == 200);

    const auto& gpsd = loader.config.connectors[1];
    REQUIRE(gpsd.protocol.kind == signalk_mini::ConnectorProtocol::Gpsd);
    REQUIRE(std::string(gpsd.protocol.gpsd.device) == "/dev/ttyACM0");
    REQUIRE(!gpsd.protocol.gpsd.include_sky);
    REQUIRE(gpsd.protocol.gpsd.include_gst);

    using signalk_mini::ConnectorTransport;
    using signalk_mini::Nmea2000Format;
    const auto* n2k = loader.config.connectors + 2;
    const Nmea2000Format formats[] = {Nmea2000Format::Can, Nmea2000Format::Actisense, Nmea2000Format::YdRaw, Nmea2000Format::N2kAscii,
                                      Nmea2000Format::Ikonvert, Nmea2000Format::Ikonvert};
    const ConnectorTransport transports[] = {ConnectorTransport::Can, ConnectorTransport::Serial, ConnectorTransport::Serial, ConnectorTransport::Udp,
                                             ConnectorTransport::Serial, ConnectorTransport::TcpClient};
    for (int i = 0; i < 6; ++i) {
        REQUIRE(n2k[i].protocol.kind == signalk_mini::ConnectorProtocol::Nmea2000);
        REQUIRE(n2k[i].protocol.nmea2000.format == formats[i] && n2k[i].transport.kind == transports[i]);
    }
    REQUIRE(std::string(n2k[0].transport.can.interface_name) == "vcan1");
    REQUIRE(n2k[0].access.allow_tx && n2k[0].protocol.nmea2000.address == 35 && n2k[0].protocol.nmea2000.unique_number == 1234);
    REQUIRE(!n2k[1].access.allow_tx && n2k[1].protocol.nmea2000.address == 110 && n2k[1].protocol.nmea2000.unique_number == 0);
    REQUIRE(n2k[1].transport.serial.baud == 115200 && n2k[2].transport.serial.baud == 38400 && n2k[4].transport.serial.baud == 230400);
    REQUIRE(n2k[3].transport.udp.listen_port == 2002);
    return 0;
}
