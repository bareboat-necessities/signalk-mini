// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

// NMEA 2000 connectors from the wire to the Signal K stream.

#include <arpa/inet.h>
#include <fcntl.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <netinet/in.h>
#include <stdlib.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#include <n2k/library.hpp>
#include <signalk_mini.hpp>

#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr, "FAILED %s:%d: %s\n", __FILE__, __LINE__, #x); std::exit(1); } } while (0)

using namespace signalk_mini;
using App = SignalKMiniApp<float>;
using StartupError = MiniSignalKServer<float>::StartupError;

namespace {
struct Fd {
    int fd = -1;
    ~Fd() { reset(); }
    void reset(int next = -1) {
        if (fd >= 0) ::close(fd);
        fd = next;
    }
};

sockaddr_in loopback(uint16_t port) {
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    address.sin_port = htons(port);
    return address;
}

// A free port, with the socket bound to it.
uint16_t bind_any(Fd& socket, int type) {
    socket.reset(::socket(AF_INET, type | SOCK_NONBLOCK, 0));
    const int one = 1;
    REQUIRE(::setsockopt(socket.fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one)) == 0);
    sockaddr_in address = loopback(0);
    REQUIRE(::bind(socket.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);
    socklen_t length = sizeof(address);
    REQUIRE(::getsockname(socket.fd, reinterpret_cast<sockaddr*>(&address), &length) == 0);
    return ntohs(address.sin_port);
}
uint16_t free_port(int type) {
    Fd socket;
    return bind_any(socket, type);
}

void send_bytes(int fd, const std::string& bytes) { REQUIRE(::write(fd, bytes.data(), bytes.size()) == static_cast<ssize_t>(bytes.size())); }

std::string yd_line(const tN2kMsg& message, uint8_t source) {
    char text[32];
    std::snprintf(text, sizeof(text), "17:33:21.107 R %08X", static_cast<unsigned>(3ul << 26 | message.PGN << 8 | source));
    std::string line = text;
    for (int i = 0; i < message.DataLen; ++i) {
        std::snprintf(text, sizeof(text), " %02X", message.Data[i]);
        line += text;
    }
    return line + "\r\n";
}

std::string ascii_line(const tN2kMsg& message, uint8_t source) {
    char text[40];
    std::snprintf(text, sizeof(text), "A173321.107 %02XFF3 %05lX ", source, message.PGN);
    std::string line = text;
    for (int i = 0; i < message.DataLen; ++i) {
        std::snprintf(text, sizeof(text), "%02X", message.Data[i]);
        line += text;
    }
    return line;
}

std::string actisense(const tN2kMsg& message, uint8_t source) {
    std::string content{'\x93', static_cast<char>(11 + message.DataLen), 3, static_cast<char>(message.PGN), static_cast<char>(message.PGN >> 8),
                        static_cast<char>(message.PGN >> 16), '\xff', static_cast<char>(source), 0, 0, 0, 0, static_cast<char>(message.DataLen)};
    content.append(reinterpret_cast<const char*>(message.Data), static_cast<size_t>(message.DataLen));
    unsigned sum = 0;
    for (char c : content) sum += static_cast<uint8_t>(c);
    content.push_back(static_cast<char>(-sum));
    std::string out("\x10\x02");
    for (char c : content) out.append(c == '\x10' ? 2 : 1, c);
    return out + "\x10\x03";
}

std::string ikonvert_line(const tN2kMsg& message, uint8_t source) {
    static const char digits[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
    std::string line = "!PDGY," + std::to_string(message.PGN) + ",3," + std::to_string(source) + ",255,1.5,";
    for (int i = 0; i < message.DataLen; i += 3) {
        uint32_t bits = 0;
        for (int j = 0; j < 3; ++j) bits = bits << 8 | (i + j < message.DataLen ? message.Data[i + j] : 0u);
        for (int j = 0; j < 4 && i + j <= message.DataLen; ++j) line += digits[bits >> (18 - 6 * j) & 63];
    }
    return line + "\r\n";
}

std::string with_checksum(const std::string& sentence) {
    unsigned sum = 0;
    for (size_t i = 1; i < sentence.size(); ++i) sum ^= static_cast<uint8_t>(sentence[i]);
    char text[8];
    std::snprintf(text, sizeof(text), "*%02X\r\n", sum);
    return sentence + text;
}

std::string pcdin(const tN2kMsg& message, uint8_t source) {
    char text[40];
    std::snprintf(text, sizeof(text), "$PCDIN,%06lX,000C72EA,%02X,", message.PGN, source);
    std::string sentence = text;
    for (int i = 0; i < message.DataLen; ++i) {
        std::snprintf(text, sizeof(text), "%02X", message.Data[i]);
        sentence += text;
    }
    return with_checksum(sentence);
}

// One sentence for each CAN frame of a fast-packet message.
std::vector<std::string> mxpgn(const tN2kMsg& message, uint8_t source) {
    std::vector<std::string> sentences;
    for (int at = 0, number = 0; at < message.DataLen; ++number) {
        uint8_t data[8] = {static_cast<uint8_t>(number), static_cast<uint8_t>(message.DataLen)};
        for (int i = number ? 1 : 2; i < 8; ++i) data[i] = at < message.DataLen ? message.Data[at++] : 0xff;
        char text[40];
        std::snprintf(text, sizeof(text), "$MXPGN,%06lX,38%02X,", message.PGN, source);
        std::string sentence = text;
        for (int i = 7; i >= 0; --i) {
            std::snprintf(text, sizeof(text), "%02X", data[i]);
            sentence += text;
        }
        sentences.push_back(with_checksum(sentence));
    }
    return sentences;
}

// A pseudo-terminal behind a fixed name, like a USB gateway behind a udev link.
struct Gateway {
    char directory[40] = "/tmp/signalk-mini-n2k-XXXXXX";
    std::string path;
    Fd master;

    Gateway() {
        REQUIRE(::mkdtemp(directory));
        path = std::string(directory) + "/gateway";
    }
    ~Gateway() {
        unplug();
        ::rmdir(directory);
    }
    void plug_in() {
        master.reset(::posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK));
        REQUIRE(master.fd >= 0 && ::grantpt(master.fd) == 0 && ::unlockpt(master.fd) == 0);
        REQUIRE(::symlink(::ptsname(master.fd), path.c_str()) == 0);
    }
    void unplug() {
        ::unlink(path.c_str());
        master.reset();
    }
    std::string take() const {
        char bytes[200];
        const ssize_t n = ::read(master.fd, bytes, sizeof(bytes));
        return n > 0 ? std::string(bytes, static_cast<size_t>(n)) : std::string();
    }
};

ConnectorConfig connector(const char* label, ConnectorTransport transport, Nmea2000Format format) {
    ConnectorConfig config;
    config.enabled = true;
    config.label = label;
    config.protocol.kind = ConnectorProtocol::Nmea2000;
    config.protocol.nmea2000.format = format;
    config.transport.kind = transport;
    config.transport.tcp_client.port = config.transport.tcp_server.port = config.transport.udp.listen_port = 1;
    config.transport.serial.device = "/nonexistent/gateway";
    config.transport.serial.baud = 115200;
    config.reconnect.initial_delay_ms = 20;
    config.reconnect.maximum_delay_ms = 50;
    return config;
}

SignalKMiniConfig server(const ConnectorConfig* connectors, size_t count) {
    SignalKMiniConfig config;
    config.signalk.host = "127.0.0.1";
    config.signalk.port = free_port(SOCK_STREAM);
    config.signalk.websocket.enabled = false;
    config.connectors = connectors;
    config.connector_count = count;
    return config;
}

// Runs the server and collects what a Signal K client receives.
struct Session {
    App app;
    Fd client;
    std::string stream;

    explicit Session(const SignalKMiniConfig& config) : app(config) {
        REQUIRE(app.begin());
        client.reset(::socket(AF_INET, SOCK_STREAM, 0));
        const sockaddr_in address = loopback(config.signalk.port);
        REQUIRE(::connect(client.fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
        REQUIRE(::fcntl(client.fd, F_SETFL, O_NONBLOCK) == 0);
        REQUIRE(wait([&] { return stream.find("\"self\"") != std::string::npos; }));
        send_bytes(client.fd, "{\"subscribe\":\"all\"}\r\n");
        wait([] { return false; }, 20);
    }
    template<typename F>
    bool wait(F&& done, int milliseconds = 3000) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(milliseconds);
        do {
            app.tick();
            char bytes[2048];
            for (ssize_t n; (n = ::read(client.fd, bytes, sizeof(bytes))) > 0;) stream.append(bytes, static_cast<size_t>(n));
            if (done()) return true;
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        } while (std::chrono::steady_clock::now() < end);
        return false;
    }
    // Whether one delta of this source has the text. Forgets that delta.
    bool sends(const std::string& source, const std::string& text) {
        const bool found = wait([&] {
            for (size_t start = 0, end; (end = stream.find('\n', start)) != std::string::npos; start = end + 1) {
                const std::string line = stream.substr(start, end - start);
                if (line.find("\"label\":\"" + source + "\"") != std::string::npos && line.find(text) != std::string::npos) {
                    stream.erase(start, end + 1 - start);
                    return true;
                }
            }
            return false;
        });
        if (!found) std::fprintf(stderr, "no %s from %s in:\n%s\n", text.c_str(), source.c_str(), stream.c_str());
        return found;
    }
    bool battery(uint8_t instance) { return app.store().model().batteries.banks.find(instance) != nullptr; }
};

void rejected_configurations() {
    auto error = [](const ConnectorConfig& connector) {
        const auto config = server(&connector, 1);
        App app(config);
        return app.begin() ? StartupError::None : app.last_startup_error();
    };
    auto config = connector("x", ConnectorTransport::Udp, Nmea2000Format::None);
    REQUIRE(error(config) == StartupError::InvalidConnectorProtocolConfig);
    config.protocol.nmea2000.format = Nmea2000Format::Can;
    REQUIRE(error(config) == StartupError::InvalidConnectorProtocolConfig);
    config.protocol.nmea2000.format = Nmea2000Format::YdRaw;
    config.access.allow_tx = true;
    config.transport.udp.remote_host = "127.0.0.1";
    config.transport.udp.remote_port = 1;
    REQUIRE(error(config) == StartupError::InvalidConnectorProtocolConfig);
    REQUIRE(error(connector("x", ConnectorTransport::TcpServer, Nmea2000Format::YdRaw)) == StartupError::InvalidConnectorProtocolConfig);
    REQUIRE(error(connector("x", ConnectorTransport::Can, Nmea2000Format::YdRaw)) == StartupError::InvalidConnectorProtocolConfig);
    config = connector("x", ConnectorTransport::Can, Nmea2000Format::Can);
    config.transport.can.interface_name = "";
    REQUIRE(error(config) == StartupError::InvalidConnectorTransportConfig);
    config = connector("x", ConnectorTransport::Can, Nmea2000Format::Can);
    config.protocol.kind = ConnectorProtocol::Nmea0183;
    REQUIRE(error(config) == StartupError::InvalidConnectorProtocolConfig);
    // Only a CAN interface can send, and only from a valid address.
    config = connector("x", ConnectorTransport::Can, Nmea2000Format::Can);
    config.transport.can.interface_name = "missing0";
    config.access.allow_tx = true;
    REQUIRE(error(config) == StartupError::None);
    config.protocol.nmea2000.address = 252;
    REQUIRE(error(config) == StartupError::InvalidConnectorProtocolConfig);
    config.protocol.nmea2000.address = 251;
    config.protocol.nmea2000.unique_number = n2k::MaxUniqueNumber + 1;
    REQUIRE(error(config) == StartupError::InvalidConnectorProtocolConfig);
    config.protocol.nmea2000.unique_number = n2k::MaxUniqueNumber;
    config.access.allow_rx = false;
    REQUIRE(error(config) == StartupError::InvalidConnectorProtocolConfig);
    // A device that is missing is an error only if it may not come later.
    config = connector("x", ConnectorTransport::Serial, Nmea2000Format::Actisense);
    config.reconnect.initial_delay_ms = 0;
    REQUIRE(error(config) == StartupError::InvalidConnectorReconnectConfig);
    config.reconnect.enabled = false;
    REQUIRE(error(config) == StartupError::ConnectorStartFailed);
    config.reconnect.enabled = true;
    config.reconnect.initial_delay_ms = 20;
    REQUIRE(error(config) == StartupError::None);
}

void network() {
    Fd listener, gateway;
    ConnectorConfig connectors[] = {connector("yden", ConnectorTransport::TcpClient, Nmea2000Format::YdRaw),
                                    connector("w2k", ConnectorTransport::Udp, Nmea2000Format::N2kAscii)};
    connectors[0].transport.tcp_client.port = bind_any(listener, SOCK_STREAM);
    REQUIRE(::listen(listener.fd, 2) == 0);
    const uint16_t udp = connectors[1].transport.udp.listen_port = free_port(SOCK_DGRAM);
    Session session(server(connectors, 2));
    auto accept = [&] {
        return session.wait([&] {
            gateway.reset(::accept(listener.fd, nullptr, nullptr));
            return gateway.fd >= 0;
        });
    };
    REQUIRE(accept());

    // Two devices behind one gateway, reporting the same value at once.
    tN2kMsg wind, other, battery;
    SetN2kPGN130306(wind, 1, 5, 1, N2kWind_Apparent);
    SetN2kPGN130306(other, 1, 7, 2, N2kWind_Apparent);
    send_bytes(gateway.fd, yd_line(wind, 20) + yd_line(other, 21));
    REQUIRE(session.sends("yden-20", "environment.wind.speedApparent"));
    REQUIRE(session.sends("yden-21", "environment.wind.speedApparent"));

    // A line in two pieces, then a lost connection.
    SetN2kPGN127508(battery, 1, 12.5, 3, 293.15, 1);
    const std::string line = yd_line(battery, 30);
    send_bytes(gateway.fd, line.substr(0, 30));
    session.wait([] { return false; }, 20);
    send_bytes(gateway.fd, line.substr(30));
    REQUIRE(session.sends("yden-30", "electrical.batteries.1.voltage"));
    send_bytes(gateway.fd, line.substr(0, 30));
    session.wait([] { return false; }, 20);
    gateway.reset();
    REQUIRE(session.wait([&] { return !session.battery(1); }));
    REQUIRE(accept());
    send_bytes(gateway.fd, line);
    REQUIRE(session.sends("yden-30", "electrical.batteries.1.voltage"));
    REQUIRE(session.app.nmea2000_error_count() == 0);

    Fd sender;
    sender.reset(::socket(AF_INET, SOCK_DGRAM, 0));
    const sockaddr_in address = loopback(udp);
    REQUIRE(::connect(sender.fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
    tN2kMsg depth;
    SetN2kPGN128267(depth, 1, 8.5, 0.5);
    send_bytes(sender.fd, ascii_line(wind, 5) + "\r\n" + ascii_line(depth, 6));
    REQUIRE(session.sends("w2k-6", "environment.depth.belowSurface"));
    send_bytes(sender.fd, "hello");
    REQUIRE(session.wait([&] { return session.app.nmea2000_error_count() == 1; }));
}

void serial() {
    Gateway gateway;
    ConnectorConfig ngt = connector("ngt", ConnectorTransport::Serial, Nmea2000Format::Actisense);
    ngt.transport.serial.device = gateway.path.c_str();
    Session session(server(&ngt, 1));
    REQUIRE(session.app.connector_waiting_for_device(0) && !session.app.connector_waiting_for_device(1));

    const std::string receive_all("\x10\x02\xa1\x03\x11\x02\x00\x49\x10\x03", 10);
    tN2kMsg battery;
    SetN2kPGN127508(battery, 1, 12.5, 3, 293.15, 1);
    for (int i = 0; i < 2; ++i) {
        gateway.plug_in();
        std::string command;
        REQUIRE(session.wait([&] { return (command += gateway.take()).size() >= receive_all.size(); }));
        REQUIRE(command == receive_all && !session.app.connector_waiting_for_device(0));
        // Without an answer, which a gateway may miss while it starts, again.
        if (i) {
            command.clear();
            REQUIRE(session.wait([&] { return (command += gateway.take()).size() >= receive_all.size(); }, 8000));
            REQUIRE(command == receive_all);
        }
        send_bytes(gateway.master.fd, actisense(battery, 16));
        REQUIRE(session.sends("ngt-16", "electrical.batteries.1.voltage") && session.battery(1));
        gateway.unplug();
        REQUIRE(session.wait([&] { return session.app.connector_waiting_for_device(0); }));
        REQUIRE(!session.battery(1));
    }

    gateway.plug_in();
    ConnectorConfig yd = connector("ydnu", ConnectorTransport::Serial, Nmea2000Format::YdRaw);
    yd.transport.serial.device = gateway.path.c_str();
    Session second(server(&yd, 1));
    REQUIRE(gateway.take() == "0\n");
    send_bytes(gateway.master.fd, yd_line(battery, 8));
    REQUIRE(second.sends("ydnu-8", "electrical.batteries.1.voltage"));
}

void connect_to(Fd& socket, int type, uint16_t port) {
    socket.reset(::socket(AF_INET, type, 0));
    const sockaddr_in address = loopback(port);
    REQUIRE(::connect(socket.fd, reinterpret_cast<const sockaddr*>(&address), sizeof(address)) == 0);
}

void ikonvert() {
    const std::string start = "$PDGY,N2NET_INIT,ALL\r\n", off_bus = "$PDGY,000000,,,,,,,\r\n", on_bus = "$PDGY,000000,4,,5,482,1,0\r\n";
    tN2kMsg battery, other;
    SetN2kPGN127508(battery, 1, 12.5, 3, 293.15, 1);
    SetN2kPGN127508(other, 2, 12.5, 3, 293.15, 1);

    Fd listener, gateway, sender;
    Gateway usb;
    usb.plug_in();
    ConnectorConfig connectors[] = {connector("navlink", ConnectorTransport::TcpClient, Nmea2000Format::Ikonvert),
                                    connector("udp", ConnectorTransport::Udp, Nmea2000Format::Ikonvert),
                                    connector("usb", ConnectorTransport::Serial, Nmea2000Format::Ikonvert)};
    connectors[0].transport.tcp_client.port = bind_any(listener, SOCK_STREAM);
    REQUIRE(::listen(listener.fd, 2) == 0);
    const uint16_t udp = connectors[1].transport.udp.listen_port = free_port(SOCK_DGRAM);
    connectors[2].transport.serial.device = usb.path.c_str();
    Session session(server(connectors, 3));
    REQUIRE(session.wait([&] { return (gateway.fd = ::accept4(listener.fd, nullptr, nullptr, SOCK_NONBLOCK)) >= 0; }));

    // A network gateway gets the start command only when it asks for it.
    std::string commands;
    auto receive = [&] {
        char bytes[100];
        const ssize_t n = ::read(gateway.fd, bytes, sizeof(bytes));
        if (n > 0) commands.append(bytes, static_cast<size_t>(n));
        return commands.size() >= start.size();
    };
    send_bytes(gateway.fd, on_bus + ikonvert_line(battery, 30));
    REQUIRE(session.sends("navlink-30", "electrical.batteries.1.voltage") && !receive());
    send_bytes(gateway.fd, off_bus);
    REQUIRE(session.wait(receive) && commands == start);
    send_bytes(gateway.fd, "$PDGY,ACK,N2NET_INIT,ALL\r\n" + on_bus);
    session.wait([] { return false; }, 50);
    receive();
    REQUIRE(commands == start);

    connect_to(sender, SOCK_DGRAM, udp);
    send_bytes(sender.fd, off_bus + ikonvert_line(other, 31));
    REQUIRE(session.sends("udp-31", "electrical.batteries.2.voltage"));

    REQUIRE(usb.take() == start);
    send_bytes(usb.master.fd, off_bus);
    REQUIRE(session.wait([&] { return usb.take() == start; }));
    send_bytes(usb.master.fd, ikonvert_line(battery, 32));
    REQUIRE(session.sends("usb-32", "electrical.batteries.1.voltage"));
    REQUIRE(session.app.nmea2000_error_count() == 0 && session.app.nmea2000_message_count() == 3);
}

// $PCDIN and $MXPGN between the sentences of an NMEA 0183 connector.
void in_nmea0183() {
    auto nmea0183 = [](const char* label, ConnectorTransport transport) {
        ConnectorConfig config = connector(label, transport, Nmea2000Format::None);
        config.protocol.kind = ConnectorProtocol::Nmea0183;
        config.protocol.nmea0183.validate_checksum = true;
        config.protocol.nmea0183.validate_checksum_configured = true;
        return config;
    };
    Fd listener, gateway, first, second, sender;
    Gateway usb;
    usb.plug_in();
    ConnectorConfig connectors[] = {nmea0183("client", ConnectorTransport::TcpClient), nmea0183("server", ConnectorTransport::TcpServer),
                                    nmea0183("udp", ConnectorTransport::Udp), nmea0183("usb", ConnectorTransport::Serial)};
    connectors[0].transport.tcp_client.port = bind_any(listener, SOCK_STREAM);
    REQUIRE(::listen(listener.fd, 2) == 0);
    connectors[1].transport.tcp_server.host = "127.0.0.1";
    const uint16_t tcp = connectors[1].transport.tcp_server.port = free_port(SOCK_STREAM);
    const uint16_t udp = connectors[2].transport.udp.listen_port = free_port(SOCK_DGRAM);
    connectors[3].transport.serial.device = usb.path.c_str();
    Session session(server(connectors, 4));
    REQUIRE(session.wait([&] { return (gateway.fd = ::accept(listener.fd, nullptr, nullptr)) >= 0; }));

    tN2kMsg battery[5], fix, longest;
    for (uint8_t i = 0; i < 5; ++i) SetN2kPGN127508(battery[i], i, 12.5, 3, 293.15, 1);
    SetN2kGNSS(fix, 1, 20000, 43200, 60.125, 24.5, 12.5, N2kGNSSt_GPS, N2kGNSSm_GNSSfix, 9, 0.8);
    SetN2kPGN129540(longest, 1, N2kDD072_Unavailable);
    for (uint8_t i = 0; i < 18; ++i) {
        tSatelliteInfo satellite;
        satellite.PRN = static_cast<uint8_t>(i + 1);
        satellite.Elevation = 0.5;
        satellite.Azimuth = 0.1 * i;
        satellite.SNR = 40;
        satellite.RangeResiduals = 0;
        satellite.UsageStatus = N2kDD124_UsedInSolutionWithoutDifferentialCorrections;
        REQUIRE(AppendN2kPGN129540(longest, satellite));
    }
    REQUIRE(longest.DataLen == 219);

    // Both kinds of sentences, a tag block, and a sentence in two pieces.
    const std::string depth = with_checksum("$SDDBT,,f,8.5,M,,F"), tag = "\\s:mux*3F\\";
    send_bytes(gateway.fd, depth + tag + pcdin(battery[0], 30).substr(0, 30));
    REQUIRE(session.sends("client", "environment.depth"));
    send_bytes(gateway.fd, pcdin(battery[0], 30).substr(30));
    REQUIRE(session.sends("client-n2k-30", "electrical.batteries.0.voltage"));
    send_bytes(gateway.fd, pcdin(longest, 31));
    REQUIRE(session.sends("client-n2k-31", "navigation.gnss.satellitesInView"));
    for (const auto& sentence : mxpgn(fix, 32)) send_bytes(gateway.fd, sentence + depth);
    REQUIRE(session.sends("client-n2k-32", "navigation.position"));

    // Damaged and unknown messages, and requests to send.
    const auto errors = [&] { return session.app.nmea2000_error_count(); };
    const auto before = errors();
    REQUIRE(before == 0 && session.app.nmea2000_message_count() == 3);
    std::string bad = pcdin(battery[1], 30);
    bad[30] ^= 1;
    send_bytes(gateway.fd, bad + with_checksum("$PCDIN,01F119,0,0F,2") + "$PCDIN,01F119,00000000,0F,2AAF00D1067414FF\r\n" + with_checksum("$MXPGN,01F119,3801,00"));
    REQUIRE(session.wait([&] { return errors() == before + 4; }));
    send_bytes(gateway.fd, with_checksum("$MXPGN,01F214,B801,FFFFFFFFFFFFFF01") + with_checksum("$PCDIN,01FFFF,0,0F,2A") + depth);
    REQUIRE(session.sends("client", "environment.depth") && errors() == before + 4 && !session.battery(1));

    // The same device address behind two senders: two devices. Their frames
    // do not mix, and one goes without the other.
    connect_to(first, SOCK_STREAM, tcp);
    connect_to(second, SOCK_STREAM, tcp);
    send_bytes(first.fd, pcdin(battery[2], 40));
    REQUIRE(session.sends("server-1-n2k-40", "electrical.batteries.2.voltage"));
    send_bytes(second.fd, pcdin(battery[3], 40));
    REQUIRE(session.sends("server-2-n2k-40", "electrical.batteries.3.voltage"));
    const auto one = mxpgn(fix, 41);
    for (const auto& sentence : one) {
        send_bytes(first.fd, sentence);
        session.wait([] { return false; }, 3);
        if (&sentence != &one.back()) send_bytes(second.fd, sentence);
    }
    REQUIRE(session.sends("server-1-n2k-41", "navigation.position") && session.stream.find("server-2-n2k-41") == std::string::npos);
    first.reset();
    REQUIRE(session.wait([&] { return !session.battery(2); }) && session.battery(3) && session.battery(0));
    gateway.reset();
    REQUIRE(session.wait([&] { return !session.battery(0); }) && session.battery(3));

    connect_to(sender, SOCK_DGRAM, udp);
    send_bytes(sender.fd, depth + pcdin(battery[4], 50));
    REQUIRE(session.wait([&] { return session.stream.find("-n2k-50\"") != std::string::npos; }) && session.battery(4));
    send_bytes(usb.master.fd, depth + pcdin(longest, 60) + pcdin(battery[1], 60));
    REQUIRE(session.sends("usb-n2k-60", "electrical.batteries.1.voltage"));
}

// Needs a virtual CAN interface:
//   modprobe vcan && ip link add vcan0 type vcan && ip link set vcan0 up
bool can() {
    ConnectorConfig bus = connector("can", ConnectorTransport::Can, Nmea2000Format::Can);
    bus.transport.can.interface_name = "vcan0";
    const unsigned index = ::if_nametoindex("vcan0");
    if (!index) return false;
    Fd sender;
    sender.reset(::socket(PF_CAN, SOCK_RAW, CAN_RAW));
    sockaddr_can address{};
    address.can_family = AF_CAN;
    address.can_ifindex = static_cast<int>(index);
    REQUIRE(::bind(sender.fd, reinterpret_cast<sockaddr*>(&address), sizeof(address)) == 0);

    Session session(server(&bus, 1));
    REQUIRE(!session.app.connector_waiting_for_device(0));
    auto send = [&](uint32_t id, const uint8_t* data, size_t size) {
        can_frame frame{};
        frame.can_id = id;
        frame.can_dlc = static_cast<uint8_t>(size);
        memcpy(frame.data, data, size);
        REQUIRE(::write(sender.fd, &frame, sizeof(frame)) == static_cast<ssize_t>(sizeof(frame)));
    };
    tN2kMsg battery, fix;
    SetN2kPGN127508(battery, 1, 12.5, 3, 293.15, 1);
    send(0x123, battery.Data, 8); // not NMEA 2000
    send(CAN_EFF_FLAG | 6u << 26 | 127508u << 8 | 30, battery.Data, 8);
    REQUIRE(session.sends("can-30", "electrical.batteries.1.voltage"));
    REQUIRE(session.app.nmea2000_message_count() == 1);
    SetN2kGNSS(fix, 1, 20000, 43200, 60.125, 24.5, 12.5, N2kGNSSt_GPS, N2kGNSSm_GNSSfix, 9, 0.8);
    for (int at = 0, number = 0; at < fix.DataLen; ++number) {
        uint8_t data[8] = {static_cast<uint8_t>(number), static_cast<uint8_t>(fix.DataLen)};
        for (int i = number ? 1 : 2; i < 8; ++i) data[i] = at < fix.DataLen ? fix.Data[at++] : 0xff;
        send(CAN_EFF_FLAG | 3u << 26 | 129029u << 8 | 20, data, 8);
    }
    REQUIRE(session.sends("can-20", "navigation.position"));

    // Without allow_tx it stays silent, whatever it is asked for.
    tN2kMsg who;
    SetN2kPGN59904(who, 255, 60928);
    send(CAN_EFF_FLAG | 6u << 26 | 59904u << 8 | 255u << 8 | 30, who.Data, 3);
    REQUIRE(!session.app.transmit_nmea2000(battery) && session.app.nmea2000_address(0) == n2k::NoAddress);
    session.wait([] { return false; }, 400);
    can_frame frame{};
    REQUIRE(::fcntl(sender.fd, F_SETFL, O_NONBLOCK) == 0);
    REQUIRE(::read(sender.fd, &frame, sizeof(frame)) < 0);
    return true;
}

// The server as a device of the bus, next to one of the test.
void can_sends() {
    async_event_loop::LinuxCanStream stream;
    REQUIRE(stream.open("vcan0"));
    n2k::NodeConfig peer;
    peer.address = 110; // the one that the server wants, too
    peer.unique_number = 0;
    n2k::Node node(peer, [](void* context, const n2k::CanFrame& frame) {
        return static_cast<async_event_loop::LinuxCanStream*>(context)->write_frame(frame.id, frame.size, frame.data);
    }, &stream);
    n2k::FrameAssembler assembler;
    std::vector<std::pair<uint32_t, uint8_t>> seen;
    std::string product;
    auto poll = [&] {
        node.poll();
        n2k::CanFrame frame;
        while (stream.read_frame(frame.id, frame.size, frame.data) == async_event_loop::LinuxCanStream::Result::Frame) {
            node.receive(frame);
            assembler.feed(frame, [&](const n2k::Message& message) {
                seen.emplace_back(message.pgn, message.source);
                if (message.pgn == 126996) product.assign(reinterpret_cast<const char*>(message.data), message.size);
            });
        }
    };
    auto sees = [&](uint32_t pgn, uint8_t source) {
        for (const auto& message : seen) if (message.first == pgn && message.second == source) return true;
        return false;
    };

    ConnectorConfig bus = connector("can", ConnectorTransport::Can, Nmea2000Format::Can);
    bus.transport.can.interface_name = "vcan0";
    bus.access.allow_tx = true;
    Session session(server(&bus, 1));
    tN2kMsg battery, fix;
    SetN2kPGN127508(battery, 1, 12.5, 3, 293.15, 1);
    REQUIRE(!session.app.transmit_nmea2000(battery)); // it has no address yet
    REQUIRE(session.wait([&] { poll(); return node.address() == 110 && session.app.nmea2000_address(0) == 111; }));

    SetN2kGNSS(fix, 1, 20000, 43200, 60.125, 24.5, 12.5, N2kGNSSt_GPS, N2kGNSSm_GNSSfix, 9, 0.8);
    REQUIRE(session.app.transmit_nmea2000(battery) && session.app.transmit_nmea2000(fix));
    REQUIRE(session.wait([&] { poll(); return sees(127508, 111) && sees(129029, 111); }));
    REQUIRE(!sees(127508, 110));
    tN2kMsg who;
    SetN2kPGN59904(who, 111, 126996);
    REQUIRE(node.send(who) && session.wait([&] { poll(); return sees(126996, 111); }));
    REQUIRE(product.find("signalk-mini") == 4);

    // It still receives, and does not take its own messages for data.
    REQUIRE(node.send(battery));
    REQUIRE(session.sends("can-110", "electrical.batteries.1.voltage"));
    REQUIRE(session.stream.find("can-111") == std::string::npos);
}
} // namespace

int main() {
    rejected_configurations();
    network();
    serial();
    ikonvert();
    in_nmea0183();
    const bool has_can = can();
    if (has_can) can_sends();
    if (!has_can && std::getenv("SIGNALK_MINI_REQUIRE_VCAN")) {
        std::fprintf(stderr, "vcan0 is missing\n");
        return 1;
    }
    std::printf("NMEA 2000 runtime tests passed%s\n", has_can ? "" : ", SocketCAN skipped: no vcan0");
    return 0;
}
