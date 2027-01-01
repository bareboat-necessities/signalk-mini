// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <memory>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <vector>

#include "stream_io.hpp"
#include <async_event_loop.hpp>
#include <nmea0183_connector.hpp>
#include <seatalk.hpp>
#include <ubx.hpp>
#if !defined(ARDUINO)
#include <gpsd.hpp>
#include <chrono>
#endif
#include "config.hpp"
#include "connection_registry.hpp"
#include "model_store.hpp"
#include "nmea0183_input.hpp"
#include "seatalk_input.hpp"
#include "types.hpp"
#include "ubx_input.hpp"
#include "udp_listener_stream.hpp"
#include "nmea2000_input.hpp"
#include <n2k/node.hpp>
#include <n2k/receiver.hpp>
#if !defined(ARDUINO)
#include "gpsd_input.hpp"
#endif

namespace signalk_mini {

// UDP has no disconnect callback. Retire idle sessions before dispatching a
// new datagram, including when a sender comes back on the same port.
class UdpSenders {
public:
    void reserve() { senders_.reserve(FixHistory::Capacity); }
    template<typename Retire>
    bool touch(ReceiverId id, uint64_t now, uint64_t idle_us, Retire retire) {
        bool found = false;
        for (size_t i = 0; i < senders_.size();) {
            auto& sender = senders_[i];
            if (now >= sender.last && now - sender.last > idle_us) {
                retire(sender.id);
                sender = senders_.back();
                senders_.pop_back();
                continue;
            }
            if (sender.id == id) {
                sender.last = now;
                found = true;
            }
            ++i;
        }
        if (found) return true;
        if (senders_.size() == FixHistory::Capacity) return false;
        senders_.push_back({id, now});
        return true;
    }
private:
    struct Sender { ReceiverId id; uint64_t last; };
    std::vector<Sender> senders_;
};

struct IConnectorModelListener {
    virtual ~IConnectorModelListener() = default;
    // Called after connector input changed the typed model.
    virtual void on_connector_model_changed() = 0;
};

// Runtime state for configured input/output connectors: transports (serial,
// TCP client/server, UDP), reconnect backoff, protocol decoding into the typed
// model, and SeaTalk transmit fan-out.
template<typename Real, size_t MaxConnectionsPerConnector>
class ConnectorRuntime {
public:
    ConnectorRuntime(const SignalKMiniConfig& config,
                     async_event_loop::EventLoop<>& loop,
                     ModelStore<Real>& store,
                     Nmea0183Input<Real>& nmea,
                     IConnectorModelListener& listener)
        : config_(config), loop_(loop), store_(store), nmea_(nmea), listener_(listener) {}

    ConnectorRuntime(const ConnectorRuntime&) = delete;
    ConnectorRuntime& operator=(const ConnectorRuntime&) = delete;

    // Creates a runtime slot per configured connector and starts the enabled ones.
    // On failure, failed_index names the connector that could not start.
    bool start(size_t& failed_index) {
        connector_slots_.clear();
        if (!config_.connectors || config_.connector_count == 0) return true;
        connector_slots_.reserve(config_.connector_count);
        for (size_t i = 0; i < config_.connector_count; ++i) {
            const ConnectorConfig& connector = config_.connectors[i];
            std::unique_ptr<ConnectorRuntimeSlot> slot(new ConnectorRuntimeSlot(*this, i));
            slot->config = connector;
            slot->connection_flags = ConnectionFlags{connector.access.allow_rx, connector.access.allow_tx};
            slot->nmea0183_validate_checksum = connector.protocol.kind == ConnectorProtocol::Nmea0183
                ? effective_nmea0183_validate_checksum(connector.protocol.nmea0183, connector.transport.kind)
                : false;
            slot->reconnect_delay_ms = connector.reconnect.initial_delay_ms;
            if (connector.protocol.kind == ConnectorProtocol::Ubx) slot->ubx_input.reset(new UbxInput<Real>(store_));
#if !defined(ARDUINO)
            if (connector.protocol.kind == ConnectorProtocol::Gpsd) {
                slot->gpsd_input.reset(new GpsdInput<Real>(store_, connector.protocol.gpsd.device,
                                                          connector.protocol.gpsd.include_sky,
                                                          connector.protocol.gpsd.include_gst));
                slot->gpsd_input->client().set_utc_clock([]() -> int64_t {
                    using namespace std::chrono;
                    return duration_cast<microseconds>(system_clock::now().time_since_epoch()).count();
                });
            }
#endif
            if (connector.protocol.kind == ConnectorProtocol::Nmea2000) {
                slot->nmea2000_input.reset(new Nmea2000Input<Real>(store_));
                slot->nmea2000_receiver.reset(new n2k::Receiver(receiver_format(connector.protocol.nmea2000.format)));
                if (connector.access.allow_tx) slot->nmea2000_node = make_nmea2000_node(*slot);
            }
            connector_slots_.push_back(std::move(slot));
            ConnectorRuntimeSlot& runtime = *connector_slots_.back();
            if (!connector.enabled) continue;
            if (connector.protocol.kind == ConnectorProtocol::Nmea0183) runtime.started = start_nmea0183_connector(runtime);
            else if (connector.protocol.kind == ConnectorProtocol::SeaTalk1) runtime.started = start_seatalk_connector(runtime);
            else if (connector.protocol.kind == ConnectorProtocol::Ubx) runtime.started = start_ubx_connector(runtime);
            else if (connector.protocol.kind == ConnectorProtocol::Nmea2000) runtime.started = start_nmea2000_connector(runtime);
#if !defined(ARDUINO)
            else if (connector.protocol.kind == ConnectorProtocol::Gpsd) runtime.started = start_gpsd_connector(runtime);
#endif
            if (!runtime.started) {
                failed_index = i;
                return false;
            }
        }
        return true;
    }

    bool transmit_seatalk_frame(const seatalk::SeaTalkFrame& frame) {
        if (frame.length == 0) return false;
        bool any = false;
        for (auto& ptr : connector_slots_) {
            if (!ptr) continue;
            ConnectorRuntimeSlot& slot = *ptr;
            if (!slot.started || !slot.connection_flags.allow_tx) continue;
            if (slot.config.protocol.kind == ConnectorProtocol::SeaTalk1) {
                if (transmit_seatalk_binary(slot, frame)) any = true;
            } else if (slot.config.protocol.kind == ConnectorProtocol::Nmea0183) {
                if (transmit_seatalk_over_nmea(slot, frame)) any = true;
            }
        }
        return any;
    }

    bool transmit_nmea2000(const tN2kMsg& message) {
        bool any = false;
        for (auto& slot : connector_slots_) {
            if (slot && slot->started && slot->nmea2000_node && slot->serial_event && slot->nmea2000_node->send(message)) any = true;
        }
        return any;
    }

    uint8_t nmea2000_address(size_t index) {
        if (index >= connector_slots_.size()) return n2k::NoAddress;
        ConnectorRuntimeSlot& slot = connector_slot(index);
        return slot.nmea2000_node && slot.serial_event ? slot.nmea2000_node->address() : n2k::NoAddress;
    }

    uint32_t reconnect_count() const {
        uint32_t total = 0;
        for (const auto& slot : connector_slots_) if (slot) total += slot->reconnect_count;
        return total;
    }

    template<typename Fn>
    void for_each_ubx_input(Fn&& fn) const {
        for (const auto& slot : connector_slots_) if (slot && slot->ubx_input) fn(*slot->ubx_input);
    }

#if !defined(ARDUINO)
    template<typename Fn>
    void for_each_gpsd_input(Fn&& fn) const {
        for (const auto& slot : connector_slots_) if (slot && slot->gpsd_input) fn(*slot->gpsd_input);
    }
#endif

    template<typename Fn>
    void for_each_nmea2000_receiver(Fn&& fn) const {
        for (const auto& slot : connector_slots_) if (slot && slot->nmea2000_receiver) fn(*slot->nmea2000_receiver);
    }

    // Whether a serial or CAN connector waits for its device to appear.
    bool waiting_for_device(size_t index) const {
        return index < connector_slots_.size() && reopens_device(connector_slot(index)) && loop_.valid(connector_slot(index).reconnect_event);
    }

private:
    static ship_data_model::SensorSource sensor_source_for_connector(const ConnectorConfig& connector) {
        if (connector.protocol.kind == ConnectorProtocol::Ubx) return ship_data_model::SensorSource::ubx;
        if (connector.protocol.kind == ConnectorProtocol::Gpsd) return ship_data_model::SensorSource::gpsd;
        if (connector.protocol.kind == ConnectorProtocol::Nmea2000) return ship_data_model::SensorSource::nmea2000;
        switch (connector.transport.kind) {
        case ConnectorTransport::Serial: return ship_data_model::SensorSource::serial;
        case ConnectorTransport::TcpClient:
        case ConnectorTransport::TcpServer:
        case ConnectorTransport::Udp: return ship_data_model::SensorSource::tcp;
        default: return ship_data_model::SensorSource::none;
        }
    }

    struct ConnectorTcpServerHandler : async_event_loop::ITcpLineServerHandler {
        ConnectorTcpServerHandler(ConnectorRuntime& owner_ref, size_t connector_index) : owner(owner_ref), index(connector_index) {}
        ConnectorRuntime& owner;
        size_t index;
        ConnectionRegistry<MaxConnectionsPerConnector> connections;

        void on_accept(async_event_loop::ITcpConnection& connection, const async_event_loop::TcpPeerInfo&) override {
            if (!connections.add(connection, owner.connector_connection_flags(index))) connection.close();
        }
        void on_line(async_event_loop::ITcpConnection& connection, async_event_loop::LineView line) override {
            if (!connections.allow_rx(connection)) return;
            char text[160];
            async_event_loop::line_to_cstr(line, text);
            owner.handle_connector_nmea_line(index, text, connections.session(connection));
        }
        void on_close(async_event_loop::ITcpConnection& connection) override {
            const auto peer = connections.session(connection);
            if (peer && connections.remove(connection))
                owner.nmea_.disconnect(static_cast<SourceId>(FirstConnectorSourceId + index), peer, owner.loop_.clock().micros());
        }
        void on_error(async_event_loop::ITcpConnection& connection, int) override {
            on_close(connection);
        }
        void on_too_many_connections(async_event_loop::ITcpConnection& connection) override { connection.close(); }
    };

    struct ConnectorTcpRawServerHandler : async_event_loop::ITcpServerHandler {
        ConnectorTcpRawServerHandler(ConnectorRuntime& owner_ref, size_t connector_index) : owner(owner_ref), index(connector_index) {}
        ConnectorRuntime& owner;
        size_t index;
        ConnectionRegistry<MaxConnectionsPerConnector> connections;

        void on_accept(async_event_loop::ITcpConnection& connection, const async_event_loop::TcpPeerInfo&) override {
            if ((owner.connector_protocol(index) == ConnectorProtocol::Ubx && connections.size() != 0) ||
                !connections.add(connection, owner.connector_connection_flags(index))) {
                connection.close();
                return;
            }
            owner.on_connector_raw_connected(index);
        }
        void on_data(async_event_loop::ITcpConnection& connection) override {
            if (!connections.allow_rx(connection)) return;
            owner.handle_connector_stream_bytes(index, connection, connections.session(connection));
        }
        void on_close(async_event_loop::ITcpConnection& connection) override {
            const auto peer = connections.session(connection);
            if (peer && connections.remove(connection)) {
                owner.store_.disconnect({static_cast<SourceId>(FirstConnectorSourceId + index), peer}, owner.loop_.clock().micros());
                owner.on_connector_raw_disconnected(index);
            }
        }
        void on_error(async_event_loop::ITcpConnection& connection, int) override {
            on_close(connection);
        }
    };

    struct ConnectorTcpClientHandler : async_event_loop::ITcpClientHandler {
        ConnectorTcpClientHandler(ConnectorRuntime& owner_ref, size_t connector_index) : owner(owner_ref), index(connector_index) {}
        ConnectorRuntime& owner;
        size_t index;

        void on_connect(async_event_loop::ITcpConnection& connection, const async_event_loop::TcpPeerInfo&) override {
            owner.on_connector_tcp_connected(index, connection);
        }
        void on_data(async_event_loop::ITcpConnection& connection) override {
            if (!owner.connector_allow_rx(index)) return;
            const ConnectorProtocol protocol = owner.connector_protocol(index);
            if (protocol == ConnectorProtocol::SeaTalk1 || protocol == ConnectorProtocol::Ubx || protocol == ConnectorProtocol::Gpsd ||
                protocol == ConnectorProtocol::Nmea2000) {
                owner.handle_connector_stream_bytes(index, connection);
                return;
            }
            char text[160];
            while (connection.read_line(text, sizeof(text))) owner.handle_connector_nmea_line(index, text);
        }
        void on_close(async_event_loop::ITcpConnection&) override {
            owner.on_connector_tcp_disconnected(index);
            owner.schedule_connector_reconnect(index);
        }
        void on_error(int) override {
            owner.on_connector_tcp_disconnected(index);
            owner.schedule_connector_reconnect(index);
        }
    };

    static constexpr uint32_t Nmea2000Bitrate = 250000;

    struct ConnectorRuntimeSlot {
        ConnectorRuntimeSlot(ConnectorRuntime& owner_ref, size_t connector_index)
            : owner(owner_ref),
              index(connector_index),
              tcp_server(owner_ref.loop_.scheduler()),
              tcp_client(owner_ref.loop_.scheduler()),
#if defined(ARDUINO)
              serial_stream(Serial),
#else
              serial_stream(),
#endif
              serial_reader(serial_stream, async_event_loop::LineProtocolOptions{}, [this](async_event_loop::LineView line) {
                  owner.handle_connector_serial_line(index, line);
              }),
              seatalk_input(owner_ref.store_),
              tcp_server_handler(owner_ref, connector_index),
              tcp_raw_server_handler(owner_ref, connector_index),
              tcp_client_handler(owner_ref, connector_index),
              tcp_line_handler(tcp_server_handler) {}

        ConnectorRuntime& owner;
        size_t index = 0;
        ConnectorConfig config;
        ConnectionFlags connection_flags{true, false};
        bool nmea0183_validate_checksum = false;
        bool started = false;
        uint32_t reconnect_delay_ms = 0;
        uint32_t reconnect_count = 0;
        async_event_loop::NativeTcpServer tcp_server;
        async_event_loop::NativeTcpClient tcp_client;
        async_event_loop::NativeSerialStream serial_stream;
        async_event_loop::LineProtocolReader<192> serial_reader;
        UdpListenerStream udp_listener;
        SeaTalkInput<Real> seatalk_input;
        std::unique_ptr<UbxInput<Real>> ubx_input;
#if !defined(ARDUINO)
        std::unique_ptr<GpsdInput<Real>> gpsd_input;
#endif
        std::unique_ptr<Nmea2000Input<Real>> nmea2000_input;
        std::unique_ptr<n2k::Receiver> nmea2000_receiver;
        std::unique_ptr<n2k::Node> nmea2000_node; // only if the connector may send
        uint32_t messages_at_open = 0;
        uint8_t seconds_open = 0;
#if defined(ASYNC_EVENT_LOOP_HAS_CAN)
        async_event_loop::NativeCanStream can_stream;
#endif
        ConnectorTcpServerHandler tcp_server_handler;
        ConnectorTcpRawServerHandler tcp_raw_server_handler;
        ConnectorTcpClientHandler tcp_client_handler;
        async_event_loop::TcpLineServerHandler<192, MaxConnectionsPerConnector> tcp_line_handler;
        async_event_loop::EventHandle serial_event{};
        async_event_loop::EventHandle udp_event{};
        async_event_loop::EventHandle reconnect_event{};
        async_event_loop::EventHandle watch_event{};
    };

    ConnectorRuntimeSlot& connector_slot(size_t index) { return *connector_slots_[index]; }
    const ConnectorRuntimeSlot& connector_slot(size_t index) const { return *connector_slots_[index]; }
    const ConnectionFlags& connector_connection_flags(size_t index) const { return connector_slot(index).connection_flags; }
    bool connector_allow_rx(size_t index) const { return connector_slot(index).connection_flags.allow_rx; }
    ConnectorProtocol connector_protocol(size_t index) const { return connector_slot(index).config.protocol.kind; }
    ship_data_model::SensorSource connector_sensor_source(size_t index) const { return sensor_source_for_connector(connector_slot(index).config); }


    bool start_nmea0183_connector(ConnectorRuntimeSlot& slot) {
        switch (slot.config.transport.kind) {
        case ConnectorTransport::TcpClient: return connect_tcp_client(slot);
        case ConnectorTransport::TcpServer: return listen_tcp(slot.tcp_server, slot.tcp_line_handler, slot.config.transport.tcp_server.host, slot.config.transport.tcp_server.port);
        case ConnectorTransport::Serial: return start_nmea0183_serial_connector(slot);
        case ConnectorTransport::Udp: return start_udp_listener(slot);
        default: return false;
        }
    }

    bool start_seatalk_connector(ConnectorRuntimeSlot& slot) {
        switch (slot.config.transport.kind) {
        case ConnectorTransport::TcpClient: return connect_tcp_client(slot);
        case ConnectorTransport::TcpServer: return listen_tcp(slot.tcp_server, slot.tcp_raw_server_handler, slot.config.transport.tcp_server.host, slot.config.transport.tcp_server.port);
        case ConnectorTransport::Serial: return start_raw_serial_connector(slot);
        case ConnectorTransport::Udp: return start_udp_listener(slot);
        default: return false;
        }
    }

    bool start_ubx_connector(ConnectorRuntimeSlot& slot) {
        switch (slot.config.transport.kind) {
        case ConnectorTransport::TcpClient: return connect_tcp_client(slot);
        case ConnectorTransport::TcpServer: return listen_tcp(slot.tcp_server, slot.tcp_raw_server_handler, slot.config.transport.tcp_server.host, slot.config.transport.tcp_server.port);
        case ConnectorTransport::Serial: return start_raw_serial_connector(slot);
        case ConnectorTransport::Udp: return start_udp_listener(slot);
        default: return false;
        }
    }
#if !defined(ARDUINO)
    bool start_gpsd_connector(ConnectorRuntimeSlot& slot) {
        return slot.config.transport.kind == ConnectorTransport::TcpClient && connect_tcp_client(slot);
    }
#endif

    static n2k::Format receiver_format(Nmea2000Format format) {
        switch (format) {
        case Nmea2000Format::Actisense: return n2k::Format::Actisense;
        case Nmea2000Format::YdRaw: return n2k::Format::YdRaw;
        case Nmea2000Format::N2kAscii: return n2k::Format::N2kAscii;
        default: return n2k::Format::Can;
        }
    }

    bool start_nmea2000_connector(ConnectorRuntimeSlot& slot) {
        switch (slot.config.transport.kind) {
        case ConnectorTransport::TcpClient: return connect_tcp_client(slot);
#if !defined(ARDUINO)
        case ConnectorTransport::Udp: return start_udp_listener(slot);
        case ConnectorTransport::Serial: {
            const size_t index = slot.index;
            slot.watch_event = loop_.on_repeat(1000, [this, index]() { watch_nmea2000_serial(index); });
            return slot.watch_event && open_nmea2000_device(slot);
        }
#endif
        case ConnectorTransport::Can: {
            const size_t index = slot.index;
            if (slot.nmea2000_node) {
                slot.watch_event = loop_.on_repeat(10, [this, index]() { poll_nmea2000_node(index); });
                if (!slot.watch_event) return false;
            }
            return open_nmea2000_device(slot);
        }
        default: return false;
        }
    }

    // A USB gateway or CAN adapter may be plugged in later, or again.
    static bool reopens_device(const ConnectorRuntimeSlot& slot) {
        return slot.config.protocol.kind == ConnectorProtocol::Nmea2000 &&
               (slot.config.transport.kind == ConnectorTransport::Serial || slot.config.transport.kind == ConnectorTransport::Can);
    }

    bool open_nmea2000_device(ConnectorRuntimeSlot& slot) {
        const size_t index = slot.index;
        bool opened = false;
        slot.nmea2000_receiver->reset();
#if !defined(ARDUINO)
        if (slot.config.transport.kind == ConnectorTransport::Serial) {
            opened = slot.serial_stream.open(slot.config.transport.serial.device, slot.config.transport.serial.baud);
            if (opened) {
                slot.serial_event = loop_.on_bytes_ready(slot.serial_stream, [this, index]() {
                    handle_connector_serial_bytes(index);
                    if (connector_slot(index).serial_stream.lost()) lose_nmea2000_device(index);
                });
                set_up_gateway(slot);
            }
        }
#endif
#if defined(ASYNC_EVENT_LOOP_HAS_CAN)
        if (slot.config.transport.kind == ConnectorTransport::Can) {
            const CanTransportConfig& can = slot.config.transport.can;
#if defined(ARDUINO)
            opened = slot.can_stream.open(can.rx_pin, can.tx_pin, Nmea2000Bitrate, slot.nmea2000_node != nullptr);
#else
            opened = slot.can_stream.open(can.interface_name);
#endif
            if (opened) slot.serial_event = loop_.on_bytes_ready(slot.can_stream, [this, index]() { handle_can_frames(index); });
            if (opened && slot.nmea2000_node) slot.nmea2000_node->restart();
        }
#endif
        if (!opened) return schedule_connector_reconnect(index);
        // A server that may send and only causes errors has to slow down; see
        // handle_nmea2000_message().
        if (!slot.nmea2000_node) slot.reconnect_delay_ms = slot.config.reconnect.initial_delay_ms;
        return static_cast<bool>(slot.serial_event);
    }

    std::unique_ptr<n2k::Node> make_nmea2000_node(ConnectorRuntimeSlot& slot) const {
        const Nmea2000ProtocolConfig& settings = slot.config.protocol.nmea2000;
        n2k::NodeConfig node;
        node.address = settings.address;
        node.unique_number = settings.unique_number;
        if (!node.unique_number) {
            uint32_t hash = 2166136261u; // FNV-1a
            for (const char* text : {config_.identity.self, config_.identity.server_name, slot.config.label})
                for (; text && *text; ++text) hash = (hash ^ static_cast<uint8_t>(*text)) * 16777619u;
            node.unique_number = (hash ^ hash >> 21) & n2k::MaxUniqueNumber;
        }
        node.model = config_.identity.server_name;
        node.version = config_.identity.server_version;
        return std::unique_ptr<n2k::Node>(new n2k::Node(node, [](void* context, const n2k::CanFrame& frame) {
#if defined(ASYNC_EVENT_LOOP_HAS_CAN)
            return static_cast<ConnectorRuntimeSlot*>(context)->can_stream.write_frame(frame.id, frame.size, frame.data);
#else
            (void)context;
            (void)frame;
            return false;
#endif
        }, &slot));
    }

    void poll_nmea2000_node(size_t index) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        if (!slot.serial_event) return;
#if defined(ARDUINO) && defined(ASYNC_EVENT_LOOP_HAS_CAN)
        if (slot.can_stream.bus_off()) return lose_nmea2000_device(index);
#endif
        slot.nmea2000_node->poll();
    }

    void lose_nmea2000_device(size_t index) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        loop_.remove(slot.serial_event);
        slot.serial_event = async_event_loop::EventHandle{};
#if !defined(ARDUINO)
        // An open file would give a replugged adapter another device name.
        slot.serial_stream.close();
#endif
#if defined(ASYNC_EVENT_LOOP_HAS_CAN)
        slot.can_stream.close();
#endif
        disconnect_nmea2000(slot);
        schedule_connector_reconnect(index);
    }

    void disconnect_nmea2000(ConnectorRuntimeSlot& slot) {
        slot.nmea2000_receiver->reset();
        slot.nmea2000_input->disconnect(static_cast<SourceId>(FirstConnectorSourceId + slot.index), loop_.clock().micros());
    }

#if !defined(ARDUINO)
    // Tells a USB gateway to pass everything on. This sends nothing to the bus.
    void set_up_gateway(ConnectorRuntimeSlot& slot) {
        slot.seconds_open = 0;
        slot.messages_at_open = slot.nmea2000_receiver->counters().messages;
        if (slot.nmea2000_receiver->format() == n2k::Format::Actisense)
            write_all(slot.serial_stream, n2k::ActisenseReceiveAll, sizeof(n2k::ActisenseReceiveAll));
        else if (slot.nmea2000_receiver->format() == n2k::Format::YdRaw)
            write_all(slot.serial_stream, n2k::YachtDevicesRawMode, sizeof(n2k::YachtDevicesRawMode));
    }

    void watch_nmea2000_serial(size_t index) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        if (!slot.serial_stream.valid()) return;
        if (slot.serial_stream.lost()) return lose_nmea2000_device(index);
        if (slot.nmea2000_receiver->counters().messages == slot.messages_at_open && ++slot.seconds_open >= 5) set_up_gateway(slot);
    }
#endif

    void handle_nmea2000_message(ConnectorRuntimeSlot& slot, const n2k::Message& message) {
        slot.reconnect_delay_ms = slot.config.reconnect.initial_delay_ms;
        // Publish each message: another device may report the same values next.
        if (slot.nmea2000_input->feed(message, static_cast<SourceId>(FirstConnectorSourceId + slot.index), loop_.clock().micros()))
            listener_.on_connector_model_changed();
    }

#if defined(ASYNC_EVENT_LOOP_HAS_CAN)
    void handle_can_frames(size_t index) {
        using Result = async_event_loop::NativeCanStream::Result;
        ConnectorRuntimeSlot& slot = connector_slot(index);
#if defined(ARDUINO)
        slot.nmea2000_receiver->count_errors(slot.can_stream.take_dropped());
#endif
        n2k::CanFrame frame;
        // Other connectors get their turn after a while on a busy bus.
        for (int i = 0; i < 256; ++i) {
            switch (slot.can_stream.read_frame(frame.id, frame.size, frame.data)) {
            case Result::Frame:
                if (slot.nmea2000_node) slot.nmea2000_node->receive(frame);
                slot.nmea2000_receiver->frame(frame, [&](const n2k::Message& message) { handle_nmea2000_message(slot, message); });
                break;
            case Result::None: return;
            case Result::Down: return disconnect_nmea2000(slot);
            case Result::Lost: return lose_nmea2000_device(index);
            }
        }
    }
#endif

    bool connect_tcp_client(ConnectorRuntimeSlot& slot) {
        async_event_loop::TcpConnectOptions options;
        options.host = slot.config.transport.tcp_client.host;
        options.port = slot.config.transport.tcp_client.port;
        const bool accepted = slot.tcp_client.connect(options, slot.tcp_client_handler);
        if (accepted) return true;
        return schedule_connector_reconnect(slot.index);
    }

    void reset_connector_binary_stream(size_t index) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        if (slot.ubx_input) slot.ubx_input->reset_stream();
#if !defined(ARDUINO)
        if (slot.gpsd_input) slot.gpsd_input->on_disconnected(loop_.clock().micros());
#endif
        if (slot.nmea2000_receiver) slot.nmea2000_receiver->reset();
        slot.seatalk_input.reset_stream();
    }

    void on_connector_tcp_connected(size_t index, async_event_loop::ITcpConnection& connection) {
        if (store_.navigation()) store_.navigation()->connection(static_cast<SourceId>(FirstConnectorSourceId + index),
                                                               LinkState::Connected, loop_.clock().micros());
        ConnectorRuntimeSlot& slot = connector_slot(index);
        slot.reconnect_delay_ms = slot.config.reconnect.initial_delay_ms;
        reset_connector_binary_stream(index);
#if !defined(ARDUINO)
        if (slot.gpsd_input) {
            slot.gpsd_input->on_connected();
            char watch[384];
            const bool encoded = gpsd::make_watch_command(watch, sizeof(watch), slot.config.protocol.gpsd.device);
            const size_t length = encoded ? strlen(watch) : 0;
            if (!encoded || connection.write(reinterpret_cast<const uint8_t*>(watch), length) != static_cast<int>(length)) {
                connection.close();
                on_connector_tcp_disconnected(index);
                schedule_connector_reconnect(index);
            }
        }
#endif
    }

    void on_connector_tcp_disconnected(size_t index) {
        nmea_.disconnect(static_cast<SourceId>(FirstConnectorSourceId + index), 0, loop_.clock().micros());
        ConnectorRuntimeSlot& slot = connector_slot(index);
#if !defined(ARDUINO)
        if (slot.gpsd_input) slot.gpsd_input->on_disconnected(loop_.clock().micros());
#endif
        if (slot.nmea2000_input) disconnect_nmea2000(slot);
    }

    void on_connector_raw_connected(size_t index) { reset_connector_binary_stream(index); }
    void on_connector_raw_disconnected(size_t index) { reset_connector_binary_stream(index); }

    bool schedule_connector_reconnect(size_t index) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        const bool reconnects = slot.config.transport.kind == ConnectorTransport::TcpClient || reopens_device(slot);
        if (!reconnects || !slot.config.reconnect.enabled) return false;
        if (loop_.valid(slot.reconnect_event)) return true;
        const uint32_t delay_ms = slot.reconnect_delay_ms == 0 ? slot.config.reconnect.initial_delay_ms : slot.reconnect_delay_ms;
        slot.reconnect_event = loop_.on_delay(delay_ms, [this, index]() {
            ConnectorRuntimeSlot& reconnecting = connector_slot(index);
            reconnecting.reconnect_event = async_event_loop::EventHandle{};
            if (reconnecting.reconnect_count < UINT32_MAX) ++reconnecting.reconnect_count;
            if (reopens_device(reconnecting)) {
                open_nmea2000_device(reconnecting);
                return;
            }
            connect_tcp_client(reconnecting);
        });
        if (!slot.reconnect_event) return false;
        const uint64_t doubled = static_cast<uint64_t>(delay_ms) * 2ULL;
        slot.reconnect_delay_ms = static_cast<uint32_t>(doubled > slot.config.reconnect.maximum_delay_ms ? slot.config.reconnect.maximum_delay_ms : doubled);
        return true;
    }

    bool start_nmea0183_serial_connector(ConnectorRuntimeSlot& slot) {
#if defined(ARDUINO)
        Serial.begin(slot.config.transport.serial.baud);
#else
        if (!slot.serial_stream.open(slot.config.transport.serial.device, slot.config.transport.serial.baud)) return false;
#endif
        if (!slot.connection_flags.allow_rx) return true;
        const size_t connector_index = slot.index;
        slot.serial_event = loop_.on_bytes_ready(slot.serial_stream, [this, connector_index]() {
            connector_slot(connector_index).serial_reader.poll(loop_.clock().micros());
        });
        return static_cast<bool>(slot.serial_event);
    }

    bool start_raw_serial_connector(ConnectorRuntimeSlot& slot) {
#if defined(ARDUINO)
        Serial.begin(slot.config.transport.serial.baud);
#else
        if (!slot.serial_stream.open(slot.config.transport.serial.device, slot.config.transport.serial.baud)) return false;
#endif
        if (!slot.connection_flags.allow_rx) return true;
        const size_t connector_index = slot.index;
        slot.serial_event = loop_.on_bytes_ready(slot.serial_stream, [this, connector_index]() {
            handle_connector_serial_bytes(connector_index);
        });
        return static_cast<bool>(slot.serial_event);
    }

    bool start_udp_listener(ConnectorRuntimeSlot& slot) {
        if (!slot.udp_listener.open(slot.config.transport.udp)) return false;
        if (!slot.connection_flags.allow_rx) return true;
        udp_senders_.reserve();
        const size_t connector_index = slot.index;
        slot.udp_event = loop_.on_bytes_ready(slot.udp_listener, [this, connector_index]() {
            handle_connector_udp_datagrams(connector_index);
        });
        return static_cast<bool>(slot.udp_event);
    }

    void handle_connector_serial_line(size_t index, async_event_loop::LineView line) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        if (!slot.connection_flags.allow_rx) return;
        char text[160];
        async_event_loop::line_to_cstr(line, text);
        handle_connector_nmea_line(index, text);
    }

    void handle_connector_serial_bytes(size_t index) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        if (!slot.connection_flags.allow_rx) return;
        handle_connector_stream_bytes(index, slot.serial_stream);
    }

    void handle_connector_stream_bytes(size_t index, async_event_loop::IByteStream& stream, uint64_t peer = 0) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        const ReceiverId source_id{static_cast<SourceId>(FirstConnectorSourceId + index), peer};
        const ship_data_model::SensorSource source = connector_sensor_source(index);
        uint8_t buf[128];
        bool changed = false;
        while (stream.readable()) {
            const int n = stream.read(buf, sizeof(buf));
            if (n <= 0) break;
            if (slot.config.protocol.kind == ConnectorProtocol::SeaTalk1) {
                if (slot.seatalk_input.feed_octets(buf, static_cast<size_t>(n), source_id, loop_.clock().micros(), source)) changed = true;
            } else if (slot.config.protocol.kind == ConnectorProtocol::Ubx) {
                if (slot.ubx_input && slot.ubx_input->feed_octets(buf, static_cast<size_t>(n), source_id, loop_.clock().micros(), source)) changed = true;
#if !defined(ARDUINO)
            } else if (slot.config.protocol.kind == ConnectorProtocol::Gpsd) {
                if (slot.gpsd_input && slot.gpsd_input->feed_octets(buf, static_cast<size_t>(n), source_id.source, loop_.clock().micros(), source)) changed = true;
#endif
            } else if (slot.nmea2000_receiver) {
                slot.nmea2000_receiver->bytes(buf, static_cast<size_t>(n), [&](const n2k::Message& message) { handle_nmea2000_message(slot, message); });
            }
        }
        if (changed) listener_.on_connector_model_changed();
    }

    void handle_connector_udp_datagrams(size_t index) {
        ConnectorRuntimeSlot& slot = connector_slot(index);
        if (!slot.connection_flags.allow_rx) return;
        const ship_data_model::SensorSource source = connector_sensor_source(index);
#if defined(ARDUINO)
        uint8_t buf[ubx::DefaultMaxPayload + 9]; // on a small stack
#else
        uint8_t buf[2048]; // a whole Ethernet packet of NMEA 2000 lines
#endif
        while (slot.udp_listener.readable()) {
            const int n = slot.udp_listener.read(buf, sizeof(buf) - 1);
            if (n <= 0) break;
#if !defined(ARDUINO)
            if (slot.nmea2000_receiver) {
                slot.nmea2000_receiver->datagram(buf, static_cast<size_t>(n), [&](const n2k::Message& message) { handle_nmea2000_message(slot, message); });
                continue;
            }
#endif
            const ReceiverId receiver{static_cast<SourceId>(FirstConnectorSourceId + index), slot.udp_listener.sender()};
            const auto now = loop_.clock().micros();
            const uint64_t publishing = uint64_t(config_.publisher.current_value_timeout_ms) * 1000;
            const uint64_t selection = store_.navigation() ? store_.navigation()->longest_freshness() : 5000000;
            if (!udp_senders_.touch(receiver, now, publishing > selection ? publishing : selection, [&](ReceiverId old) {
                    auto& retired = connector_slot(old.source - FirstConnectorSourceId);
                    if (retired.ubx_input) retired.ubx_input->disconnect(old);
                    nmea_.disconnect(old.source, old.peer, now);
                })) {
                store_.source_overflow();
                continue;
            }
            if (slot.config.protocol.kind == ConnectorProtocol::SeaTalk1) {
                if (slot.seatalk_input.feed_datagram(buf, static_cast<size_t>(n), receiver, loop_.clock().micros(), source)) listener_.on_connector_model_changed();
                continue;
            }
            if (slot.config.protocol.kind == ConnectorProtocol::Ubx) {
                if (slot.ubx_input && slot.ubx_input->feed_datagram(buf, static_cast<size_t>(n), receiver, loop_.clock().micros(), source)) listener_.on_connector_model_changed();
                continue;
            }
            buf[n] = 0;
            char* begin = reinterpret_cast<char*>(buf);
            char* line = begin;
            for (int i = 0; i <= n; ++i) {
                if (begin[i] == '\r' || begin[i] == '\n' || begin[i] == '\0') {
                    begin[i] = '\0';
                    if (*line) handle_connector_nmea_line(index, line, slot.udp_listener.sender());
                    line = begin + i + 1;
                }
            }
        }
    }

    void handle_connector_nmea_line(size_t index, const char* text, uint64_t peer = 0) {
        const ConnectorRuntimeSlot& slot = connector_slot(index);
        const SourceId source_id = static_cast<SourceId>(FirstConnectorSourceId + index);
        if (nmea_.feed_line(text, source_id, loop_.clock().micros(), slot.nmea0183_validate_checksum, connector_sensor_source(index), peer)) listener_.on_connector_model_changed();
    }

    bool transmit_to_tcp_server_connections(ConnectionRegistry<MaxConnectionsPerConnector>& connections, const uint8_t* data, size_t length) {
        bool any = false;
        connections.for_each_tx([&](async_event_loop::ITcpConnection& connection) {
            if (write_all(connection, data, length)) any = true;
        });
        return any;
    }

    bool transmit_bytes_to_slot(ConnectorRuntimeSlot& slot, const uint8_t* data, size_t length) {
        switch (slot.config.transport.kind) {
        case ConnectorTransport::Serial: return write_all(slot.serial_stream, data, length);
        case ConnectorTransport::TcpClient: return slot.tcp_client.connected() && write_all(slot.tcp_client.connection(), data, length);
        case ConnectorTransport::TcpServer:
            if (slot.config.protocol.kind == ConnectorProtocol::SeaTalk1) return transmit_to_tcp_server_connections(slot.tcp_raw_server_handler.connections, data, length);
            return transmit_to_tcp_server_connections(slot.tcp_server_handler.connections, data, length);
        case ConnectorTransport::Udp: return write_all(slot.udp_listener, data, length);
        default: return false;
        }
    }

    bool transmit_seatalk_binary(ConnectorRuntimeSlot& slot, const seatalk::SeaTalkFrame& frame) { return transmit_bytes_to_slot(slot, frame.bytes, frame.length); }

    bool transmit_seatalk_over_nmea(ConnectorRuntimeSlot& slot, const seatalk::SeaTalkFrame& frame) {
        char sentence[96];
        const size_t n = nmea0183_connector::make_seatalk_frame(sentence, sizeof(sentence), frame);
        if (n == 0) return false;
        return transmit_bytes_to_slot(slot, reinterpret_cast<const uint8_t*>(sentence), n);
    }

    const SignalKMiniConfig& config_;
    async_event_loop::EventLoop<>& loop_;
    ModelStore<Real>& store_;
    Nmea0183Input<Real>& nmea_;
    IConnectorModelListener& listener_;
    UdpSenders udp_senders_;
    std::vector<std::unique_ptr<ConnectorRuntimeSlot>> connector_slots_;
};

} // namespace signalk_mini
