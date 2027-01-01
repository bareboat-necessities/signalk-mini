// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include "server.hpp"

namespace signalk_mini {

template<typename Real = float>
class SignalKMiniApp {
public:
    explicit SignalKMiniApp(const SignalKMiniConfig& config = SignalKMiniConfig{})
        : config_(config), server_(config_) {}

    bool begin() {
        app_startup_error_ = MiniSignalKServer<Real>::StartupError::None;
        app_failed_connector_index_ = config_.connector_count;
        if (config_.connectors) {
            for (size_t i = 0; i < config_.connector_count; ++i) {
                const ConnectorConfig& connector = config_.connectors[i];
                if (!connector.enabled) continue;
                if (connector.protocol.kind == ConnectorProtocol::Ubx &&
                    (connector.protocol.ubx.configure_receiver || connector.access.allow_tx || !connector.access.allow_rx)) {
                    app_startup_error_ = MiniSignalKServer<Real>::StartupError::InvalidConnectorProtocolConfig;
                    app_failed_connector_index_ = i;
                    return false;
                }
#if !defined(ARDUINO)
                if (connector.protocol.kind == ConnectorProtocol::Gpsd) {
                    char watch_command[384];
                    if (connector.transport.kind != ConnectorTransport::TcpClient || connector.access.allow_tx ||
                        !connector.access.allow_rx ||
                        !gpsd::make_watch_command(watch_command, sizeof(watch_command), connector.protocol.gpsd.device)) {
                        app_startup_error_ = MiniSignalKServer<Real>::StartupError::InvalidConnectorProtocolConfig;
                        app_failed_connector_index_ = i;
                        return false;
                    }
                }
#endif
            }
        }
        return server_.begin();
    }
    void tick() { server_.tick(); }
#if !defined(ARDUINO)
    bool run_until(bool (*stop)()) { return server_.run_until(stop); }
#endif
    void run_forever() { server_.run_forever(); }
    ModelStore<Real>& store() { return server_.store(); }
    const ModelStore<Real>& store() const { return server_.store(); }
    Nmea0183Input<Real>& nmea0183() { return server_.nmea0183(); }
    SeaTalkInput<Real>& seatalk() { return server_.seatalk(); }
    UbxInput<Real>& ubx() { return server_.ubx(); }

    uint64_t dropped_change_count() const { return server_.dropped_change_count(); }
    uint64_t dropped_publish_count() const { return server_.dropped_publish_count(); }
    uint64_t published_delta_count() const { return server_.published_delta_count(); }
    uint64_t published_snapshot_count() const { return server_.published_snapshot_count(); }
    uint64_t truncated_value_count() const { return server_.truncated_value_count(); }
    uint32_t stream_catch_up_count() const { return server_.stream_catch_up_count(); }
    uint32_t stalled_client_close_count() const { return server_.stalled_client_close_count(); }
    size_t catching_up_client_count() { return server_.catching_up_client_count(); }
    size_t resumable_rest_response_count() const { return server_.resumable_rest_response_count(); }
    int write_full_model(char* dst, size_t dst_size) const { return server_.write_full_model(dst, dst_size); }
    typename MiniSignalKServer<Real>::StartupError last_startup_error() const {
        return app_startup_error_ != MiniSignalKServer<Real>::StartupError::None ? app_startup_error_ : server_.last_startup_error();
    }
    size_t last_failed_connector_index() const {
        return app_startup_error_ != MiniSignalKServer<Real>::StartupError::None ? app_failed_connector_index_ : server_.last_failed_connector_index();
    }
    uint32_t connector_start_failure_count() const { return server_.connector_start_failure_count(); }
    uint32_t connector_reconnect_count() const { return server_.connector_reconnect_count(); }
    uint32_t ubx_frame_count() const { return server_.ubx_frame_count(); }
    uint32_t ubx_checksum_error_count() const { return server_.ubx_checksum_error_count(); }
    uint32_t ubx_oversized_frame_count() const { return server_.ubx_oversized_frame_count(); }
    uint32_t ubx_unsupported_frame_count() const { return server_.ubx_unsupported_frame_count(); }
    uint32_t nmea2000_message_count() const { return server_.nmea2000_message_count(); }
    uint32_t nmea2000_error_count() const { return server_.nmea2000_error_count(); }
    bool connector_waiting_for_device(size_t index) const { return server_.connector_waiting_for_device(index); }
#if !defined(ARDUINO)
    uint32_t gpsd_record_count() const { return server_.gpsd_record_count(); }
    uint32_t gpsd_malformed_record_count() const { return server_.gpsd_malformed_record_count(); }
    uint32_t gpsd_oversized_record_count() const { return server_.gpsd_oversized_record_count(); }
    uint32_t gpsd_device_mismatch_count() const { return server_.gpsd_device_mismatch_count(); }
#endif

    bool transmit_nmea2000(const tN2kMsg& message) { return server_.transmit_nmea2000(message); }
    uint8_t nmea2000_address(size_t connector) { return server_.nmea2000_address(connector); }

    bool transmit_seatalk_frame(const seatalk::SeaTalkFrame& frame) {
        return server_.transmit_seatalk_frame(frame);
    }

    bool transmit_seatalk_pilot_key(seatalk::SeaTalkPilotKey key, bool long_press = false) {
        return server_.transmit_seatalk_pilot_key(key, long_press);
    }

    bool transmit_seatalk_depth_m(Real depth_m, bool alarm = false) {
        return server_.transmit_seatalk_depth_m(depth_m, alarm);
    }

    bool transmit_seatalk_apparent_wind_angle_deg(Real angle_deg) {
        return server_.transmit_seatalk_apparent_wind_angle_deg(angle_deg);
    }

    bool transmit_seatalk_apparent_wind_speed_kn(Real speed_kn) {
        return server_.transmit_seatalk_apparent_wind_speed_kn(speed_kn);
    }

    bool transmit_seatalk_speed_through_water_kn(Real speed_kn) {
        return server_.transmit_seatalk_speed_through_water_kn(speed_kn);
    }

private:
    SignalKMiniConfig config_;
    MiniSignalKServer<Real> server_;
    typename MiniSignalKServer<Real>::StartupError app_startup_error_ = MiniSignalKServer<Real>::StartupError::None;
    size_t app_failed_connector_index_ = 0;
};

} // namespace signalk_mini
