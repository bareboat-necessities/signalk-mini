// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <ArduinoJson.h>
#include <ship_data_model.hpp>
#include "signalk_ais_delta_writer.hpp"
#include "signalk_json_stream_writer.hpp"
#include "signalk_mapper.hpp"
#include "units.hpp"

namespace signalk_mini {

template<typename Real>
class SignalKDeltaWriter {
public:
    int write_number(char* dst, size_t dst_size, const char* source_label, const char* path, Real value) const {
        return signalk_write_scalar_delta(dst,
                                          dst_size,
                                          source_label,
                                          path,
                                          SignalKMappedValueKind::Number,
                                          value,
                                          false,
                                          nullptr);
    }

    int write_mapped(char* dst, size_t dst_size, const char* source_label, const SignalKMappedValue<Real>& value) const {
        if (value.kind == SignalKMappedValueKind::Object) return 0;
        return write_scalar(dst, dst_size, source_label, value);
    }

    int write_mapped(char* dst, size_t dst_size, const char* source_label, const ship_data_model::DataModel<Real>& model, const SignalKMappedValue<Real>& value) const {
        if (value.kind != SignalKMappedValueKind::Object) return write_scalar(dst, dst_size, source_label, value);
        if (!dst || dst_size == 0 || !value.path) return 0;
        JsonDocument doc;
        JsonObject item = start_item(doc, source_label, value.path);
        JsonVariant target = item["value"].to<JsonVariant>();
        if (!write_complex_value(model, value, target)) return 0;
        return serialize_delta(dst, dst_size, doc);
    }

    bool write_value(SignalKJsonStreamWriter& out,
                     const ship_data_model::DataModel<Real>& model,
                     const SignalKMappedValue<Real>& value) const {
        if (value.kind != SignalKMappedValueKind::Object) return signalk_json_write_mapped_scalar(out, value);
        JsonDocument doc;
        JsonVariant target = doc.to<JsonVariant>();
        if (!write_complex_value(model, value, target)) return false;
        return out.append_json(target);
    }

    // Builds an Object-kind mapped value into `target` (for callers that need
    // to inspect or split it before serializing).
    bool build_object_value(const ship_data_model::DataModel<Real>& model,
                            const SignalKMappedValue<Real>& value,
                            JsonVariant target) const {
        return value.kind == SignalKMappedValueKind::Object && write_complex_value(model, value, target);
    }

private:
    JsonObject start_item(JsonDocument& doc, const char* source_label, const char* path) const {
        JsonArray updates = doc["updates"].to<JsonArray>();
        JsonObject update = updates.add<JsonObject>();
        JsonObject source = update["source"].to<JsonObject>();
        source["label"] = source_label ? source_label : "signalk-mini";
        JsonArray values = update["values"].to<JsonArray>();
        JsonObject item = values.add<JsonObject>();
        item["path"] = path;
        return item;
    }

    int write_scalar(char* dst, size_t dst_size, const char* source_label, const SignalKMappedValue<Real>& value) const {
        if (!dst || dst_size == 0 || !value.path) return 0;
        if (value.kind == SignalKMappedValueKind::Number && value.has_coordinate) {
            return signalk_write_scalar_delta(dst, dst_size, source_label, value.path, value.kind, value.coordinate, false, nullptr);
        }
        return signalk_write_scalar_delta(dst,
                                          dst_size,
                                          source_label,
                                          value.path,
                                          value.kind,
                                          value.number,
                                          value.boolean,
                                          value.text);
    }

    int serialize_delta(char* dst, size_t dst_size, JsonDocument& doc) const {
        const size_t len = serializeJson(doc, dst, dst_size);
        if (len + 2 >= dst_size) return 0;
        dst[len] = '\r';
        dst[len + 1] = '\n';
        dst[len + 2] = '\0';
        return static_cast<int>(len + 2);
    }

    template<typename StampedValue>
    void set(JsonObject object, const char* key, const StampedValue& stamped) const { if (stamped.valid) object[key] = stamped.value; }
    void set(JsonObject object, const char* key, char value) const { if (value) object[key] = static_cast<int>(value); }
    template<typename StampedValue>
    void set_rad(JsonObject object, const char* key, const StampedValue& stamped) const { if (stamped.valid) object[key] = deg_to_rad<Real>(static_cast<Real>(stamped.value)); }
    void set_text(JsonObject object, const char* key, const char* text) const { if (text && text[0]) object[key] = text; }

    template<typename LatStamped, typename LonStamped>
    void set_position(JsonObject object, const LatStamped& lat, const LonStamped& lon) const {
        if (!lat.valid && !lon.valid) return;
        JsonObject pos = object["position"].to<JsonObject>();
        set(pos, "latitude", lat);
        set(pos, "longitude", lon);
    }

    template<typename Alert>
    void set_dsc_alert(JsonObject object, const char* key, const Alert& a) const {
        if (!a.last_update_us) return;
        JsonObject o = object[key].to<JsonObject>();
        set_text(o, "senderMmsi", a.sender_mmsi);
        set_text(o, "addressOrDistressMmsi", a.address_or_distress_mmsi);
        set(o, "category", a.category);
        set(o, "natureOrTelecommand", a.nature_or_first_telecommand);
        set_position(o, a.latitude_deg, a.longitude_deg);
        set(o, "timeOfDay", a.utc_time_s);
        set_text(o, "text", a.alert_text);
        o["active"] = a.active;
        o["acknowledged"] = a.acknowledged;
        o["resolved"] = a.resolved;
        o["duplicate"] = a.duplicate;
    }

    bool write_dsc(const ship_data_model::DataModel<Real>& model, JsonObject object) const {
        const auto& c = model.comm.dsc.latest_call;
        if (c.last_update_us) {
            JsonObject o = object["latestCall"].to<JsonObject>();
            set(o, "formatSpecifier", c.format_specifier);
            set_text(o, "senderMmsi", c.sender_mmsi);
            set(o, "category", c.category);
            set(o, "natureOrTelecommand", c.nature_or_first_telecommand);
            set_text(o, "addressOrDistressMmsi", c.address_or_distress_mmsi);
            set_position(o, c.latitude_deg, c.longitude_deg);
            set(o, "timeOfDay", c.utc_time_s);
            set_text(o, "dseText", c.dse_decoded_text);
        }
        set_dsc_alert(object, "distress", model.notifications.dsc.distress);
        set_dsc_alert(object, "urgency", model.notifications.dsc.urgency);
        set_dsc_alert(object, "safety", model.notifications.dsc.safety);
        set(object, "callCount", model.comm.dsc.call_count);
        return c.last_update_us || model.notifications.dsc.distress.last_update_us || model.notifications.dsc.urgency.last_update_us || model.notifications.dsc.safety.last_update_us;
    }

    bool write_inmarsat(const ship_data_model::DataModel<Real>& model, JsonObject object) const {
        const auto& d = model.notifications.inmarsat.safetynet;
        const auto& m = d.latest_message;
        if (!m.last_update_us && !d.message_count.valid) return false;
        set(object, "messageCount", d.message_count);
        set(object, "duplicateCount", d.duplicate_count);
        JsonObject o = object["latest"].to<JsonObject>();
        set_text(o, "messageId", m.message_id);
        set_text(o, "terminalId", m.terminal_id);
        set(o, "priority", m.priority_code);
        set_text(o, "priorityLabel", m.priority_label);
        set_text(o, "serviceCode", m.service_code);
        set_text(o, "service", m.service_label);
        set_text(o, "addressKind", m.address_kind);
        set_text(o, "text", m.message_text);
        o["complete"] = m.complete;
        o["duplicate"] = m.duplicate;
        o["acknowledged"] = m.acknowledged;
        o["requiresAlarm"] = m.requires_alarm;
        o["mandatoryReception"] = m.mandatory_reception;
        return true;
    }

    bool write_navtex(const ship_data_model::DataModel<Real>& model, JsonObject object) const {
        const auto& n = model.notifications.navtex;
        bool any = false;
        if (n.received.first_seen_us) {
            JsonObject o = object["latest"].to<JsonObject>();
            set_text(o, "messageId", n.received.navtex_message_id);
            set(o, "transmitter", n.received.transmitter_id);
            set(o, "subject", n.received.subject_indicator);
            set_text(o, "subjectLabel", n.received.subject_label);
            set(o, "serialNumber", n.received.serial_number);
            set_text(o, "text", n.received.body_text[0] ? n.received.body_text : n.received.message_text);
            o["complete"] = n.received.complete;
            o["overflow"] = n.received.overflow;
            o["duplicate"] = n.received.duplicate;
            any = true;
        }
        if (n.receiver_mask.last_update_us) {
            JsonObject o = object["receiverMask"].to<JsonObject>();
            set_text(o, "receiverId", n.receiver_mask.receiver_id);
            set_text(o, "stationMask", n.receiver_mask.station_mask);
            set_text(o, "subjectMask", n.receiver_mask.subject_mask);
            any = true;
        }
        set(object, "historyCount", n.history.count);
        return any || n.history.count.valid;
    }

    bool write_alerts(const ship_data_model::DataModel<Real>& model, JsonObject object) const {
        const auto& a = model.notifications.alerts;
        bool any = false;
        if (a.acknowledgement.last_update_us) {
            JsonObject o = object["acknowledgement"].to<JsonObject>();
            set_text(o, "id", a.acknowledgement.alarm_identifier);
            set(o, "localAlarmNumber", a.acknowledgement.local_alarm_number);
            set(o, "fieldCount", a.acknowledgement.field_count);
            any = true;
        }
        if (a.acknowledgement_detail.last_update_us) {
            JsonObject o = object["acknowledgementDetail"].to<JsonObject>();
            set_text(o, "id", a.acknowledgement_detail.alarm_identifier);
            set(o, "localAlarmNumber", a.acknowledgement_detail.local_alarm_number);
            set(o, "instance", a.acknowledgement_detail.alert_instance);
            set(o, "state", a.acknowledgement_detail.acknowledgement_state);
            set_text(o, "operator", a.acknowledgement_detail.operator_id);
            set_text(o, "detail", a.acknowledgement_detail.detail);
            any = true;
        }
        if (a.condition.last_update_us) {
            JsonObject o = object["condition"].to<JsonObject>();
            set_text(o, "id", a.condition.alarm_identifier);
            set(o, "localAlarmNumber", a.condition.local_alarm_number);
            set(o, "instance", a.condition.alert_instance);
            set(o, "conditionState", a.condition.condition_state);
            set(o, "priority", a.condition.priority);
            set_text(o, "description", a.condition.description);
            any = true;
        }
        if (a.cyclic_list.last_update_us) {
            JsonObject o = object["cyclicList"].to<JsonObject>();
            set(o, "totalMessages", a.cyclic_list.total_messages);
            set(o, "messageNumber", a.cyclic_list.message_number);
            set_text(o, "messageId", a.cyclic_list.sequential_message_id);
            set(o, "alertCount", a.cyclic_list.alert_count);
            JsonArray ids = o["alertIdentifiers"].to<JsonArray>();
            for (uint8_t i = 0; i < ship_data_model::ALERT_LIST_ENTRY_CAPACITY; ++i) {
                if (a.cyclic_list.alert_identifier[i][0]) ids.add(a.cyclic_list.alert_identifier[i]);
            }
            any = true;
        }
        if (a.alert_report.last_update_us) {
            JsonObject o = object["report"].to<JsonObject>();
            set_text(o, "id", a.alert_report.alert_identifier);
            set(o, "instance", a.alert_report.alert_instance);
            set(o, "category", a.alert_report.category);
            set(o, "priority", a.alert_report.priority);
            set(o, "state", a.alert_report.alert_state);
            set_text(o, "text", a.alert_report.alert_text);
            any = true;
        }
        if (a.alarm_state.last_update_us) {
            JsonObject o = object["alarmState"].to<JsonObject>();
            set_text(o, "id", a.alarm_state.alarm_identifier);
            set(o, "conditionState", a.alarm_state.condition_state);
            set(o, "acknowledgementState", a.alarm_state.acknowledgement_state);
            set_text(o, "description", a.alarm_state.description);
            any = true;
        }
        if (a.command_refused.last_update_us) {
            JsonObject o = object["commandRefused"].to<JsonObject>();
            set_text(o, "id", a.command_refused.alert_identifier);
            set(o, "instance", a.command_refused.alert_instance);
            set_text(o, "command", a.command_refused.refused_command);
            set_text(o, "reasonCode", a.command_refused.reason_code);
            set_text(o, "reason", a.command_refused.reason_text);
            any = true;
        }
        if (a.heartbeat.last_update_us) {
            JsonObject o = object["heartbeat"].to<JsonObject>();
            set(o, "status", a.heartbeat.status);
            set(o, "interval", a.heartbeat.interval_s);
            set_text(o, "messageId", a.heartbeat.sequential_message_id);
            any = true;
        }
        if (a.fire.last_update_us) {
            JsonObject o = object["fire"].to<JsonObject>();
            set_text(o, "id", a.fire.id);
            set_text(o, "code", a.fire.code);
            set_text(o, "value", a.fire.value);
            set_text(o, "text", a.fire.text[0] ? a.fire.text : a.fire.value);
            any = true;
        }
        return any;
    }

    bool write_mob(const ship_data_model::DataModel<Real>& model, JsonObject object) const {
        const auto& m = model.notifications.special.smv;
        if (!m.last_update_us) return false;
        set_text(object, "id", m.message_id);
        set(object, "mmsi", m.mmsi);
        set(object, "timeOfDay", m.utc_time_s);
        set_position(object, m.latitude_deg, m.longitude_deg);
        set_text(object, "eventType", m.event_type);
        set_text(object, "description", m.description);
        set(object, "status", m.status);
        return true;
    }

    bool write_legacy_comm(const ship_data_model::DataModel<Real>& model, JsonObject object) const {
        bool any = false;
        const auto& rf = model.comm.radio_frequency_set;
        if (rf.last_update_us) {
            JsonObject o = object["radioFrequencySet"].to<JsonObject>();
            set(o, "transmittingFrequencyHz", rf.transmitting_frequency_hz);
            set(o, "receivingFrequencyHz", rf.receiving_frequency_hz);
            set(o, "communicationMode", rf.communication_mode);
            set(o, "powerLevel", rf.power_level);
            any = true;
        }
        const auto& bc = model.comm.beacon_control;
        if (bc.last_update_us) {
            JsonObject o = object["beaconControl"].to<JsonObject>();
            set(o, "frequencyKHz", bc.frequency_khz);
            set(o, "frequencyMode", bc.frequency_mode);
            set(o, "bitRateBps", bc.bit_rate_bps);
            set(o, "bitRateMode", bc.bit_rate_mode);
            set(o, "statusFrequencyKHz", bc.status_frequency_khz);
            any = true;
        }
        const auto& bs = model.comm.beacon_status;
        if (bs.last_update_us) {
            JsonObject o = object["beaconStatus"].to<JsonObject>();
            set(o, "signalStrengthDbUv", bs.signal_strength_db_uv);
            set(o, "signalToNoiseRatioDb", bs.signal_to_noise_ratio_db);
            set(o, "beaconFrequencyKHz", bs.beacon_frequency_khz);
            set(o, "beaconBitRateBps", bs.beacon_bit_rate_bps);
            set(o, "status", bs.status);
            any = true;
        }
        const auto& rlm = model.comm.return_link_message;
        if (rlm.last_update_us) {
            JsonObject o = object["returnLinkMessage"].to<JsonObject>();
            set_text(o, "beaconId", rlm.beacon_id);
            set(o, "receptionTime", rlm.reception_time_s);
            set(o, "messageCode", rlm.message_code);
            set_text(o, "messageBody", rlm.message_body);
            any = true;
        }
        const auto& eq = model.comm.equipment;
        if (eq.control_command.last_update_us) {
            JsonObject o = object["equipment"]["controlCommand"].to<JsonObject>();
            set_text(o, "equipmentId", eq.control_command.equipment_id);
            set_text(o, "commandId", eq.control_command.command_id);
            set(o, "state", eq.control_command.command_state);
            set_text(o, "parameter", eq.control_command.parameter);
            set(o, "fieldCount", eq.control_command.field_count);
            any = true;
        }
        if (eq.control_operation.last_update_us) {
            JsonObject o = object["equipment"]["controlOperation"].to<JsonObject>();
            set_text(o, "equipmentId", eq.control_operation.equipment_id);
            set_text(o, "operationId", eq.control_operation.operation_id);
            set(o, "state", eq.control_operation.operation_state);
            set_text(o, "value", eq.control_operation.value);
            set(o, "fieldCount", eq.control_operation.field_count);
            any = true;
        }
        if (eq.control_response.last_update_us) {
            JsonObject o = object["equipment"]["controlResponse"].to<JsonObject>();
            set_text(o, "equipmentId", eq.control_response.equipment_id);
            set_text(o, "commandId", eq.control_response.command_id);
            set(o, "state", eq.control_response.response_state);
            set_text(o, "result", eq.control_response.result);
            set(o, "fieldCount", eq.control_response.field_count);
            any = true;
        }
        if (eq.display_control.last_update_us) {
            JsonObject o = object["equipment"]["displayControl"].to<JsonObject>();
            set_text(o, "displayId", eq.display_control.display_id);
            set_text(o, "pageId", eq.display_control.page_id);
            set(o, "state", eq.display_control.control_state);
            set_text(o, "value", eq.display_control.value);
            set(o, "fieldCount", eq.display_control.field_count);
            any = true;
        }
        if (eq.door_status.last_update_us) {
            JsonObject o = object["equipment"]["doorStatus"].to<JsonObject>();
            set_text(o, "doorId", eq.door_status.door_id);
            set(o, "doorState", eq.door_status.door_state);
            set(o, "lockState", eq.door_status.lock_state);
            set_text(o, "description", eq.door_status.description);
            set(o, "fieldCount", eq.door_status.field_count);
            any = true;
        }
        return any;
    }

    bool write_complex_value(const ship_data_model::DataModel<Real>& model, const SignalKMappedValue<Real>& value, JsonVariant target) const {
        const auto kind = value.object_kind;
        if (kind == SignalKObjectKind::DateTime) {
            const auto& fix = model.gnss.fix;
            char timestamp[32];
            if (!fix.date_year.valid || !fix.date_month.valid || !fix.date_day.valid || !fix.timestamp_s.valid ||
                !format_signalk_datetime_utc(timestamp, sizeof(timestamp), fix.date_year.value, fix.date_month.value,
                                             fix.date_day.value, static_cast<double>(fix.timestamp_s.value))) return false;
            target.set(timestamp);
            return true;
        }

        JsonObject object = target.to<JsonObject>();
        if (kind == SignalKObjectKind::Position) {
            const auto& fix = model.gnss.fix;
            if (!fix.fix_lat_deg.valid && !fix.fix_lon_deg.valid && !fix.fix_alt_hae_m.valid) return false;
            set(object, "latitude", fix.fix_lat_deg);
            set(object, "longitude", fix.fix_lon_deg);
            set(object, "altitude", fix.fix_alt_hae_m);
            return true;
        }
        if (kind == SignalKObjectKind::Attitude) {
            const auto& imu = model.ins.imu;
            if (!imu.roll_deg.valid && !imu.pitch_deg.valid && !imu.yaw_deg.valid) return false;
            if (value.include_roll) set_rad(object, "roll", imu.roll_deg);
            if (value.include_pitch) set_rad(object, "pitch", imu.pitch_deg);
            if (value.include_yaw) set_rad(object, "yaw", imu.yaw_deg);
            return true;
        }
        if (kind == SignalKObjectKind::Current) {
            const auto& sea = model.sea;
            if (!sea.current_speed_kn.valid && !sea.current_direction_deg.valid && !sea.current_direction_magnetic_deg.valid) return false;
            if (sea.current_speed_kn.valid) object["drift"] = knots_to_mps<Real>(sea.current_speed_kn.value);
            if (sea.current_direction_deg.valid) object["setTrue"] = deg_to_rad<Real>(sea.current_direction_deg.value);
            if (sea.current_direction_magnetic_deg.valid) object["setMagnetic"] = deg_to_rad<Real>(sea.current_direction_magnetic_deg.value);
            return true;
        }
        return write_object(model, value, object);
    }

    bool write_object(const ship_data_model::DataModel<Real>& model, const SignalKMappedValue<Real>& value, JsonObject object) const {
        const auto kind = value.object_kind;
        const SignalKAisDeltaWriter<Real> ais;
        switch (kind) {
        case SignalKObjectKind::AisTargets: return ais.write_targets(model, object);
        case SignalKObjectKind::AisOwnVessel: return ais.write_own_vessel(model, object, value.include_ais_navigation);
        case SignalKObjectKind::AisSafety: return ais.write_safety(model, object);
        case SignalKObjectKind::AisDataLinkStatus: return ais.write_data_link_status(model, object);
        case SignalKObjectKind::Dsc: return write_dsc(model, object);
        case SignalKObjectKind::InmarsatSafetyNet: return write_inmarsat(model, object);
        case SignalKObjectKind::Navtex: return write_navtex(model, object);
        case SignalKObjectKind::Alerts: return write_alerts(model, object);
        case SignalKObjectKind::Mob: return write_mob(model, object);
        case SignalKObjectKind::LegacyComm: return write_legacy_comm(model, object);
        case SignalKObjectKind::Position:
        case SignalKObjectKind::Attitude:
        case SignalKObjectKind::DateTime:
        case SignalKObjectKind::Current:
        case SignalKObjectKind::None:
        default: return false;
        }
    }
};

} // namespace signalk_mini
