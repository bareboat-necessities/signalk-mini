// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <type_traits>

#include "config.hpp"
#include "memory_profile.hpp"
#include "signalk_delta_writer.hpp"
#include "signalk_json_stream_writer.hpp"
#include "units.hpp"
#include "model_store.hpp"
#include "signalk_mapper.hpp"
#include "signalk_typed_view.hpp"
#include "source_value_recorder.hpp"

namespace signalk_mini {

// Builds one Signal K delta in a caller-owned fixed buffer:
// {"context":C,"updates":[{"timestamp":T,"source":{"label":L},"values":[V,...]}]}\r\n
// Room for the closing bytes is reserved up front, so every accepted value
// leaves a complete delta. After finish() the header is still in the buffer,
// so reopen() starts the next delta of a split without rebuilding it.
class SignalKDeltaFrame {
public:
    enum class AddResult : uint8_t { Added, Full, TooLarge };

    SignalKDeltaFrame(char* buffer, size_t capacity)
        : buffer_(buffer), out_(buffer, capacity > TrailerLen ? capacity - TrailerLen : 0) {}

    bool open() const { return open_; }
    size_t count() const { return count_; }

    bool begin(const char* context, const char* timestamp, const char* source_label) {
        out_.rewind(0);
        open_ = out_.append_raw("{\"context\":") && out_.append_quoted(context) &&
                out_.append_raw(",\"updates\":[{\"timestamp\":") && out_.append_quoted(timestamp) &&
                out_.append_raw(",\"source\":{\"label\":") &&
                out_.append_quoted(source_label ? source_label : "signalk-mini") &&
                out_.append_raw("},\"values\":[") && out_.ok();
        header_len_ = open_ ? out_.size() : 0;
        count_ = 0;
        return open_;
    }

    void reopen() {
        if (header_len_ == 0 || !out_.rewind(header_len_)) return;
        open_ = true;
        count_ = 0;
    }

    // write_value appends one JSON value for `path`.
    template<typename WriteValue>
    AddResult add(const char* path, WriteValue&& write_value) {
        const size_t mark = out_.size();
        const bool written = (count_ == 0 || out_.append_char(',')) &&
                             out_.append_raw("{\"path\":") && out_.append_quoted(path ? path : "") &&
                             out_.append_raw(",\"value\":") && write_value(out_) &&
                             out_.append_char('}') && out_.ok();
        if (written) {
            last_mark_ = mark;
            ++count_;
            return AddResult::Added;
        }
        out_.rewind(mark);
        return count_ == 0 ? AddResult::TooLarge : AddResult::Full;
    }

    // Removes the value added by the last successful add().
    void undo_last() {
        if (count_ == 0 || !out_.rewind(last_mark_)) return;
        --count_;
    }

    size_t finish() {
        const bool has_values = open_ && count_ != 0;
        open_ = false;
        if (!has_values) return 0;
        size_t len = out_.size();
        memcpy(buffer_ + len, Trailer, TrailerLen);
        len += TrailerLen;
        buffer_[len] = '\0';
        return len;
    }

private:
    static constexpr char Trailer[] = "]}]}\r\n";
    static constexpr size_t TrailerLen = sizeof(Trailer) - 1;

    char* buffer_;
    SignalKJsonStreamWriter out_;
    size_t header_len_ = 0;
    size_t last_mark_ = 0;
    size_t count_ = 0;
    bool open_ = false;
};

// Position of a resumable snapshot: a model field, an instance record or an AIS
// slot, and how many values of it were already delivered when it spans several
// deltas.
struct SignalKSnapshotCursor {
    uint16_t position = 0;
    uint16_t value = 0;
    bool started() const { return position != 0; }
};

template<typename Real, size_t MaxJsonBufferSize = DefaultSignalKJsonBufferSize, size_t MaxBatchValues = DefaultSignalKBatchValues>
class SignalKPublisher {
public:
    // Resumable snapshot cursor: model fields first, then one slot per instance
    // record, then one per AIS target.
    static constexpr uint16_t SnapshotInstanceCursorBase = static_cast<uint16_t>(ModelField::Count);
    static constexpr uint16_t SnapshotAisCursorBase =
        static_cast<uint16_t>(SnapshotInstanceCursorBase + InstanceSlotCount);
    static_assert(static_cast<size_t>(SnapshotAisCursorBase) + ship_data_model::AIS_TARGET_TABLE_CAPACITY < UINT16_MAX,
                  "Snapshot cursor exceeds its index range");
    static constexpr uint16_t SnapshotCursorEnd =
        static_cast<uint16_t>(SnapshotAisCursorBase + ship_data_model::AIS_TARGET_TABLE_CAPACITY);

    SignalKPublisher(ModelStore<Real>& store, const SignalKMiniConfig& config)
        : store_(store), config_(config) {
        static_assert(MaxBatchValues > 0, "SignalKPublisher batch size must be greater than zero");
    }

    // Sends queued model changes, batched per source. A delta is closed and sent
    // when the next value does not fit the JSON buffer, so nothing is dropped
    // unless a single value is larger than the whole buffer.
    template<typename DeltaSink>
    void publish_pending(DeltaSink& sink) {
        const size_t json_capacity = effective_json_buffer_size();
        if (json_capacity == 0) return;

        char timestamp[32];
        if (!format_signalk_timestamp_utc(timestamp, sizeof(timestamp))) return;

        SignalKDeltaFrame frame(json_, json_capacity);
        ReceiverId frame_source_id;
        // Fields that share a path (latitude and longitude both map to
        // navigation.position) are queued as separate changes; send it once.
        const char* last_path = nullptr;
        ModelChange change;
        uint16_t slot;
        size_t processed = 0;
        const size_t max_changes = static_cast<size_t>(config_.publisher.max_changes_per_tick);

        uint64_t peer = 0;
        while (processed < max_changes && store_.changes().pop(change, &slot, &peer)) {
            const ReceiverId receiver{change.source_id, peer};
            char label[96];
            ++processed;

            if (is_instance_field(change.field)) {
                publish_instance_change(sink, frame, frame_source_id, timestamp, change.field, slot, receiver);
                last_path = nullptr;
                continue;
            }

            const char* source_label = receiver_label(receiver, label);
            SignalKMappedValue<Real> mapped;
            const bool mapped_ok = change.field != ModelField::AisTargetsObject &&
                                   mapper_.map_change(store_.model(), change, mapped) && mapped.path;
            if (change.field == ModelField::AisTargetsObject ||
                (mapped_ok && mapped.kind == SignalKMappedValueKind::Object && mapped.object_kind == SignalKObjectKind::AisTargets)) {
                flush(sink, frame);
                const auto& table = store_.model().ais.targets;
                if (slot != UINT16_MAX) {
                    if (slot < table.slots())
                        publish_ais_target(sink, frame, timestamp, source_label, slot, nullptr, &change);
                    continue;
                }
                for (size_t i = 0; i < table.slots(); ++i) {
                    publish_ais_target(sink, frame, timestamp, source_label, i, nullptr);
                }
                continue;
            }
            const bool lost = change.fix_lost && change.field == ModelField::GnssFixLatDeg;
            if (change.unavailable) mapped.path = store_.instrument_path(change.field);
            else if (lost) mapped.path = signalk_path::NavigationPosition;
            else if (change.fix_lost && change.field != ModelField::GnssFixValid) continue;
            if (change.fix_lost && change.field == ModelField::GnssFixValid) mapped.boolean = false;
            if (!mapped_ok && !lost && !change.unavailable) continue;
            if (mapped.object_kind == SignalKObjectKind::Attitude && !select_attitude(store_, receiver, mapped)) continue;
            const auto current = store_.receiver_for(change.field);
            const auto* own = current == receiver ? nullptr : store_.source_values().find(mapped.path, change.source_id, peer);
            if ((store_.remote(current.source) || (peer && current != receiver)) && !own && !change.fix_lost && !change.unavailable) continue;
            if (frame.open() && receiver == frame_source_id && mapped.path == last_path) continue;

            if (frame.open() && (receiver != frame_source_id || frame.count() >= MaxBatchValues)) flush(sink, frame);
            if (!frame.open()) {
                if (!frame.begin(context(), timestamp, source_label)) {
                    ++dropped_publish_count_;
                    continue;
                }
                frame_source_id = receiver;
            }
            // For a multi-source path the model holds whichever source wrote
            // last; send this change's own source value instead.
            last_path = mapped.path;
            if (lost || change.unavailable) {
                add_or_split(sink, frame, mapped.path, [](SignalKJsonStreamWriter& out) { return out.append_raw("null"); });
            } else if (change.fix_lost) {
                add_value(sink, frame, mapped);
            } else if (own) {
                add_or_split(sink, frame, mapped.path, [&](SignalKJsonStreamWriter& out) {
                    return signalk_write_source_value(out, *own);
                });
            } else {
                add_value(sink, frame, mapped);
            }
        }

        flush(sink, frame);
    }

    // Sends the current typed model as deltas. With a cursor the snapshot is
    // resumable: if the sink refuses a delta (its write_signal_k_delta returns
    // false), *cursor is left at the first value of that delta (a field, and a
    // value within it when one field spans several deltas) and false is
    // returned; calling again with the same cursor continues from there.
    template<typename DeltaSink>
    bool publish_current(DeltaSink& sink, uint64_t now_us = 0, bool include_other_contexts = false,
                         SignalKSnapshotCursor* cursor = nullptr) {
        const size_t json_capacity = effective_json_buffer_size();
        if (json_capacity == 0) return true;
        char timestamp[32];
        if (!format_signalk_timestamp_utc(timestamp, sizeof(timestamp))) return true;

        SignalKSnapshotCursor local_cursor;
        SignalKSnapshotCursor& resume = cursor ? *cursor : local_cursor;
        if (!resume.started()) resume = SignalKSnapshotCursor{1, 0};
        SnapshotTracking tracking(*this, resume);

        SignalKTypedModelView<Real> view(store_, config_, now_us);
        SignalKDeltaFrame frame(json_, json_capacity);
        ReceiverId frame_source_id;

        for (uint16_t position = resume.position; position < SnapshotInstanceCursorBase; ++position) {
            SignalKMappedValue<Real> mapped;
            if (!view.selected_current_value(static_cast<ModelField>(position), mapped)) continue;
            const ReceiverId receiver{mapped.source_id, mapped.peer};
            char label[96];
            if (frame.open() && (receiver != frame_source_id || frame.count() >= MaxBatchValues)) {
                if (!flush(sink, frame)) return tracking.refused();
            }
            if (!frame.open()) {
                if (!frame.begin(context(), timestamp, receiver_label(receiver, label))) {
                    ++dropped_publish_count_;
                    continue;
                }
                frame_source_id = receiver;
            }
            tracking.enter(position);
            if (!add_value(sink, frame, mapped)) return tracking.refused();
        }
        bool accepted = true;
        for_each_instance(store_.model(), [&](const InstanceRef<Real>& record, size_t index) {
            const uint16_t position = static_cast<uint16_t>(SnapshotInstanceCursorBase + index);
            if (!accepted || position < resume.position) return;
            tracking.enter(position);
            accepted = publish_instance_record(sink, frame, frame_source_id, timestamp, record,
                [&](const SignalKInstanceLeaf<Real>& leaf) { return view.leaf_is_current(leaf); });
        });
        if (!accepted || !flush(sink, frame)) return tracking.refused();

        const auto& ais_table = store_.model().ais.targets;
        const bool send_ais = include_other_contexts && ais_table.target_count.valid &&
            view.field_is_current(ModelField::AisTargetsObject, ais_table.target_count.last_update_us);
        if (send_ais) {
            const char* source_label = view.source_label(store_.source_id_for(ModelField::AisTargetsObject));
            const uint16_t first = resume.position > SnapshotAisCursorBase ? resume.position : SnapshotAisCursorBase;
            for (uint16_t position = first; position < SnapshotAisCursorBase + ais_table.slots(); ++position) {
                tracking.enter(position);
                const size_t slot = position - SnapshotAisCursorBase;
                if (!publish_ais_target(sink, frame, timestamp, source_label, slot, &view)) return tracking.refused();
            }
        }
        resume = SignalKSnapshotCursor{};
        ++published_snapshot_count_;
        return true;
    }

    uint64_t dropped_publish_count() const { return dropped_publish_count_; }
    uint64_t published_delta_count() const { return published_delta_count_; }
    uint64_t published_value_count() const { return published_value_count_; }
    uint64_t published_snapshot_count() const { return published_snapshot_count_; }
    // Text values shortened because they could not fit an empty delta.
    uint64_t truncated_value_count() const { return truncated_value_count_; }

private:
    size_t effective_json_buffer_size() const {
        const size_t configured = static_cast<size_t>(config_.publisher.json_buffer_size);
        if (configured == 0) return 0;
        return configured < MaxJsonBufferSize ? configured : MaxJsonBufferSize;
    }

    const char* context() const {
        return config_.identity.self && config_.identity.self[0]
            ? config_.identity.self
            : "vessels.urn:mrn:signalk:uuid:00000000-0000-4000-8000-000000000001";
    }

    const char* receiver_label(ReceiverId id, char (&buffer)[96]) const {
        const char* base = label_for_source(id.source);
        if (!id.peer) return base;
        const int length = snprintf(buffer, sizeof(buffer), "%.71s", base ? base : "signalk-mini");
        const size_t used = length < 0 ? 0 : static_cast<size_t>(length) < 71 ? static_cast<size_t>(length) : 71;
        write_peer_suffix(buffer + used, sizeof(buffer) - used, config_.connectors, config_.connector_count,
                          static_cast<size_t>(id.source) - FirstConnectorSourceId, id.peer);
        return buffer;
    }

    const char* label_for_source(SourceId source_id) const {
        if (source_id >= FirstConnectorSourceId && config_.connectors) {
            const size_t index = static_cast<size_t>(source_id - FirstConnectorSourceId);
            if (index < config_.connector_count) {
                const char* label = config_.connectors[index].label;
                if (label && label[0]) return label;
            }
        }
        return config_.publisher.source_label ? config_.publisher.source_label : config_.identity.server_name;
    }

    // A sink may return bool to refuse a delta (used by resumable snapshots);
    // sinks returning void always accept.
    template<typename DeltaSink>
    static bool deliver(DeltaSink& sink, const char* json, size_t len) {
        using Result = decltype(sink.write_signal_k_delta(json, len));
        if constexpr (std::is_same<Result, bool>::value) {
            return sink.write_signal_k_delta(json, len);
        } else {
            sink.write_signal_k_delta(json, len);
            return true;
        }
    }

    template<typename DeltaSink>
    bool flush(DeltaSink& sink, SignalKDeltaFrame& frame) {
        const size_t values = frame.count();
        const size_t len = frame.finish();
        if (len == 0) return true;
        if (!deliver(sink, json_, len)) return false;
        ++published_delta_count_;
        published_value_count_ += values;
        return true;
    }

    // Adds one path/value, sending the current delta and continuing in a new one
    // when it does not fit. Returns false only if the sink refused that delta.
    template<typename DeltaSink, typename WriteValue>
    bool add_or_split(DeltaSink& sink,
                      SignalKDeltaFrame& frame,
                      const char* path,
                      WriteValue&& write_value) {
        SignalKDeltaFrame::AddResult result = SignalKDeltaFrame::AddResult::Added;
        if (!add_or_split_result(sink, frame, path, write_value, result)) return false;
        if (result == SignalKDeltaFrame::AddResult::TooLarge) ++dropped_publish_count_;
        return true;
    }

    // During a resumable snapshot: counts the values added for the current
    // field, skips those already delivered, and remembers where the delta
    // being built started so a refused delta can be resumed exactly.
    struct SnapshotTracking {
        SnapshotTracking(SignalKPublisher& owner_ref, SignalKSnapshotCursor& cursor_ref)
            : owner(owner_ref), cursor(cursor_ref), start_position(cursor_ref.position), skip(cursor_ref.value), frame_start(cursor_ref) {
            owner.tracking_ = this;
        }
        ~SnapshotTracking() { owner.tracking_ = nullptr; }

        // Values to skip belong to the resumed field only (it may have expired).
        void enter(uint16_t field_position) {
            if (field_position == position) return;
            if (field_position != start_position) skip = 0;
            position = field_position;
            value = 0;
        }

        bool refused() {
            cursor = frame_start;
            return false;
        }

        SignalKPublisher& owner;
        SignalKSnapshotCursor& cursor;
        uint16_t start_position = 0;
        uint16_t position = 0;
        uint16_t value = 0;
        uint16_t skip = 0;
        SignalKSnapshotCursor frame_start;
    };

    // `result` is TooLarge when the value does not fit even an empty delta.
    template<typename DeltaSink, typename WriteValue>
    bool add_or_split_result(DeltaSink& sink,
                             SignalKDeltaFrame& frame,
                             const char* path,
                             WriteValue&& write_value,
                             SignalKDeltaFrame::AddResult& result) {
        const bool was_empty = frame.count() == 0;
        result = frame.add(path, write_value);
        if (result == SignalKDeltaFrame::AddResult::Full) {
            if (!flush(sink, frame)) return false;
            frame.reopen();
            result = frame.add(path, write_value);
            if (result == SignalKDeltaFrame::AddResult::Added) note_added(frame, true);
            return true;
        }
        if (result == SignalKDeltaFrame::AddResult::Added) note_added(frame, was_empty);
        return true;
    }

    void note_added(SignalKDeltaFrame& frame, bool first_in_frame) {
        SnapshotTracking* t = tracking_;
        if (!t) return;
        if (t->skip > 0) {
            // Already delivered in an earlier pass.
            frame.undo_last();
            --t->skip;
            ++t->value;
            return;
        }
        if (first_in_frame) t->frame_start = SignalKSnapshotCursor{t->position, t->value};
        ++t->value;
    }

    // A value that is not sent still counts, so that cursor.value identifies
    // the same instance value when a snapshot resumes after values came or went.
    void note_absent() {
        SnapshotTracking* t = tracking_;
        if (!t) return;
        if (t->skip > 0) --t->skip;
        ++t->value;
    }

    // Sends the values of an instance record that were marked by `receiver` and
    // not published yet.
    template<typename DeltaSink>
    void publish_instance_change(DeltaSink& sink, SignalKDeltaFrame& frame, ReceiverId& frame_source,
                                 const char* timestamp, ModelField field, size_t slot, ReceiverId receiver) {
        const auto record = instance_table(store_.model(), field).at(slot);
        if (!record) return;
        publish_instance_record(sink, frame, frame_source, timestamp, record, [&](const SignalKInstanceLeaf<Real>& leaf) {
            return leaf.present && leaf.pending && store_.instance_receiver(leaf.origin) == receiver;
        });
        record.for_each_state([&](ship_data_model::InstanceState& value) {
            if (value.pending && store_.instance_receiver(value.origin) == receiver) value.pending = false;
        });
    }

    // Adds the selected values of one record to the current delta, one source
    // per delta. Returns false only if the sink refused a delta.
    template<typename DeltaSink, typename Select>
    bool publish_instance_record(DeltaSink& sink, SignalKDeltaFrame& frame, ReceiverId& frame_source,
                                 const char* timestamp, const InstanceRef<Real>& record, Select&& select) {
        char prefix[InstancePathCapacity];
        record.prefix(prefix);
        bool accepted = true;
        record.for_each_leaf([&](const SignalKInstanceLeaf<Real>& leaf) {
            if (!accepted) return;
            if (!select(leaf)) { note_absent(); return; }
            const ReceiverId receiver = store_.instance_receiver(leaf.origin);
            if (frame.open() && (receiver != frame_source || frame.count() >= MaxBatchValues) && !flush(sink, frame)) {
                accepted = false;
                return;
            }
            char path[InstancePathCapacity];
            char label[96];
            if (!instance_path(path, prefix, leaf.suffix) ||
                (!frame.open() && !frame.begin(context(), timestamp, receiver_label(receiver, label)))) {
                ++dropped_publish_count_;
                note_absent();
                return;
            }
            frame_source = receiver;
            SignalKDeltaFrame::AddResult result = SignalKDeltaFrame::AddResult::Added;
            accepted = add_or_split_result(sink, frame, path, [&](SignalKJsonStreamWriter& out) {
                return signalk_json_write_mapped_scalar(out, leaf.value);
            }, result);
            if (accepted && result == SignalKDeltaFrame::AddResult::TooLarge && leaf.value.kind == SignalKMappedValueKind::Alert)
                accepted = add_shortened_alert(sink, frame, path, *leaf.value.alert, result);
            if (accepted && result == SignalKDeltaFrame::AddResult::TooLarge) {
                ++dropped_publish_count_;
                note_absent();
            }
        });
        return accepted;
    }

    // The state of an alert must arrive, so its texts give way: first the place.
    template<typename DeltaSink>
    bool add_shortened_alert(DeltaSink& sink, SignalKDeltaFrame& frame, const char* path,
                             ship_data_model::DeviceAlertReport alert, SignalKDeltaFrame::AddResult& result) {
        while (result == SignalKDeltaFrame::AddResult::TooLarge && (alert.location[0] || alert.text[0])) {
            char* const text = alert.location[0] ? alert.location : alert.text;
            const size_t len = strlen(text);
            text[len > 16 ? len - len / 4 : len - 1] = '\0';
            if (!add_or_split_result(sink, frame, path, [&](SignalKJsonStreamWriter& out) {
                    return signalk_json_write_alert(out, alert);
                }, result)) return false;
        }
        if (result != SignalKDeltaFrame::AddResult::TooLarge) ++truncated_value_count_;
        return true;
    }

    // Adds one mapped value. If it cannot fit even an empty delta, an object is
    // sent member by member under sub-paths (path.member, same Signal K tree),
    // and text is shortened to fit; only what still cannot fit is dropped.
    template<typename DeltaSink>
    bool add_value(DeltaSink& sink, SignalKDeltaFrame& frame, const SignalKMappedValue<Real>& mapped) {
        SignalKDeltaFrame::AddResult result = SignalKDeltaFrame::AddResult::Added;
        if (!add_or_split_result(sink, frame, mapped.path, [&](SignalKJsonStreamWriter& out) {
                return writer_.write_value(out, store_.model(), mapped);
            }, result)) return false;
        if (result != SignalKDeltaFrame::AddResult::TooLarge) return true;

        if (mapped.kind == SignalKMappedValueKind::Text) {
            return add_truncated_text(sink, frame, mapped.path, mapped.text, mapped.text ? strlen(mapped.text) : 0);
        }
        if (mapped.kind != SignalKMappedValueKind::Object) {
            ++dropped_publish_count_;
            return true;
        }
        JsonDocument doc;
        JsonVariant value = doc.to<JsonVariant>();
        // An object with no members present has no value to send; that is not a drop.
        if (!writer_.build_object_value(store_.model(), mapped, value)) return true;
        return add_json_split(sink, frame, mapped.path, value, 0);
    }

    static constexpr uint8_t MaxObjectSplitDepth = 3;

    template<typename DeltaSink>
    bool add_json_split(DeltaSink& sink, SignalKDeltaFrame& frame, const char* path, JsonVariantConst value, uint8_t depth) {
        SignalKDeltaFrame::AddResult result = SignalKDeltaFrame::AddResult::Added;
        if (!add_or_split_result(sink, frame, path, [&](SignalKJsonStreamWriter& out) {
                return out.append_json(value);
            }, result)) return false;
        if (result != SignalKDeltaFrame::AddResult::TooLarge) return true;

        if (value.is<const char*>()) {
            const char* text = value.as<const char*>();
            return add_truncated_text(sink, frame, path, text, text ? strlen(text) : 0);
        }
        if (!value.is<JsonObjectConst>() || depth >= MaxObjectSplitDepth) {
            ++dropped_publish_count_;
            return true;
        }
        for (JsonPairConst member : value.as<JsonObjectConst>()) {
            char child_path[160];
            const int len = path && path[0]
                ? snprintf(child_path, sizeof(child_path), "%s.%s", path, member.key().c_str())
                : snprintf(child_path, sizeof(child_path), "%s", member.key().c_str());
            if (len <= 0 || static_cast<size_t>(len) >= sizeof(child_path)) {
                ++dropped_publish_count_;
                continue;
            }
            if (!add_json_split(sink, frame, child_path, member.value(), static_cast<uint8_t>(depth + 1))) return false;
        }
        return true;
    }

    // Sends the longest prefix of `text` that fits an empty delta.
    template<typename DeltaSink>
    bool add_truncated_text(DeltaSink& sink, SignalKDeltaFrame& frame, const char* path, const char* text, size_t len) {
        while (len > 0) {
            len = len > 16 ? len - len / 4 : len - 1;
            while (len > 0 && (static_cast<unsigned char>(text[len]) & 0xC0u) == 0x80u) --len;
            SignalKDeltaFrame::AddResult result = SignalKDeltaFrame::AddResult::Added;
            if (!add_or_split_result(sink, frame, path, [&](SignalKJsonStreamWriter& out) {
                    return out.append_quoted(text, len);
                }, result)) return false;
            if (result != SignalKDeltaFrame::AddResult::TooLarge) {
                ++truncated_value_count_;
                return true;
            }
        }
        ++dropped_publish_count_;
        return true;
    }

    // Publishes one AIS target table slot in its own vessel context. Large
    // targets are split across deltas like any other batch.
    template<typename DeltaSink>
    bool publish_ais_target(DeltaSink& sink,
                            SignalKDeltaFrame& frame,
                            const char* timestamp,
                            const char* source_label,
                            size_t slot,
                            const SignalKTypedModelView<Real>* current_view, const ModelChange* pending = nullptr) {
        const auto& target = store_.model().ais.targets.targets[slot];
        if (!target.occupied || (current_view && !current_view->ais_target_is_current(target)) ||
            !target.mmsi.valid || !is_vessel_mmsi(target.mmsi.value)) return true;

        // A static message can arrive from another receiver while a
        // position is queued. Publish each part under its own origin.
        const SourceId position_source = target.position_input_id ? target.position_input_id : target.input_id;
        const SourceId identity_source = target.name_input_id ? target.name_input_id : target.input_id;
        const bool identity = !store_.remote(identity_source) && (!pending || pending->source_id == identity_source);
        const bool live = !store_.remote(position_source) && !target.stale &&
            (!current_view || current_view->timestamp_current(target.last_position_update_us)) &&
            (!pending || (pending->ais_position && pending->source_id == position_source));
        if (!identity && !live) return true;
        const SourceId first_source = identity ? identity_source : position_source;
        if (first_source) source_label = label_for_source(first_source);
        char mmsi[10];
        if (!format_mmsi(mmsi, sizeof(mmsi), target.mmsi.value)) return true;
        char target_context[64];
        const int context_len = snprintf(target_context, sizeof(target_context), "vessels.urn:mrn:imo:mmsi:%s", mmsi);
        if (context_len <= 0 || static_cast<size_t>(context_len) >= sizeof(target_context)) return true;
        if (!frame.begin(target_context, timestamp, source_label)) {
            ++dropped_publish_count_;
            return true;
        }

        auto add = [&](const char* path, auto&& write) { return add_or_split(sink, frame, path, write); };
        if (identity && !add("", [&](SignalKJsonStreamWriter& out) {
                if (!out.append_char('{')) return false;
                if (target.vessel_name[0] &&
                    (!out.append_raw("\"name\":") || !out.append_quoted(target.vessel_name) || !out.append_char(','))) return false;
                return out.append_raw("\"mmsi\":") && out.append_quoted(mmsi) && out.append_char('}');
            })) return false;
        if (identity && live && position_source != identity_source) {
            if (!flush(sink, frame)) return false;
            if (!frame.begin(target_context, timestamp, label_for_source(position_source))) {
                ++dropped_publish_count_;
                return true;
            }
        }
        if (live && target.latitude_deg.valid && target.longitude_deg.valid &&
            !add("navigation.position", [&](SignalKJsonStreamWriter& out) {
                return out.append_raw("{\"latitude\":") && out.append_real(target.latitude_deg.value) &&
                       out.append_raw(",\"longitude\":") && out.append_real(target.longitude_deg.value) &&
                       out.append_char('}');
            })) return false;
        if (live && target.local_speed() &&
            !add("navigation.speedOverGround", [&](SignalKJsonStreamWriter& out) {
                return out.append_real(knots_to_mps<Real>(target.speed_over_ground_kn.value));
            })) return false;
        if (live && target.local_course() &&
            !add("navigation.courseOverGroundTrue", [&](SignalKJsonStreamWriter& out) {
                return out.append_real(deg_to_rad<Real>(target.course_over_ground_deg.value));
            })) return false;
        if (live && target.local_heading() &&
            !add("navigation.headingTrue", [&](SignalKJsonStreamWriter& out) {
                return out.append_real(deg_to_rad<Real>(target.true_heading_deg.value));
            })) return false;
        return flush(sink, frame);
    }

    static bool is_vessel_mmsi(int32_t mmsi) {
        return mmsi >= 200000000 && mmsi <= 799999999;
    }

    static bool format_mmsi(char* dst, size_t dst_size, int32_t mmsi) {
        if (!dst || dst_size < 10 || !is_vessel_mmsi(mmsi)) return false;
        return snprintf(dst, dst_size, "%09ld", static_cast<long>(mmsi)) == 9;
    }

    ModelStore<Real>& store_;
    const SignalKMiniConfig& config_;
    SignalKMapper<Real> mapper_;
    SignalKDeltaWriter<Real> writer_;
    char json_[MaxJsonBufferSize]{};
    uint64_t dropped_publish_count_ = 0;
    uint64_t published_delta_count_ = 0;
    uint64_t published_value_count_ = 0;
    uint64_t published_snapshot_count_ = 0;
    uint64_t truncated_value_count_ = 0;
    SnapshotTracking* tracking_ = nullptr;
};

} // namespace signalk_mini
