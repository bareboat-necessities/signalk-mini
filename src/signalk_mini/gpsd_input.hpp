#pragma once

#include <stddef.h>
#include <stdint.h>

#include <gpsd.hpp>

#include "memory_profile.hpp"
#include "model_store.hpp"
#include "types.hpp"

namespace signalk_mini {

template<typename Real, size_t QueueCapacity = DefaultModelChangeQueueCapacity>
class GpsdInput {
public:
    explicit GpsdInput(ModelStore<Real, QueueCapacity>& store,
                       const char* device = nullptr,
                       bool include_sky = true,
                       bool include_gst = true)
        : store_(store), client_(device, include_sky, include_gst) {
        client_.set_device_selector([](void* context, const char* name) {
            return static_cast<GpsdInput*>(context)->select_device(name);
        }, this);
    }
    GpsdInput(const GpsdInput&) = delete;
    GpsdInput& operator=(const GpsdInput&) = delete;

    const char* device_name(uint64_t peer) const {
        return peer && peer <= used_ ? names_[peer - 1] : "";
    }

    bool feed_octets(const uint8_t* bytes,
                     size_t length,
                     SourceId connector,
                     uint64_t now_us,
                     ship_data_model::SensorSource source = ship_data_model::SensorSource::gpsd) {
        if (!bytes) return false;
        connector_ = connector;
        bool any = false;
        while (length) {
            const auto before = store_.model().gnss.fix;
            const auto accuracy = store_.model().gnss.fix_accuracy;
            const auto old_hdop = store_.model().gnss.dop_active_satellites.hdop.revision;
            const auto old_used = store_.model().gnss.sky_view.satellites_used.revision;
            size_t n = 0;
            while (n < length && bytes[n++] != '\n') {}
            selected_ = {connector, 0};
            const auto updates = client_.accept_octets(bytes, n, store_.model(), now_us, source);
            const auto source_id = selected_;
            bytes += n;
            length -= n;
            if (gpsd::has_update(updates, gpsd::UpdateKind::Sky)) {
                auto& model = store_.model();
                auto& fix = model.gnss.fix;
                const auto& used = model.gnss.sky_view.satellites_used;
                const auto& hdop = model.gnss.dop_active_satellites.hdop;
                if (used.valid && used.revision != old_used) fix.satellites_used.set(used.value, now_us);
                if (hdop.valid && hdop.revision != old_hdop) fix.hdop.set(hdop.value, now_us);
            }
            if (updates == gpsd::UpdateKind::None) continue;
            if (!store_.commit_fix(before, source_id, now_us)) {
                store_.model().gnss.fix_accuracy = accuracy;
                continue;
            }
            const auto& horizontal = store_.model().gnss.fix_accuracy.horizontal_accuracy_m;
            if (horizontal.revision != accuracy.horizontal_accuracy_m.revision)
                mark_if_updated(horizontal, ModelField::GnssFixAccuracyHorizontalM, source_id, now_us);
            mark_changes(updates, source_id, now_us);
            any = true;
        }
        return any;
    }

    void on_connected() { client_.on_connected(); }
    void on_disconnected(uint64_t now = 0) {
        for (size_t i = 0; i < used_; ++i) store_.disconnect({connector_, i+1}, now);
        used_ = 0;
        client_.on_disconnected();
    }
    gpsd::Client<Real>& client() { return client_; }
    const gpsd::Client<Real>& client() const { return client_; }

private:
    char names_[NavigationState<Real>::SourceLimit][128]{};
    size_t used_ = 0;
    SourceId connector_ = 0;
    ReceiverId selected_;
    bool select_device(const char* name) {
        if (*name) {
            size_t i = 0;
            while (i < used_ && strcmp(name, names_[i])) ++i;
            if (i == NavigationState<Real>::SourceLimit) return false;
            if (i == used_) strcpy(names_[used_++], name);
            selected_.peer = i+1;
        }
        return !store_.navigation() || store_.navigation()->admit(selected_);
    }

    void mark(ModelField field, ReceiverId source_id, uint64_t now_us) {
        store_.mark_changed(field, source_id, now_us);
    }

    template<typename T>
    void mark_if_updated(const ship_data_model::Stamped<T>& value,
                         ModelField field,
                         ReceiverId source_id,
                         uint64_t now_us) {
        if (value.valid && value.last_update_us == now_us) mark(field, source_id, now_us);
    }

    void mark_fix(ReceiverId source_id, uint64_t now_us) {
        const auto& accuracy = store_.model().gnss.fix_accuracy;
        mark_if_updated(accuracy.vertical_accuracy_m, ModelField::GnssFixAccuracyVerticalM, source_id, now_us);
        mark_if_updated(accuracy.speed_accuracy_m_s, ModelField::GnssFixAccuracySpeedMs, source_id, now_us);
        mark_if_updated(accuracy.track_accuracy_deg, ModelField::GnssFixAccuracyTrackDeg, source_id, now_us);
        mark_if_updated(accuracy.time_accuracy_s, ModelField::GnssFixAccuracyTimeS, source_id, now_us);
    }

    void mark_accuracy(ReceiverId source_id, uint64_t now_us) {
        const auto& accuracy = store_.model().gnss.fix_accuracy;
        const auto& dop = store_.model().gnss.dop_active_satellites;
        mark_if_updated(accuracy.vertical_accuracy_m, ModelField::GnssFixAccuracyVerticalM, source_id, now_us);
        mark_if_updated(accuracy.speed_accuracy_m_s, ModelField::GnssFixAccuracySpeedMs, source_id, now_us);
        mark_if_updated(accuracy.track_accuracy_deg, ModelField::GnssFixAccuracyTrackDeg, source_id, now_us);
        mark_if_updated(accuracy.time_accuracy_s, ModelField::GnssFixAccuracyTimeS, source_id, now_us);
        mark_if_updated(accuracy.pdop, ModelField::GnssFixAccuracyPdop, source_id, now_us);
        mark_if_updated(accuracy.vdop, ModelField::GnssFixAccuracyVdop, source_id, now_us);
        mark_if_updated(dop.pdop, ModelField::GnssDopActivePdop, source_id, now_us);
        mark_if_updated(dop.vdop, ModelField::GnssDopActiveVdop, source_id, now_us);
    }

    void mark_sky(ReceiverId source_id, uint64_t now_us) {
        const auto& sky = store_.model().gnss.sky_view;
        mark_if_updated(sky.satellites_in_view, ModelField::GnssSatellitesInView, source_id, now_us);
        if (sky.last_update_us == now_us && sky.observation_count > 0) {
            mark(ModelField::GnssSatellitePrn0, source_id, now_us);
            mark(ModelField::GnssSatelliteElevationDeg0, source_id, now_us);
            mark(ModelField::GnssSatelliteAzimuthDeg0, source_id, now_us);
            mark(ModelField::GnssSatelliteSnrDb0, source_id, now_us);
        }
    }

    void mark_changes(gpsd::UpdateKind updates, ReceiverId source_id, uint64_t now_us) {
        if (gpsd::has_update(updates, gpsd::UpdateKind::Fix)) mark_fix(source_id, now_us);
        if (gpsd::has_update(updates, gpsd::UpdateKind::Accuracy)) mark_accuracy(source_id, now_us);
        if (gpsd::has_update(updates, gpsd::UpdateKind::Sky)) mark_sky(source_id, now_us);
    }

    ModelStore<Real, QueueCapacity>& store_;
    gpsd::Client<Real> client_;
};

} // namespace signalk_mini
