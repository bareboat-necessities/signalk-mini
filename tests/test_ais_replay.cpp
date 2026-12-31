#include <chrono>
#include <signalk_mini/publisher.hpp>
#include <signalk_mini/signalk_full_model_writer.hpp>
#include "replay.hpp"
// Synthetic 168-bit type 1 AIS reports, varying only MMSI.
static std::string position_report(unsigned mmsi) {
    const uint64_t first42 = ((1ULL << 32) | mmsi) << 4;
    std::string payload(28, '0');
    for (int i = 0; i < 7; ++i) {
        const unsigned v = (first42 >> (36 - 6 * i)) & 63;
        payload[i] = static_cast<char>(v + (v < 40 ? 48 : 56));
    }
    return "AIVDM,1,1,,A," + payload + ",0";
}
static std::string unavailable_longitude(unsigned mmsi) {
    auto report = position_report(mmsi);
    const auto start = report.find(",A,") + 3;
    // AIS class A longitudes at 181 degrees mean unavailable.
    for (unsigned i=0; i<28; ++i) {
        const auto bit = 61 + i;
        char& c = report[start + bit/6];
        unsigned v = c - (c >= 96 ? 56 : 48);
        v |= ((108600000u >> (27-i)) & 1u) << (5-bit%6);
        c = static_cast<char>(v + (v < 40 ? 48 : 56));
    }
    return report;
}

int main() {
    {
        Feed f;
        auto& table = f.store.model().ais.targets;
        require(f.send(position_report(234567890),10,'!'));
        const auto receipt = f.now;
        require(f.send(unavailable_longitude(234567891),10,'!'));
        const auto& missing = table.targets[table.find(234567891)];
        check(!missing.longitude_deg.valid && !missing.latitude_deg.valid && !missing.last_position_update_us,
              "A partial report cannot borrow another vessel's coordinates");
        require(f.send(unavailable_longitude(234567890),10,'!'));
        const auto& old = table.targets[table.find(234567890)];
        check(old.last_position_update_us == receipt && old.last_seen_us == f.now,
              "Unavailable coordinates cannot refresh an existing target's position age");
    }
    {
        // Type 5 fixture from tests/test_nmea_ais_interleaved.cpp, split across input IDs.
        Feed f;
        require(f.send("AIVDM,2,1,7,B,51mg=5@2Fe3t<4hk7;=@E=B1HE=<Dh000000,0",10,'!'));
        f.send("AIVDM,2,2,7,B,000U1PR347?os;B0DPSlP00000000000000,2",11,'!');
        check(!f.store.model().ais.static_voyage.mmsi.valid,
              "Shared input rejects AIS fragments from different sources");
    }
    {
        Feed f;
        for (unsigned i=0; i<17; ++i) require(f.send(position_report(200000000+i), 10, '!'));
        const auto& table = f.store.model().ais.targets;
        unsigned occupied = 0;
        for (const auto& target : table.targets) occupied += target.occupied;
        std::printf("After 17 different MMSIs, %u targets remain\n", occupied);
        check(occupied == (ship_data_model::AIS_TARGET_TABLE_CAPACITY < 17 ? ship_data_model::AIS_TARGET_TABLE_CAPACITY : 17), "Profile capacity");
    }
    {
        Feed f;
        const char* first = "AIVDM,2,1,7,B,51mg=5@2Fe3t<4hk7;=@E=B1HE=<Dh000000,0";
        const char* second = "AIVDM,2,2,7,B,000U1PR347?os;B0DPSlP00000000000000,2";
        auto& ais = f.store.model().ais;
        for (uint64_t peer = 0; peer < nmea0183_connector::NMEA_AIS_MULTIPART_SLOT_COUNT; ++peer)
            require(f.send(first,10,'!',42+peer));
        f.send(second,10,'!',99);
        check(!ais.static_voyage.mmsi.valid, "Same channel and sequence on another peer");
        require(f.send(first,10,'!',43));
        f.input.disconnect(10,43);
        f.send(second,10,'!',43);
        check(!ais.static_voyage.mmsi.valid, "Disconnect clears only that peer");
        require(f.send(second,10,'!',42));
        check(ais.static_voyage.mmsi.valid, "Original peer completes");
    }
    {
        Feed f;
        auto& table = f.store.model().ais.targets;
        unsigned events[4]{};
        table.context = events;
        table.observer = [](void* data, ship_data_model::AisEvent event, int32_t, uint64_t) {
            ++static_cast<unsigned*>(data)[static_cast<unsigned>(event)];
        };
        const auto start = std::chrono::steady_clock::now();
        constexpr unsigned count = ship_data_model::AIS_TARGET_TABLE_CAPACITY;
        for (unsigned i=0; i<count; ++i) {
            require(f.send(position_report(200000000+i), 10, '!'));
            if (i == 255) require(table.target_count.value == 256);
        }
        for (unsigned i=0; i<count; ++i) {
            require(f.send(position_report(200000000+i), 10, '!'));
            require(table.find(200000000+i) == static_cast<int32_t>(i));
        }
        const auto elapsed = std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
        std::printf("%u targets, %.0f reports/s, %zu B/target, model %zu B, store %zu B inline\n",
                    count, 2*count/elapsed, sizeof(table.targets[0]), sizeof(f.store.model()), sizeof(f.store));
        require(f.send(position_report(300000000), 10, '!'));
        check(events[3] == 1 && table.find(200000000) == -1, "Evict oldest");
        ship_data_model::ais_mark_targets_stale_older_than(table,f.now,f.now);
        ship_data_model::ais_expire_targets_older_than(table,f.now,f.now);
        check(events[1] == count-1 && events[2] == count-1 && table.target_count.value == 1, "Stale and expiry events");
        const auto before = events[0];
        ship_data_model::ais_clear_targets(table);
        require(f.send(position_report(300000001),10,'!'));
        check(events[0] == before + 1, "Clearing vessels keeps event observers");
    }
    {
        Feed f;
        const auto report = position_report(234567890);
        const auto first = "AIVDM,2,1,7,B,5" + report.substr(report.find(",A,")+4,6) + "2Fe3t<4hk7;=@E=B1HE=<Dh000000,0";
        const auto second = "AIVDM,2,2,7,B,000U1PR347?os;B0DPSlP00000000000000,2";
        require(f.send(report,10,'!') && f.send(first,10,'!') && f.send(second,10,'!'));
        require(f.store.model().ais.static_voyage.mmsi.value == 234567890);
        struct Sink {
            std::string data;
            void write_signal_k_delta(const char* s, size_t n) { data.append(s,n); }
        } sink;
        SignalKMiniConfig config;
        SignalKPublisher<double> publisher(f.store, config);
        publisher.publish_pending(sink);
        check(sink.data.find("navigation.position") != std::string::npos, "Static update preserves pending position");
        sink.data.clear();
        require(f.send(first,10,'!') && f.send(second,10,'!'));
        publisher.publish_pending(sink);
        check(sink.data.find("navigation.position") == std::string::npos, "Static data cannot refresh a published position");

        Feed other;
        ConnectorConfig connectors[2]{};
        connectors[0].label = "position-feed";
        connectors[1].label = "static-feed";
        config.connectors = connectors;
        config.connector_count = 2;
        SignalKPublisher<double> deferred(other.store, config);
        require(other.send(report,10,'!') && other.send(first,11,'!') && other.send(second,11,'!'));
        auto correct_source = [&]() {
            const auto pos = sink.data.find("navigation.position");
            if (pos == std::string::npos) return false;
            const auto start = sink.data.rfind("position-feed",pos);
            return start != std::string::npos && sink.data.find("static-feed",start) > pos;
        };
        sink.data.clear();
        deferred.publish_pending(sink);
        check(correct_source(), "Queued position retains its input across another receiver's static report");
        sink.data.clear();
        require(deferred.publish_current(sink,other.now,true));
        check(correct_source(), "Current position retains its input across another receiver's static report");

        SignalKFullModelWriter<double> rest;
        char json[8192];
        require(rest.write(json,sizeof(json),other.store,config,other.now) > 0);
        check(std::string(json).find("\"$source\":\"connector0\"") != std::string::npos, "REST uses the position receiver");

        Feed own;
        config.publisher.current_value_timeout_ms = 1000;
        SignalKPublisher<double> vdo(own.store,config);
        require(own.send("AIVDO,1,1,,A,11mg=5@P0oreDP8GD@44lRmD0000,0",10,'!'));
        sink.data.clear();
        vdo.publish_pending(sink);
        check(sink.data.find("\"latitude\"") != std::string::npos, "Own position is initially current");
        own.now += 600000000;
        require(own.send("AIVDO,2,1,7,B,51mg=5@2Fe3t<4hk7;=@E=B1HE=<Dh000000,0",10,'!'));
        require(own.send("AIVDO,2,2,7,B,000U1PR347?os;B0DPSlP00000000000000,2",10,'!'));
        auto static_only = [&]() {
            return sink.data.find("TEST VESSEL") != std::string::npos &&
                   sink.data.find("\"latitude\"") == std::string::npos &&
                   sink.data.find("speedOverGround") == std::string::npos;
        };
        sink.data.clear();
        vdo.publish_pending(sink);
        check(static_only(), "Static VDO delta omits old navigation");
        sink.data.clear();
        require(vdo.publish_current(sink,own.now));
        check(static_only(), "Static VDO snapshot omits expired navigation");
        require(rest.write(json,sizeof(json),own.store,config,own.now) > 0);
        sink.data = json;
        check(static_only(), "Static VDO REST response omits expired navigation");
    }
    return risks ? 1 : 0;
}
