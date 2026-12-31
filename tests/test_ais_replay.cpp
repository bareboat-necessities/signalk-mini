#include <chrono>
#include <signalk_mini/publisher.hpp>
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
int main() {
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
        require(f.send(first,10,'!',42));
        f.send(second,10,'!',43);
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
    }
    return risks ? 1 : 0;
}

