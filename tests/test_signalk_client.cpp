#include <signalk_mini/signalk_client.hpp>
#include <signalk_mini/publisher.hpp>
#include <signalk_mini/signalk_full_model_writer.hpp>
#include <thread>
#include <cstdlib>
#include <cstdio>

using namespace signalk_mini;
#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr,"Failed line %d: %s\n",__LINE__,#x); std::exit(1); } } while (0)

int main(int argc, char** argv) {
    REQUIRE(argc >= 2);
    NavigationState<double> state;
    ModelStore<double> store;
    store.set_navigation(&state);
    SignalKInput<double> input(store);
    if (argc == 3) {
        SignalKEndpoint endpoint;
        endpoint.discovery = argv[1];
        endpoint.paths = {"navigation.speedOverGround"};
        endpoint.retry_us = 50000;
        SignalKClient<double> client(input,endpoint);
        for (int i = 0; i < 500; ++i) {
            client.poll();
            if (store.model().ins.imu.heading_true_deg.valid) {
                REQUIRE(std::abs(store.model().ins.imu.heading_true_deg.value-179.2) < 0.001);
                REQUIRE(!store.pending_change_count());
                return 0;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        return 1;
    }
    const int64_t utc = ship_data_model::midnight_us(2026,12,31);
    REQUIRE(input.initial(R"({"self":"boat","vessels":{"boat":{"navigation":{"position":{"timestamp":"2026-12-30T12:00:00Z","value":{"latitude":3,"longitude":4}}}}}})",1,utc));
    REQUIRE(!store.model().gnss.fix.fix_lat_deg.valid && input.rejected() == 1);
    REQUIRE(input.delta(R"({"context":"vessels.boat","updates":[{"$source":"n2k","values":[{"path":"navigation.position","value":{"latitude":1,"longitude":2}},{"path":"navigation.headingTrue","value":1.57079632679}]}]})",2,utc));
    REQUIRE(store.snapshot(2)[Quantity::Position].valid);
    REQUIRE(std::abs(store.snapshot(2)[Quantity::HeadingTrueDeg].value - 90) < 0.001);
    REQUIRE(input.delta(R"({"context":"vessels.boat","updates":[{"$source":"n2k","values":[{"path":"navigation.position","value":null},{"path":"navigation.headingTrue","value":null}]}]})",3,utc));
    REQUIRE(!store.snapshot(3)[Quantity::Position].valid && !store.snapshot(3)[Quantity::HeadingTrueDeg].valid);
    REQUIRE(input.label(200) == "n2k");
    REQUIRE(input.delta(R"({"context":"vessels.boat","updates":[{"$source":"n2k","values":[{"path":"navigation.position","value":{"latitude":1,"longitude":2}}]}]})",4,utc));
    REQUIRE(store.snapshot(4)[Quantity::Position].valid);
    REQUIRE(input.delta(R"({"context":"vessels.boat","updates":[{"$source":"n2k","values":[{"path":"navigation.gnss.fixValid","value":null}]}]})",5,utc));
    REQUIRE(!store.snapshot(5)[Quantity::Position].valid);
    {
        store.model().sea.depth_m.set(42.5,6);
        store.mark_changed(ModelField::SeaDepthM,10,6);
        REQUIRE(input.delta(R"({"context":"vessels.boat","updates":[{"$source":"n2k","values":[{"path":"environment.depth.belowTransducer","value":33.5}]}]})",7,utc));
        SignalKMiniConfig config;
        SignalKPublisher<double> pub(store,config);
        struct Sink {
            std::string data;
            void write_signal_k_delta(const char* s, size_t n) { data.append(s,n); }
        } sink;
        pub.publish_pending(sink);
        REQUIRE(sink.data.find("42.5") != std::string::npos);
        REQUIRE(sink.data.find("33.5") == std::string::npos);
    }
    REQUIRE(curl_global_init(CURL_GLOBAL_DEFAULT) == CURLE_OK);
    {
        SignalKEndpoint endpoint;
        endpoint.discovery = argv[1];
        endpoint.paths = {"navigation.position", "navigation.speedOverGround"};
        endpoint.bearer_token = "local-test";
        endpoint.retry_us = 10000;
        SignalKClient<double> client(input, endpoint);
        for (unsigned i=0; i<500 && !store.model().gnss.fix.speed_kn.valid; ++i) {
            client.poll();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        REQUIRE(input.self() == "boat");
        REQUIRE(client.failures() == 1);
        REQUIRE(store.model().sea.depth_m.value == 7);
        REQUIRE(store.model().sea.depth_below_keel_m.value == 4);
        REQUIRE(store.model().gnss.fix.fix_lat_deg.value == 12.25);
        REQUIRE(store.model().gnss.fix.fix_lat_deg.valid);
        REQUIRE(std::abs(store.model().gnss.fix.speed_kn.value - 1.94384449) < 0.00001);
        REQUIRE(store.model().ais.targets.find(234567890) >= 0);
        REQUIRE(!store.pending_change_count());
        SignalKMiniConfig config;
        SignalKPublisher<double> pub(store,config);
        struct Sink { void write_signal_k_delta(const char*,size_t) { std::abort(); } } sink;
        pub.publish_current(sink,0,true);

        // Static and dynamic data for a vessel may have different origins.
        auto& target = store.model().ais.targets.touch(234567890,10);
        target.input_id = target.name_input_id = 10;
        std::snprintf(target.vessel_name,sizeof(target.vessel_name),"local-name");
        target.last_static_update_us = 10;
        store.mark_changed(ModelField::AisTargetsObject,10,10);
        struct Capture {
            std::string data;
            void write_signal_k_delta(const char* s, size_t n) { data.append(s,n); }
        } capture;
        pub.publish_pending(capture);
        pub.publish_current(capture,0,true);
        REQUIRE(capture.data.find("local-name") != std::string::npos);
        REQUIRE(capture.data.find("navigation.position") == std::string::npos);
        char json[8192];
        SignalKFullModelWriter<double> rest;
        REQUIRE(rest.write(json,sizeof(json),store,config) > 0);
        REQUIRE(std::string(json).find("local-name") != std::string::npos);
        REQUIRE(std::string(json).find("\"latitude\"") == std::string::npos);

        target.latitude_deg.set(42,11);
        target.longitude_deg.set(9,11);
        target.last_position_update_us = 11;
        target.position_input_id = 10;
        store.mark_changed(ModelField::AisTargetsObject,10,11);
        REQUIRE(input.delta(R"({"context":"vessels.urn:mrn:imo:mmsi:234567890","updates":[{"values":[{"path":"name","value":"remote-name"}]}]})",12,utc));
        capture.data.clear();
        pub.publish_pending(capture);
        REQUIRE(capture.data.find("navigation.position") != std::string::npos);
        REQUIRE(capture.data.find("remote-name") == std::string::npos);
        REQUIRE(rest.write(json,sizeof(json),store,config) > 0);
        REQUIRE(std::string(json).find("\"latitude\":42") != std::string::npos);
        REQUIRE(std::string(json).find("remote-name") == std::string::npos);
    }
    curl_global_cleanup();
}
