#include <signalk_mini/signalk_client.hpp>
#include <signalk_mini/publisher.hpp>
#include <signalk_mini/signalk_full_model_writer.hpp>
#include <thread>
#include <fstream>
#include <signalk_mini/nmea0183_input.hpp>
#include <cstdlib>
#include <cstdio>

using namespace signalk_mini;
#define REQUIRE(x) do { if (!(x)) { std::fprintf(stderr,"Failed line %d: %s\n",__LINE__,#x); std::exit(1); } } while (0)

template<class Real>
void traffic_replay() {
    NavigationState<Real> nav;
    ModelStore<Real> db;
    db.set_navigation(&nav);
    SignalKInput<Real> in(db);
    const int64_t t = ship_data_model::midnight_us(2026,12,31);
    REQUIRE(in.initial(R"({"self":"boat","vessels":{"boat":{"mmsi":"123456789"},
        "urn:mrn:imo:mmsi:234567890":{
          "name":"SHIP","design":{"length":{"value":{"overall":20}},"beam":{"value":5},"aisShipType":{"value":{"id":70}}},
          "communication":{"callsignVhf":"ABC123"},
          "navigation":{"state":{"value":"moored"},"destination":{"commonName":{"value":"BOSTON"}},
          "position":{"timestamp":"2026-12-31T00:00:00Z","value":{"latitude":42,"longitude":-71}}},
          "sensors":{"ais":{"class":{"value":"B"},"type":{"value":"SAR"}}}}}})",1,t));
    auto& table = db.model().ais.targets;
    const auto slot = table.find(234567890);
    REQUIRE(slot >= 0);
    auto& a = table.targets[slot];
    REQUIRE(a.latitude_deg.valid && a.last_position_update_us == 1 && a.last_static_update_us == 1);
    REQUIRE(a.length_m.valid && a.length_m.value == 20 && a.beam_m.valid && a.beam_m.value == 5);
    REQUIRE(a.ship_type.valid && a.ship_type.value == 70 && a.navigation_status.value == 5);
    REQUIRE(a.class_known && a.class_b && a.special_known && a.sar_aircraft);
    REQUIRE(std::string(a.destination) == "BOSTON" && std::string(a.call_sign) == "ABC123");
    REQUIRE(in.delta(R"({"context":"vessels.urn:mrn:imo:mmsi:234567890","updates":[
      {"$source":"a","timestamp":"2026-12-31T00:00:02Z","values":[
        {"path":"navigation.rateOfTurn","value":0.01745329252},{"path":"navigation.speedOverGround","value":1}]},
      {"$source":"b","timestamp":"2026-12-31T00:00:01Z","values":[
        {"path":"navigation.speedOverGround","value":4}]},
      {"$source":"b","timestamp":"2026-12-31T00:00:03Z","values":[
        {"path":"navigation.speedOverGround","value":null}]}]})",5,t+3000000));
    REQUIRE(in.rejected() == 1 && a.speed_over_ground_kn.valid && std::abs(a.speed_over_ground_kn.value-1.94384449)<0.001);
    REQUIRE(a.rate_of_turn_deg_min.valid && std::abs(a.rate_of_turn_deg_min.value-60)<0.001);
    REQUIRE(a.last_dynamic_update_us == 5 && a.last_static_update_us == 1 && a.last_position_update_us == 1);
    REQUIRE(in.delta(R"({"context":"vessels.urn:mrn:imo:mmsi:123456789","updates":[{"values":[{"path":"name","value":"SELF"}]}]})",6,t));
    REQUIRE(table.find(123456789) < 0 && !db.pending_change_count());

    // A remote speed on a locally positioned vessel must not leak into
    // either REST or queued/current Signal K deltas.
    auto& local = table.touch(345678901,7);
    local.input_id = local.position_input_id = 10;
    local.latitude_deg.set(41,7);
    local.longitude_deg.set(4,7);
    local.last_position_update_us = 7;
    local.true_heading_deg.set(20,7);
    db.mark_changed(ModelField::AisTargetsObject,10,7);
    REQUIRE(in.delta(R"({"context":"vessels.urn:mrn:imo:mmsi:345678901","updates":[
        {"$source":"a","values":[{"path":"navigation.speedOverGround","value":3}]},
        {"$source":"b","values":[{"path":"navigation.headingTrue","value":null},
                                 {"path":"navigation.speedOverGround","value":null}]}]})",8,t));
    REQUIRE(local.true_heading_deg.valid && local.speed_over_ground_kn.valid);
    SignalKMiniConfig cfg;
    SignalKPublisher<Real> pub(db,cfg);
    struct Sink {
        std::string data;
        void write_signal_k_delta(const char* bytes, size_t n) { data.append(bytes,n); }
    } sink;
    pub.publish_pending(sink);
    pub.publish_current(sink,0,true);
    REQUIRE(sink.data.find("headingTrue") != std::string::npos && sink.data.find("speedOverGround") == std::string::npos);
    char json[8192];
    REQUIRE(SignalKFullModelWriter<Real>().write(json,sizeof json,db,cfg) > 0);
    REQUIRE(std::string(json).find("speedOverGround") == std::string::npos);
}

template<class Real>
void remote_instruments() {
    NavigationState<Real> nav;
    ModelStore<Real> db;
    db.set_navigation(&nav);
    SignalKInput<Real> in(db);
    const auto t = ship_data_model::midnight_us(2026,12,31);
    REQUIRE(in.initial(R"({"self":"boat","vessels":{"boat":{}}})",1,t));
    const std::string values = R"({"updates":[{"source":{"label":"gps","src":"5"},"values":[
        {"path":"navigation.position","value":{"latitude":40,"longitude":-70}},
        {"path":"navigation.gnss.methodQuality","value":"GNSS Fix"},
        {"path":"navigation.gnss.satellites","value":9},{"path":"navigation.gnss.fixType","value":3},
        {"path":"navigation.gnss.horizontalDilution","value":0.8},{"path":"navigation.verticalSpeed","value":-2},
        {"path":"navigation.magneticVariation","value":-0.05235988},{"path":"navigation.magneticDeviation","value":0.05235988},
        {"path":"navigation.rateOfTurn","value":0.05235988},{"path":"navigation.attitude","value":{"roll":0.05235988,"pitch":-0.05235988}},
        {"path":"environment.wind.angleTrueWater","value":-0.05235988},{"path":"environment.wind.directionTrue","value":-0.05235988},
        {"path":"environment.wind.directionMagnetic","value":0.05235988}]}]})";
    REQUIRE(in.delta(values,2,t));
    REQUIRE(in.label(200) == "gps:5");
    using Q = Quantity;
    auto sample = db.snapshot(5);
    auto expired = db.snapshot(5000003);
    auto verify = [&](Q q, double expected) {
        REQUIRE(sample[q].valid && sample[q].age_us(5) == 3 && sample[q].source == 200);
        REQUIRE(std::abs(sample[q].value - expected) < 0.001 && !expired[q].valid);
    };
    verify(Q::MagneticVariationDeg,-3);
    verify(Q::MagneticDeviationDeg,3);
    verify(Q::RateOfTurnDegS,3);
    verify(Q::RollDeg,3);
    verify(Q::PitchDeg,-3);
    verify(Q::VerticalSpeedMs,-2);
    verify(Q::SatellitesUsed,9);
    verify(Q::FixType,3);
    verify(Q::FixQuality,1);
    REQUIRE(in.delta(R"({"updates":[{"source":{"label":"gps:5"},"values":[
        {"path":"navigation.attitude","value":null}]}]})",6,t));
    REQUIRE(db.snapshot(6)[Q::PitchDeg].valid);
    verify(Q::Hdop,0.8);
    verify(Q::TrueWindAngleDeg,-3);
    verify(Q::TrueWindDirectionDeg,357);
    verify(Q::TrueWindDirectionMagneticDeg,3);
    REQUIRE(in.delta(values,6000000,t));
    REQUIRE(db.snapshot(6000000)[Q::PitchDeg].valid);
    REQUIRE(in.delta(R"({"updates":[{"source":{"label":"gps","src":"5"},"values":[
        {"path":"navigation.attitude","value":null},{"path":"navigation.position","value":null},
        {"path":"environment.wind.angleTrueWater","value":null}]}]})",6000001,t));
    sample = db.snapshot(6000001);
    REQUIRE(!sample[Q::PitchDeg].valid && !sample[Q::VerticalSpeedMs].valid && !sample[Q::TrueWindAngleDeg].valid);
    REQUIRE(sample[Q::TrueWindDirectionDeg].valid && !db.pending_change_count());
}

void attitude_ownership() {
    ModelStore<double> db;
    SignalKInput<double> remote(db);
    REQUIRE(remote.initial(R"({"self":"boat","vessels":{"boat":{}}})",1,0));
    auto& imu = db.model().ins.imu;
    imu.pitch_deg.set(10,2);
    db.mark_changed(ModelField::ImuPitchDeg,{10,111},2);
    imu.roll_deg.set(20,3);
    db.mark_changed(ModelField::ImuRollDeg,{11,222},3);
    ConnectorConfig connectors[2];
    connectors[0].enabled = connectors[1].enabled = true;
    SignalKMiniConfig cfg;
    cfg.connectors = connectors;
    cfg.connector_count = 2;
    SignalKTypedModelView<double> view(db,cfg);
    unsigned count = 0;
    view.for_each_current_value([&](ModelField, const SignalKMappedValue<double>& m) {
        if (m.object_kind != SignalKObjectKind::Attitude) return;
        REQUIRE(m.source_id == 11 && m.peer == 222 && m.include_roll && !m.include_pitch);
        ++count;
    });
    REQUIRE(count == 1);
    SignalKFullModelWriter<double> writer;
    char json[8192];
    SignalKJsonStreamWriter out(json,sizeof json);
    REQUIRE(writer.write_api_path(out,"sources/connector1-222",db,cfg) == SignalKModelWriteResult::Written);
    REQUIRE(writer.write(json,sizeof json,db,cfg) > 0);
    REQUIRE(std::string(json).find(R"("connector1-222":{)") != std::string::npos);
    REQUIRE(remote.delta(R"({"updates":[{"values":[{"path":"navigation.attitude","value":{"roll":0.52}}]}]})",4,0));
    SignalKPublisher<double> pub(db,cfg);
    struct Sink {
        std::string data;
        void write_signal_k_delta(const char* bytes, size_t n) { data.append(bytes,n); }
    } sink;
    pub.publish_pending(sink);
    REQUIRE(sink.data.find("pitch") != std::string::npos && sink.data.find("roll") == std::string::npos);
    sink.data.clear();
    pub.publish_current(sink,0,true);
    REQUIRE(sink.data.find("pitch") != std::string::npos && sink.data.find("roll") == std::string::npos);
    REQUIRE(writer.write(json,sizeof json,db,cfg) > 0);
    REQUIRE(std::string(json).find("pitch") != std::string::npos && std::string(json).find("roll") == std::string::npos);
}

void blocked(const char* url, const char* marker) {
    NavigationState<double> nav;
    ModelStore<double> db;
    db.set_navigation(&nav);
    Nmea0183Input<double> local(db);
    SignalKInput<double> in(db);
    SignalKEndpoint endpoint;
    endpoint.discovery = url;
    endpoint.bearer_token = "local-test";
    endpoint.timeout_ms = 30000;
    SignalKClient<double> client(in, endpoint);
    while (!std::ifstream(marker)) {
        client.poll();
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }
    // The mock cannot release its response until this process exits.
    for (int i=0; i<3; ++i) {
        client.poll();
        const uint64_t now = 1000 + i;
        char line[128];
        std::snprintf(line,sizeof line,"$GPRMC,12352%d,A,4%d00.000,N,01131.000,E,5,84,311226,,,A",i,i);
        REQUIRE(local.feed_line(line,10,now,false));
        std::snprintf(line,sizeof line,"$IIMWV,045,R,%d,N,A",5+i);
        REQUIRE(local.feed_line(line,11,now,false));
        auto frame = db.snapshot(now);
        REQUIRE(frame[Quantity::Position].value == 40+i && frame[Quantity::ApparentWindKn].value == 5+i);
    }
    client.poll();
    REQUIRE(!db.snapshot(6000000)[Quantity::Position].valid && !client.failures());
    const auto start = std::chrono::steady_clock::now();
    client.cancel();
    client.poll();
    REQUIRE(!client.connected() && std::chrono::steady_clock::now()-start < std::chrono::seconds(1));
}

void issue_replay() {
    NavigationState<double> nav;
    ModelStore<double> db;
    db.set_navigation(&nav);
    SignalKInput<double> in(db);
    const int64_t t = ship_data_model::midnight_us(2026,12,31);
    REQUIRE(in.initial(R"({"self":"boat","vessels":{"boat":{}}})",1,t));
    REQUIRE(in.delta(R"({
      "context":"vessels.urn:mrn:imo:mmsi:234567890",
      "updates":[{"$source":"ais-a","timestamp":"2026-12-31T00:00:00Z","values":[
        {"path":"name","value":"TEST VESSEL"},
        {"path":"navigation.position","value":{"latitude":42,"longitude":-71}},
        {"path":"navigation.speedOverGround","value":5.14444444444},
        {"path":"navigation.courseOverGroundTrue","value":1.5707963267948966},
        {"path":"navigation.headingTrue","value":3.141592653589793}
      ]}]})",1000,t));
    auto& table=db.model().ais.targets;
    auto read=[&]() {
        const auto i=table.find(234567890);
        REQUIRE(i>=0);
        return table.targets[i];
    };
    const auto a=read();
    REQUIRE(a.latitude_deg.valid && a.latitude_deg.value==42);
    REQUIRE(a.longitude_deg.valid && a.longitude_deg.value==-71);
    REQUIRE(a.speed_over_ground_kn.valid && std::abs(a.speed_over_ground_kn.value-10)<0.001);
    REQUIRE(a.course_over_ground_deg.valid && std::abs(a.course_over_ground_deg.value-90)<0.001);
    REQUIRE(a.true_heading_deg.valid && std::abs(a.true_heading_deg.value-180)<0.001);
    REQUIRE(!db.snapshot(1000)[Quantity::Position].valid);
    REQUIRE(!db.snapshot(1000)[Quantity::SpeedOverGroundKn].valid);
    REQUIRE(in.delta(R"({
      "context":"vessels.urn:mrn:imo:mmsi:234567890",
      "updates":[{"$source":"ais-a","timestamp":"2026-12-31T00:00:01Z","values":[
        {"path":"navigation.speedOverGround","value":null}
      ]}]})",1001000,t+1000000));
    const auto b=read();
    REQUIRE(!b.speed_over_ground_kn.valid && b.course_over_ground_deg.valid);
    REQUIRE(b.last_position_update_us==a.last_position_update_us);
    REQUIRE(!db.pending_change_count());
}


template<class Real>
void ordering_replay() {
    NavigationState<Real> nav;
    ModelStore<Real> db;
    db.set_navigation(&nav);
    SignalKInput<Real> in(db);
    const auto utc = ship_data_model::midnight_us(2026,12,31) + 5000000;
    REQUIRE(in.initial(R"({"self":"boat","vessels":{"boat":{}}})",1,utc));
    auto send = [&](int second, const char* value, uint64_t now, const char* path = "navigation.headingTrue") {
        std::string json = R"({"context":"vessels.boat","updates":[{"$source":"compass","timestamp":"2026-12-31T00:00:0)";
        json += std::to_string(second);
        json += R"(Z","values":[{"path":")";
        json += path;
        json += R"(","value":)";
        json += value;
        json += "}]}]}";
        REQUIRE(in.delta(json,now,utc));
    };
    const auto q = Quantity::HeadingTrueDeg;
    send(3,"1.5707963267948966",1000);
    auto first = db.snapshot(1000);
    REQUIRE(first[q].valid && std::abs(first[q].value-90)<0.001);
    send(2,"0",2000);
    auto next = db.snapshot(2000);
    REQUIRE(!next.changed(q,first) && next[q].received_us==first[q].received_us);
    REQUIRE(next[q].valid && std::abs(next[q].value-90)<0.001);
    send(1,"null",3000);
    REQUIRE(!db.snapshot(3000).changed(q,first));
    send(4,"null",4000);
    REQUIRE(!db.snapshot(4000)[q].valid);
    send(3,"0",5000);
    REQUIRE(!db.snapshot(5000)[q].valid);
    send(5,"0",6000);
    REQUIRE(db.snapshot(6000)[q].valid && db.snapshot(6000)[q].value==0);

    using Q = Quantity;
    nav.set_independent_motion(200);
    const struct { const char* path; Q quantity; } fields[] = {
        {"navigation.speedOverGround",Q::SpeedOverGroundKn},
        {"navigation.courseOverGroundTrue",Q::CourseTrueDeg},
        {"environment.depth.belowTransducer",Q::DepthTransducerM},
        {"environment.wind.speedApparent",Q::ApparentWindKn},
    };
    for (auto field : fields) {
        send(3,"1",7000,field.path);
        auto good = db.snapshot(7000);
        REQUIRE(good[field.quantity].valid);
        send(2,"0",7100,field.path);
        send(1,"null",7200,field.path);
        auto unchanged = db.snapshot(7200);
        REQUIRE(!unchanged.changed(field.quantity,good) && unchanged.event_sequence == good.event_sequence);
        REQUIRE(unchanged[field.quantity].received_us == 7000);
        send(4,"null",7300,field.path);
        send(3,"1",7400,field.path);
        REQUIRE(!db.snapshot(7400)[field.quantity].valid);
        send(5,"0",7500,field.path);
        REQUIRE(db.snapshot(7500)[field.quantity].valid);
    }
    const auto rest = R"({"self":"boat","vessels":{"boat":{"navigation":{"headingTrue":{
        "$source":"compass","timestamp":"2026-12-31T00:00:06Z","value":1.0}}}}})";
    REQUIRE(in.initial(rest,8000,utc));
    send(5,"null",8100);
    REQUIRE(db.snapshot(8100)[q].received_us == 8000);
    send(6,"0",8200); // Equal scalar timestamps follow arrival order.
    REQUIRE(db.snapshot(8200)[q].value == 0);
    REQUIRE(in.delta(R"({"updates":[{"$source":"compass","values":[
        {"path":"navigation.headingTrue","value":1}]}]})",8300,utc));
    send(5,"null",8400);
    REQUIRE(db.snapshot(8400)[q].received_us == 8300 && db.snapshot(8400)[q].valid);
    REQUIRE(in.delta(R"({"updates":[{"$source":"backup","timestamp":"2026-12-31T00:00:01Z",
        "values":[{"path":"navigation.headingTrue","value":2}]}]})",8500,utc));
    const auto backup = db.snapshot(8500);
    REQUIRE(backup[q].source == 201);
    send(5,"1",8600);
    REQUIRE(!db.snapshot(8600).changed(q,backup) && db.source_id_for(ModelField::ImuHeadingTrueDeg) == 201);
    send(7,"null",8700);
    REQUIRE(!db.snapshot(8700).changed(q,backup));
    in.disconnected(8800);
    const auto disconnected = db.snapshot(8800);
    REQUIRE(in.initial(rest,8900,utc));
    REQUIRE(!db.snapshot(8900)[q].valid && db.snapshot(8900).event_sequence == disconnected.event_sequence);
    send(7,"1",9000);
    REQUIRE(db.snapshot(9000)[q].valid && !db.pending_change_count());
}

int main(int argc, char** argv) {
    ordering_replay<double>();
    ordering_replay<float>();
    REQUIRE(argc >= 2);
    REQUIRE(curl_global_init(CURL_GLOBAL_DEFAULT) == CURLE_OK);
    struct Cleanup { ~Cleanup() { curl_global_cleanup(); } } cleanup;
    if (argc == 4) { blocked(argv[1],argv[3]); return 0; }
    issue_replay();
    attitude_ownership();
    traffic_replay<float>();
    traffic_replay<double>();
    remote_instruments<float>();
    remote_instruments<double>();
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
    {
        SignalKEndpoint endpoint;
        endpoint.discovery = argv[1];
        endpoint.paths = {"navigation.position", "navigation.speedOverGround"};
        endpoint.bearer_token = "local-test";
        endpoint.retry_us = 10000;
        SignalKClient<double> client(input, endpoint);
        Nmea0183Input<double> local(store);
        for (unsigned i=0; i<500 && !store.model().gnss.fix.speed_kn.valid; ++i) {
            char line[64];
            std::snprintf(line, sizeof line, "$IIMWV,045,R,%u,N,A", 5+i);
            const auto tick = std::chrono::duration_cast<std::chrono::microseconds>(
                std::chrono::steady_clock::now().time_since_epoch()).count();
            REQUIRE(local.feed_line(line, 12, tick, false));
            client.poll();
            const auto wind = store.snapshot(tick)[Quantity::ApparentWindKn];
            REQUIRE(wind.valid && wind.source == 12 && wind.value == 5+i);
            ModelChange change;
            while (store.changes().pop(change)) REQUIRE(change.source_id == 12);
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        REQUIRE(input.self() == "boat");
        REQUIRE(client.failures() == 1);
        // The first session's keel reading stays historical after reconnect.
        const auto now = std::chrono::duration_cast<std::chrono::microseconds>(
            std::chrono::steady_clock::now().time_since_epoch()).count();
        REQUIRE(!store.snapshot(now)[Quantity::DepthKeelM].valid);
        local.disconnect(12, 0, now);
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
}
