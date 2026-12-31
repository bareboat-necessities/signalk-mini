// A dependency-free stand-in for the navigation fields used by BBN.
#include <signalk_mini/signalk_client.hpp>
#include "chart_mapping.hpp"

int main() {
    NavigationState<double> selection;
    ModelStore<double> db;
    db.set_navigation(&selection);
    SignalKInput<double> input(db);
    constexpr auto json = R"({"self":"boat","vessels":{"boat":{"navigation":{
        "position":{"value":{"latitude":42,"longitude":-71},"timestamp":"2026-12-31T00:00:00Z"},
        "speedOverGround":{"value":5.14444444444},"courseOverGroundTrue":{"value":1.57079632679},
        "headingMagnetic":{"value":1.6},"magneticVariation":{"value":-0.05},
        "gnss":{"horizontalAccuracy":{"value":3},"methodQuality":{"value":2}}
    }}}})";
    const auto utc = ship_data_model::midnight_us(2026,12,31);
    if (!input.initial(json,1,utc)) return 1;
    const auto s = chart_state(db.snapshot(250001));
    if (!s.position || s.position->first != 42 || s.position->second != -71 ||
        s.fix != Quality::differential || s.timestamp.time_since_epoch().count() != utc ||
        s.sourceAge.count() != 0.25 || s.headingTrue || !s.headingMagnetic ||
        !s.magneticVariation || *s.magneticVariation >= 0 || s.horizontalAccuracyMeters != 3 ||
        std::abs(s.speedOverGroundKnots.value_or(0)-10) > 0.001 ||
        std::abs(s.courseOverGroundTrue.value_or(0)-90) > 0.001) return 2;
    if (curl_global_init(CURL_GLOBAL_DEFAULT) != CURLE_OK) return 3;
    {
        SignalKClient<double> client(input, {});
        client.cancel();
    }
    curl_global_cleanup();
    return chart_state(db.snapshot(6000000)).position ? 4 : 0;
}
