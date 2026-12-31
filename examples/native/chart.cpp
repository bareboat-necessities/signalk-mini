// A dependency-free stand-in for the navigation fields used by BBN.
#include <signalk_mini/signalk_client.hpp>
#include <chrono>
#include <optional>
#include <utility>

using namespace signalk_mini;
using namespace std::chrono;
enum class Quality { absent, lost, standard, degraded, differential, enhanced };
struct ChartState {
    std::optional<std::pair<double,double>> position;
    std::optional<double> speedOverGroundKnots, courseOverGroundTrue, headingTrue,
        headingMagnetic, magneticVariation, horizontalAccuracyMeters;
    Quality fix = Quality::absent;
    sys_time<microseconds> timestamp{};
    duration<double> sourceAge{};
};

ChartState chart_state(const NavigationSnapshot& frame) {
    using Q = Quantity;
    auto number = [&](Q q) -> std::optional<double> {
        if (!frame[q].valid) return {};
        return frame[q].value;
    };
    ChartState state;
    state.speedOverGroundKnots = number(Q::SpeedOverGroundKn);
    state.courseOverGroundTrue = number(Q::CourseTrueDeg);
    state.headingTrue = number(Q::HeadingTrueDeg);
    state.headingMagnetic = number(Q::HeadingMagneticDeg);
    state.magneticVariation = number(Q::MagneticVariationDeg);
    state.horizontalAccuracyMeters = number(Q::HorizontalAccuracyM);
    const auto& p = frame[Q::Position];
    if (p.valid) {
        state.position.emplace(p.value, p.longitude_deg);
        if (p.utc_us >= 0) state.timestamp = sys_time<microseconds>(microseconds(p.utc_us));
        state.sourceAge = microseconds(p.age_us(frame.now_us));
        // This example receives numeric GGA quality codes from Mini.
        switch (static_cast<int>(number(Q::FixQuality).value_or(-1))) {
        case 1: state.fix = Quality::standard; break;
        case 2: state.fix = Quality::differential; break;
        case 4: case 5: state.fix = Quality::enhanced; break;
        case 6: state.fix = Quality::degraded; break;
        }
    } else if (p.revision) state.fix = Quality::lost;
    return state;
}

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
