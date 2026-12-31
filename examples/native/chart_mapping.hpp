#pragma once
#include <signalk_mini/navigation.hpp>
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

inline ChartState chart_state(const NavigationSnapshot& frame) {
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
        // Fresh numeric quality takes precedence over an active RMC.
        // A position from an unknown source alone says nothing about quality.
        switch (static_cast<int>(number(Q::FixQuality).value_or(-1))) {
        case -1: if (p.active_rmc) state.fix = Quality::standard; break;
        case 0: state.position.reset(); state.fix = Quality::lost; break;
        case 1: state.fix = Quality::standard; break;
        case 2: state.fix = Quality::differential; break;
        case 4: case 5: state.fix = Quality::enhanced; break;
        case 6: state.fix = Quality::degraded; break;
        }
    } else if (p.revision) state.fix = Quality::lost;
    return state;
}
