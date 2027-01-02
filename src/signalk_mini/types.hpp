// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

#include <stdint.h>

namespace signalk_mini {

using SourceId = uint8_t;
// The connector remains the public source. A nonzero peer identifies one
// session, datagram sender or device on that connector.
struct ReceiverId {
    SourceId source;
    uint64_t peer;
    constexpr ReceiverId(SourceId id = 0, uint64_t key = 0) : source(id), peer(key) {}
    constexpr bool operator==(ReceiverId other) const { return source == other.source && peer == other.peer; }
    constexpr bool operator!=(ReceiverId other) const { return !(*this == other); }
};

static constexpr SourceId FirstConnectorSourceId = 10;
static constexpr uint8_t MaxConnectorSourceCount = 245;

enum class ModelField : uint16_t {
    None = 0,
    GnssFixLatDeg,
    GnssFixLonDeg,
    GnssSpeedKn,
    GnssTrackDeg,
    GnssVerticalSpeedMs,
    GnssTimestampS,
    GnssDateDay,
    GnssDateMonth,
    GnssDateYear,
    GnssFixQuality,
    GnssFixType,
    GnssFixValid,
    GnssSatellitesUsed,
    GnssHdop,
    GnssDgpsStationId,
    GnssDeclinationDeg,
    GnssFixAltitudeMslM,
    GnssFixAltitudeM = GnssFixAltitudeMslM,
    GnssFixAltitudeHaeM,
    GnssGeoidalSeparationM,
    GnssDgpsAgeS,
    GnssFixAccuracyHorizontalM,
    GnssFixAccuracyVerticalM,
    GnssFixAccuracySpeedMs,
    GnssFixAccuracyTrackDeg,
    GnssFixAccuracyTimeS,
    GnssFixAccuracyPdop,
    GnssFixAccuracyVdop,
    GnssDopActiveFixMode,
    GnssDopActivePdop,
    GnssDopActiveVdop,
    GnssSatellitesInView,
    GnssSatellitePrn0,
    GnssSatelliteElevationDeg0,
    GnssSatelliteAzimuthDeg0,
    GnssSatelliteSnrDb0,

    ImuHeadingTrueDeg,
    ImuHeadingMagneticDeg,
    ImuMagneticVariationDeg,
    ImuMagneticDeviationDeg,
    ImuPitchDeg,
    ImuRollDeg,

    WindApparentDirectionDeg,
    WindApparentSpeedKn,
    WindTrueDirectionDeg,
    WindTrueDirectionMagneticDeg,
    WindTrueSpeedKn,
    WindTrueSpeedMs,
    WindSurfaceDirectionDeg,
    WindSurfaceDirectionMagneticDeg,
    WindSurfaceSpeedKn,
    WindSurfaceSpeedMs,

    EnvBarometricPressureBar,
    EnvBarometricPressureInHg,
    EnvAirTemperatureC,
    EnvRelativeHumidityPercent,
    EnvAbsoluteHumidityPercent,
    EnvDewPointC,

    SeaSpeedKn,
    SeaLongitudinalWaterSpeedKn,
    SeaTransverseWaterSpeedKn,
    SeaLongitudinalGroundSpeedKn,
    SeaTransverseGroundSpeedKn,
    SeaSpeedParallelToWindKn,
    SeaSpeedParallelToWindMs,
    SeaLeewayDeg,
    SeaCurrentSpeedKn,
    SeaCurrentDirectionDeg,
    SeaCurrentDirectionMagneticDeg,
    SeaTemperatureC,
    SeaDepthM,
    SeaDepthBelowKeelM,
    SeaDepthBelowSurfaceM,
    SeaDepthOffsetM,

    SteeringRudderAngleDeg,

    PropulsionRevolutionsNumber,
    PropulsionRevolutionsSpeedRpm,
    PropulsionRevolutionsPitchPercent,

    AutopilotMode,
    AutopilotEnabled,
    AutopilotHeadingDeg,
    AutopilotHeadingCommandDeg,
    AutopilotWarnings,

    RouteActiveWaypointCount,
    RouteLogTotalDistanceNmi,
    RouteLogTripDistanceNmi,
    RouteHeadingSteeringCommandTrueDeg,
    RouteHeadingSteeringCommandMagneticDeg,
    RouteApbXteNmi,
    RouteApbOriginToDestinationBearingDeg,
    RouteApbPresentToDestinationBearingDeg,
    RouteApbHeadingToSteerDeg,
    RouteApbArrivalCircleEntered,
    RouteApbPerpendicularPassed,
    RouteApbDestinationId,
    RouteRmbXteNmi,
    RouteRmbDestinationLatDeg,
    RouteRmbDestinationLonDeg,
    RouteRmbRangeNmi,
    RouteRmbBearingDeg,
    RouteRmbClosingVelocityKn,
    RouteRmbArrived,
    RouteRmbDestinationId,
    RouteWaypointUtcTimeS,
    RouteWaypointOriginUtcTimeS,
    RouteWaypointOriginElapsedTimeS,
    RouteWaypointDestinationUtcTimeS,
    RouteWaypointDestinationTimeRemainingS,
    RouteWaypointLatDeg,
    RouteWaypointLonDeg,
    RouteWaypointBearingTrueDeg,
    RouteWaypointBearingMagneticDeg,
    RouteWaypointDistanceNmi,
    RouteWaypointToId,
    RouteWaypointFromId,
    RouteWaypointArrivalCircleEntered,
    RouteWaypointPerpendicularPassed,
    RouteWaypointArrivalRadiusNmi,
    RouteWaypointArrivalId,

    TrawlHeadropeToFootropeM,
    TrawlHeadropeToBottomM,
    TrawlDoorCenterlineOffsetM,
    TrawlDoorAlongCenterlineM,
    TrawlCartesianCenterlineOffsetM,
    TrawlCartesianAlongCenterlineM,
    TrawlDepthBelowSurfaceM,
    TrawlRelativeRangeM,
    TrawlRelativeBearingDeg,
    TrawlTrueRangeM,
    TrawlTrueBearingDeg,

    AisTargetsObject,
    AisOwnVesselObject,
    AisSafetyObject,
    AisDataLinkStatusObject,
    DscStructuredNotification,
    InmarsatSafetyNetStructuredNotification,
    NavtexStructuredNotification,
    AlertStructuredNotification,
    MobStructuredNotification,
    LegacyCommObject,

    CommServerClockS,

    NotificationText,
    NotificationEvent,
    NotificationEventLog,

    WindTrueAngleDeg,
    ImuRateOfTurnDegS,

    GnssTrackMagneticDeg,
    GnssSystemType,
    GnssIntegrityState,
    ImuYawDeg,
    SeaWaterSpeedReference,
    SeaTransducerToKeelM,
    EnvApparentWindChillC,
    EnvTheoreticalWindChillC,
    EnvHeatIndexC,
    WindSpeedOverGroundKn,
    AutopilotWindAngleCommandDeg,
    RouteActiveName,

    // Tables of numbered devices. Report them with ModelStore::mark_instance();
    // instance_schema.hpp relies on this block staying together.
    PropulsionEngines,
    ElectricalBatteries,
    ElectricalChargers,
    ElectricalInverters,
    ElectricalConverters,
    ElectricalAcBuses,
    ElectricalDcSources,
    ElectricalSwitchBanks,
    Tanks,
    EnvironmentZones,
    DeviceAlerts,
    Count,
};

} // namespace signalk_mini
