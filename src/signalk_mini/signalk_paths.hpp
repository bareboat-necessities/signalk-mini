// Copyright (c) 2026 Mikhail Grushinskiy
// SPDX-License-Identifier: MIT

#pragma once

namespace signalk_mini::signalk_path {

inline constexpr char NavigationPosition[] = "navigation.position";
inline constexpr char NavigationSpeedOverGround[] = "navigation.speedOverGround";
inline constexpr char NavigationCourseOverGroundTrue[] = "navigation.courseOverGroundTrue";
inline constexpr char NavigationCourseOverGroundMagnetic[] = "navigation.courseOverGroundMagnetic";
inline constexpr char NavigationVerticalSpeed[] = "navigation.verticalSpeed";
inline constexpr char NavigationDateTime[] = "navigation.datetime";
inline constexpr char NavigationGnssMethodQuality[] = "navigation.gnss.methodQuality";
inline constexpr char NavigationGnssFixValid[] = "navigation.gnss.fixValid";
inline constexpr char NavigationGnssSatellites[] = "navigation.gnss.satellites";
inline constexpr char NavigationGnssHorizontalDilution[] = "navigation.gnss.horizontalDilution";
inline constexpr char NavigationGnssDifferentialReference[] = "navigation.gnss.differentialReference";
inline constexpr char NavigationGnssAntennaAltitude[] = "navigation.gnss.antennaAltitude";
inline constexpr char NavigationGnssGeoidalSeparation[] = "navigation.gnss.geoidalSeparation";
inline constexpr char NavigationGnssDifferentialAge[] = "navigation.gnss.differentialAge";
inline constexpr char NavigationGnssHorizontalAccuracy[] = "navigation.gnss.horizontalAccuracy";
inline constexpr char NavigationGnssVerticalAccuracy[] = "navigation.gnss.verticalAccuracy";
inline constexpr char NavigationGnssSpeedAccuracy[] = "navigation.gnss.speedAccuracy";
inline constexpr char NavigationGnssTrackAccuracy[] = "navigation.gnss.trackAccuracy";
inline constexpr char NavigationGnssTimeAccuracy[] = "navigation.gnss.timeAccuracy";
inline constexpr char NavigationGnssPositionDilution[] = "navigation.gnss.positionDilution";
inline constexpr char NavigationGnssVerticalDilution[] = "navigation.gnss.verticalDilution";
inline constexpr char NavigationGnssFixType[] = "navigation.gnss.fixType";
inline constexpr char NavigationGnssType[] = "navigation.gnss.type";
inline constexpr char NavigationGnssIntegrity[] = "navigation.gnss.integrity";
inline constexpr char NavigationGnssSatellitesInView[] = "navigation.gnss.satellitesInView";
inline constexpr char NavigationGnssSatellite0Prn[] = "navigation.gnss.satellite.0.prn";
inline constexpr char NavigationGnssSatellite0Elevation[] = "navigation.gnss.satellite.0.elevation";
inline constexpr char NavigationGnssSatellite0Azimuth[] = "navigation.gnss.satellite.0.azimuth";
inline constexpr char NavigationGnssSatellite0Snr[] = "navigation.gnss.satellite.0.snr";
inline constexpr char NavigationHeadingTrue[] = "navigation.headingTrue";
inline constexpr char NavigationHeadingMagnetic[] = "navigation.headingMagnetic";
inline constexpr char NavigationMagneticVariation[] = "navigation.magneticVariation";
inline constexpr char NavigationMagneticDeviation[] = "navigation.magneticDeviation";
inline constexpr char NavigationRateOfTurn[] = "navigation.rateOfTurn";
inline constexpr char EnvironmentWindAngleTrueWater[] = "environment.wind.angleTrueWater";
inline constexpr char NavigationAttitude[] = "navigation.attitude";
inline constexpr char NavigationSpeedThroughWater[] = "navigation.speedThroughWater";
inline constexpr char NavigationSpeedThroughWaterLongitudinal[] = "navigation.speedThroughWaterLongitudinal";
inline constexpr char NavigationSpeedThroughWaterTransverse[] = "navigation.speedThroughWaterTransverse";
inline constexpr char NavigationSpeedThroughWaterReferenceType[] = "navigation.speedThroughWaterReferenceType";
inline constexpr char NavigationSpeedOverGroundLongitudinal[] = "navigation.speedOverGroundLongitudinal";
inline constexpr char NavigationSpeedOverGroundTransverse[] = "navigation.speedOverGroundTransverse";
inline constexpr char NavigationSpeedParallelToWind[] = "navigation.speedParallelToWind";
inline constexpr char NavigationLeewayAngle[] = "navigation.leewayAngle";
inline constexpr char NavigationLog[] = "navigation.log";
inline constexpr char NavigationTripLog[] = "navigation.trip.log";
inline constexpr char NavigationRouteWaypointCount[] = "navigation.route.waypointCount";
inline constexpr char NavigationCourseGreatCircleCrossTrackError[] = "navigation.courseGreatCircle.crossTrackError";
inline constexpr char NavigationCourseGreatCircleBearingTrackTrue[] = "navigation.courseGreatCircle.bearingTrackTrue";
inline constexpr char NavigationCourseGreatCircleBearingTrue[] = "navigation.courseGreatCircle.bearingTrue";
inline constexpr char NavigationCourseGreatCircleBearingMagnetic[] = "navigation.courseGreatCircle.bearingMagnetic";
inline constexpr char NavigationCourseGreatCircleArrivalCircleEntered[] = "navigation.courseGreatCircle.arrivalCircleEntered";
inline constexpr char NavigationCourseGreatCirclePerpendicularPassed[] = "navigation.courseGreatCircle.perpendicularPassed";
inline constexpr char NavigationCourseGreatCircleNextPointId[] = "navigation.courseGreatCircle.nextPoint.id";
inline constexpr char NavigationCourseGreatCircleNextPointPositionLatitude[] = "navigation.courseGreatCircle.nextPoint.position.latitude";
inline constexpr char NavigationCourseGreatCircleNextPointPositionLongitude[] = "navigation.courseGreatCircle.nextPoint.position.longitude";
inline constexpr char NavigationCourseGreatCircleNextPointDistance[] = "navigation.courseGreatCircle.nextPoint.distance";
inline constexpr char NavigationCourseGreatCircleNextPointVelocityMadeGood[] = "navigation.courseGreatCircle.nextPoint.velocityMadeGood";
inline constexpr char NavigationCourseGreatCircleArrived[] = "navigation.courseGreatCircle.arrived";
inline constexpr char NavigationCourseGreatCircleTimeOfFix[] = "navigation.courseGreatCircle.timeOfFix";
inline constexpr char NavigationCourseGreatCircleOriginTime[] = "navigation.courseGreatCircle.origin.time";
inline constexpr char NavigationCourseGreatCircleOriginElapsedTime[] = "navigation.courseGreatCircle.origin.elapsedTime";
inline constexpr char NavigationCourseGreatCircleDestinationTime[] = "navigation.courseGreatCircle.destination.time";
inline constexpr char NavigationCourseGreatCircleTimeToGo[] = "navigation.courseGreatCircle.timeToGo";
inline constexpr char NavigationCourseGreatCirclePreviousPointId[] = "navigation.courseGreatCircle.previousPoint.id";
inline constexpr char NavigationCourseGreatCircleActiveRouteName[] = "navigation.courseGreatCircle.activeRoute.name";
inline constexpr char NavigationCourseGreatCircleArrivalCircleRadius[] = "navigation.courseGreatCircle.arrivalCircleRadius";
inline constexpr char NavigationAisOwnVessel[] = "navigation.ais.ownVessel";
inline constexpr char NavigationAisDataLinkStatus[] = "navigation.ais.dataLinkStatus";

inline constexpr char EnvironmentWindAngleApparent[] = "environment.wind.angleApparent";
inline constexpr char EnvironmentWindSpeedApparent[] = "environment.wind.speedApparent";
inline constexpr char EnvironmentWindDirectionTrue[] = "environment.wind.directionTrue";
inline constexpr char EnvironmentWindDirectionMagnetic[] = "environment.wind.directionMagnetic";
inline constexpr char EnvironmentWindSpeedTrue[] = "environment.wind.speedTrue";
inline constexpr char EnvironmentWindSpeedOverGround[] = "environment.wind.speedOverGround";
inline constexpr char EnvironmentWindSurfaceDirectionTrue[] = "environment.wind.surface.directionTrue";
inline constexpr char EnvironmentWindSurfaceDirectionMagnetic[] = "environment.wind.surface.directionMagnetic";
inline constexpr char EnvironmentWindSurfaceSpeed[] = "environment.wind.surface.speed";
inline constexpr char EnvironmentOutsidePressure[] = "environment.outside.pressure";
inline constexpr char EnvironmentOutsideTemperature[] = "environment.outside.temperature";
inline constexpr char EnvironmentOutsideRelativeHumidity[] = "environment.outside.relativeHumidity";
inline constexpr char EnvironmentOutsideAbsoluteHumidity[] = "environment.outside.absoluteHumidity";
inline constexpr char EnvironmentOutsideDewPointTemperature[] = "environment.outside.dewPointTemperature";
inline constexpr char EnvironmentOutsideApparentWindChill[] = "environment.outside.apparentWindChillTemperature";
inline constexpr char EnvironmentOutsideTheoreticalWindChill[] = "environment.outside.theoreticalWindChillTemperature";
inline constexpr char EnvironmentOutsideHeatIndex[] = "environment.outside.heatIndexTemperature";
inline constexpr char EnvironmentCurrent[] = "environment.current";
inline constexpr char EnvironmentWaterTemperature[] = "environment.water.temperature";
inline constexpr char EnvironmentDepthBelowTransducer[] = "environment.depth.belowTransducer";
inline constexpr char EnvironmentDepthBelowKeel[] = "environment.depth.belowKeel";
inline constexpr char EnvironmentDepthBelowSurface[] = "environment.depth.belowSurface";
inline constexpr char EnvironmentDepthSurfaceToTransducer[] = "environment.depth.surfaceToTransducer";
inline constexpr char EnvironmentDepthTransducerToKeel[] = "environment.depth.transducerToKeel";

inline constexpr char SteeringRudderAngle[] = "steering.rudderAngle";
inline constexpr char SteeringAutopilotState[] = "steering.autopilot.state";
inline constexpr char SteeringAutopilotHeadingMagnetic[] = "steering.autopilot.headingMagnetic";
inline constexpr char SteeringAutopilotTargetHeadingMagnetic[] = "steering.autopilot.target.headingMagnetic";
inline constexpr char SteeringAutopilotTargetHeadingTrue[] = "steering.autopilot.target.headingTrue";
inline constexpr char SteeringAutopilotTargetWindAngleApparent[] = "steering.autopilot.target.windAngleApparent";
inline constexpr char SteeringAutopilotWarnings[] = "steering.autopilot.warnings";

inline constexpr char PropulsionMainEngineInstance[] = "propulsion.main.engineInstance";
inline constexpr char PropulsionMainRevolutions[] = "propulsion.main.revolutions";
inline constexpr char PropulsionMainPitch[] = "propulsion.main.pitch";

inline constexpr char FishingTrawlHeadropeToFootrope[] = "fishing.trawl.headropeToFootrope";
inline constexpr char FishingTrawlHeadropeToBottom[] = "fishing.trawl.headropeToBottom";
inline constexpr char FishingTrawlDoorCenterlineOffset[] = "fishing.trawl.door.centerlineOffset";
inline constexpr char FishingTrawlDoorAlongCenterline[] = "fishing.trawl.door.alongCenterline";
inline constexpr char FishingTrawlCartesianCenterlineOffset[] = "fishing.trawl.cartesian.centerlineOffset";
inline constexpr char FishingTrawlCartesianAlongCenterline[] = "fishing.trawl.cartesian.alongCenterline";
inline constexpr char FishingTrawlDepthBelowSurface[] = "fishing.trawl.depthBelowSurface";
inline constexpr char FishingTrawlRelativeRange[] = "fishing.trawl.relative.range";
inline constexpr char FishingTrawlRelativeBearing[] = "fishing.trawl.relative.bearing";
inline constexpr char FishingTrawlTrueRange[] = "fishing.trawl.true.range";
inline constexpr char FishingTrawlTrueBearing[] = "fishing.trawl.true.bearing";

inline constexpr char NotificationsAisSafety[] = "notifications.ais.safety";
inline constexpr char NotificationsDsc[] = "notifications.dsc";
inline constexpr char NotificationsInmarsatSafetyNet[] = "notifications.inmarsat.safetynet";
inline constexpr char NotificationsNavtex[] = "notifications.navtex";
inline constexpr char NotificationsAlerts[] = "notifications.alerts";
inline constexpr char NotificationsMob[] = "notifications.mob";
inline constexpr char NotificationsMessageText[] = "notifications.message.text";
inline constexpr char NotificationsMessageEvent[] = "notifications.message.event";
inline constexpr char NotificationsMessageEventLog[] = "notifications.message.eventLog";

inline constexpr char CommunicationLegacy[] = "communication.legacy";
inline constexpr char CommunicationServerClock[] = "communication.server.clock";

} // namespace signalk_mini::signalk_path
