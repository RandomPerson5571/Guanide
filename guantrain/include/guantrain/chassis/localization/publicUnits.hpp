#pragma once

// Inch/degree boundary for wall geometry and distance sensor settings.
#include "guantrain/chassis/localization/distanceCorrection.hpp"
#include "guantrain/util/math.hpp"
#include <array>

namespace guantrain::state {
inline constexpr double lengthSI = guantrain::math::metersPerInch;
inline constexpr double angleSI = guantrain::math::pi / 180;

struct WallInches {
    double x1, y1, x2, y2;
    bool obstacle = false;
    Wall toSI() const { return {x1*lengthSI,y1*lengthSI,x2*lengthSI,y2*lengthSI,obstacle}; }
};
struct SensorMountInchesDegrees {
    double xIn = 0, yIn = 0, yawDeg = 0; // body-forward, body-left, CCW
    SensorMount toSI() const { return {xIn*lengthSI,yIn*lengthSI,yawDeg*angleSI}; }
};
// Centerline mounts in front, back, right, left order. Offsets are signed along each beam.
inline std::array<SensorMountInchesDegrees,4> cardinalSensorMounts(
    double frontIn, double backIn, double rightIn, double leftIn) {
    return {{{frontIn,0,0},{-backIn,0,180},{0,-rightIn,-90},{0,leftIn,90}}};
}
struct DistanceMeasurementConfigInches {
    int minConfidence = 20;
    double minIncidenceCos = 0.35;
    double wallEndpointMarginIn = 0.03/lengthSI;
    DistanceMeasurementConfig toSI() const {
        return {minConfidence, minIncidenceCos, wallEndpointMarginIn * lengthSI};
    }
};
struct DistanceResetConfigInches : DistanceMeasurementConfigInches {
    double minDistanceIn = 0.02/lengthSI, maxDistanceIn = 2/lengthSI;
    DistanceResetConfig toSI() const {
        return {DistanceMeasurementConfigInches::toSI(), minDistanceIn * lengthSI, maxDistanceIn * lengthSI};
    }
};
} // namespace guantrain::state
