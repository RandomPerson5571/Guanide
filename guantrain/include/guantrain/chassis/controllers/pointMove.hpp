#pragma once

#include "guantrain/chassis/controllers/motionProfile.hpp"
#include <cstdint>

namespace guantrain::motion {
// Position in inches; heading clockwise in radians from field +Y.
struct PointObservation { double x, y, theta; };

struct PointMoveState {
    double previousHeading, previousProgress = 0, profileTime = 0;
    bool aligned = false;
    double measuredVelocity = 0;
    EndpointSettle settling{};
    double distanceIntegralVolts = 0, headingIntegralVolts = 0;
    double measuredHeadingRate = 0;
};

struct PointMoveStep {
    PointMoveState state;
    ProfileReference reference;
    double progress, remaining, headingError, leftCommand, rightCommand;
    bool complete;
    double driveFeedforwardVolts = 0;
    double distanceFeedbackVolts = 0;
};

struct PointMovePlan {
    double startX, startY, x, y, length, ux, uy, bearing, cap, trackWidthIn;
    bool forwards;
    double minDriveVolts, earlyExitRange;
    std::optional<MotionProfile> profile;
    PointMoveConfig tuning;
    WheelFeedforward left, right;
    VoltagePidGains lateralPid, angularPid;

    PointMoveStep step(PointMoveState state, PointObservation pose, std::uint32_t elapsedMs) const;
};
} // namespace guantrain::motion
