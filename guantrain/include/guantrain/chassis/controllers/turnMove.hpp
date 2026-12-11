#pragma once

#include "guantrain/chassis/controllers/approachBrake.hpp"
#include <cstdint>
#include <limits>

namespace guantrain::motion {
// Angular reference and feedback use degrees, seconds, and volts.
struct TurnMoveConfig {
    double maxVelocityDegPerSecond = std::numeric_limits<double>::infinity();
    double maxAccelerationDegPerSecondSquared = std::numeric_limits<double>::infinity();
    double accelerationRampSeconds = 0.15;
    double maxIntegralVolts = 0.6;
    double positionToleranceDeg = 1;
    double settleSpeedDegPerSecond = 5;
    std::uint32_t settleTimeMs = 100;
    double maxBrakingDegPerSecondSquared = std::numeric_limits<double>::infinity(); // Zero selects the symmetric S-curve.
    double feedbackVoltageReserveFraction = 0.2;
    ApproachBrakeConfig approachBrake;
    bool useMotionProfile = true;
    double rateFilterSeconds = 0.03;
};
} // namespace guantrain::motion
