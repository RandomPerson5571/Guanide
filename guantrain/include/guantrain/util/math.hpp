#pragma once

// Common unit conversions and small numerical helpers; these functions do not read hardware.

#include <cmath>

// Hardware-independent conventions shared by chassis, localization and setup.
namespace guantrain::math {
inline constexpr double pi = 3.14159265358979323846;
inline constexpr double metersPerInch = 0.0254;

// Explicit conversions keep robot-facing inches/degrees separate from SI math.
// These do not wrap angles or validate the supplied value.
constexpr double degreesToRadians(double degrees) { return degrees * pi / 180; }
constexpr double radiansToDegrees(double radians) { return radians * 180 / pi; }
constexpr double inchesToMeters(double inches) { return inches * metersPerInch; }
constexpr double metersToInches(double meters) { return meters / metersPerInch; }

// Preserve remainder's signed +/-pi boundary convention in every controller.
inline double wrapAngle(double radians) { return std::remainder(radians, 2 * pi); }

// sin(x)/x with its analytic limit.
inline double sinc(double radians) {
    if (std::abs(radians) < 1e-4) {
        const double squared = radians * radians;
        return 1 - squared / 6 + squared * squared / 120;
    }
    return std::sin(radians) / radians;
}

// Geometry must already be validated; gearing is wheel turns per motor turn.
// Result is wheel m/s for one motor RPM, including external gearing. Multiply
// by motor RPM to obtain speed, or divide wheel speed by it to obtain motor RPM.
constexpr double wheelSpeedPerRpm(double wheelDiameterM, double wheelTurnsPerMotorTurn) {
    return pi * wheelDiameterM * wheelTurnsPerMotorTurn / 60;
}
} // namespace guantrain::math
