#pragma once

// Coordinate-frame boundary between LemLib-facing robot commands and internal SI math.

#include "guantrain/chassis/motion.hpp"
#include "lemlib/pose.hpp"
#include "guantrain/util/math.hpp"

namespace guantrain::motion {
// Public robot poses follow LemLib: inches, clockwise from +y (degrees by default).
// Only controller references and localization use meters, CCW radians from +x.
// standardPos accepts/returns LemLib's CCW-from-+x heading; positions stay inches.
// Converts inches and the selected LemLib heading convention into SI Pose.
// The returned angle is not wrapped, preserving continuous rotations.
inline Pose fromLemLibPose(const lemlib::Pose& pose, bool radians = false,
                          bool standardPos = false) {
    const double theta = radians ? pose.theta : guantrain::math::degreesToRadians(pose.theta);
    return {guantrain::math::inchesToMeters(pose.x), guantrain::math::inchesToMeters(pose.y),
            standardPos ? theta : guantrain::math::pi / 2 - theta};
}
// Inverse conversion; radians changes only the output heading unit. Position
// remains inches, and standardPos selects the heading axis/direction convention.
inline lemlib::Pose toLemLibPose(const Pose& pose, bool radians = false,
                               bool standardPos = false) {
    const double theta = standardPos ? pose.theta : guantrain::math::pi / 2 - pose.theta;
    return {static_cast<float>(guantrain::math::metersToInches(pose.x)),
            static_cast<float>(guantrain::math::metersToInches(pose.y)),
            static_cast<float>(radians ? theta : guantrain::math::radiansToDegrees(theta))};
}
} // namespace guantrain::motion
