#include "guantrain/chassis/guanTrain.hpp"
#include "../drivetrain/internal.hpp"
#include "guantrain/util/math.hpp"

#include "lemlib/chassis/odom.hpp"

namespace guantrain {

using guantrain::detail::Lock;

GuanTrain::OdometrySnapshot GuanTrain::odometrySnapshot() {
    Lock lock(localizationMutex_);
    const auto pose = motion::fromLemLibPose(lemLib_.getPose(true, true), true, true);
    const auto speed = lemlib::getLocalSpeed(true);
    // LemLib reports local +y forward, +x left, and clockwise yaw.
    return {pose, guantrain::math::inchesToMeters(speed.y), guantrain::math::inchesToMeters(speed.x),
            -speed.theta, pros::millis()};
}

lemlib::Pose GuanTrain::getPose(bool radians, bool standardPos) {
    Lock lock(localizationMutex_);
    return lemLib_.getPose(radians, standardPos);
}

bool GuanTrain::setPose(float x, float y, float theta, bool radians) {
    // A coordinate reset preempts motion before changing the localization frame.
    Lock control(controlMutex_);
    stopLocked();
    Lock localization(localizationMutex_);
    lemLib_.setPose(x, y, theta, radians);
    return true;
}

bool GuanTrain::setPose(lemlib::Pose pose, bool radians) {
    return setPose(pose.x, pose.y, pose.theta, radians);
}

void GuanTrain::resetLocalPosition() {
    const auto pose = getPose(true);
    setPose(0, 0, pose.theta, true);
}

} // namespace guantrain
