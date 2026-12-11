#include "guantrain/chassis/guanTrain.hpp"
#include "../drivetrain/internal.hpp"

#include "pros/error.h"
#include <algorithm>
#include <cmath>

namespace guantrain {

using namespace guantrain::detail;

bool GuanTrain::setWallsSI(const std::vector<state::Wall>& walls) {
    Lock lock(localizationMutex_);
    if (walls.size() > 64) {
        return false;
    }
    for (const auto& wall : walls) {
        if (!std::isfinite(wall.x1) || !std::isfinite(wall.y1) || !std::isfinite(wall.x2) ||
            !std::isfinite(wall.y2) || std::hypot(wall.x2 - wall.x1, wall.y2 - wall.y1) < 1e-6) {
            return false;
        }
    }
    walls_ = walls;
    return true;
}

bool GuanTrain::addDistanceSensorSI(pros::Distance& sensor, state::SensorMount mount) {
    Lock lock(localizationMutex_);
    if (!std::isfinite(mount.x) || !std::isfinite(mount.y) || !std::isfinite(mount.yaw)) {
        return false;
    }
    for (const auto& binding : distances_) {
        if (binding.sensor->get_port() == sensor.get_port()) {
            return false;
        }
    }
    distances_.push_back({&sensor, mount});
    return true;
}

std::vector<GuanTrain::DistanceDisplayReading> GuanTrain::distanceReadings(
        motion::Pose pose, bool poseReady) {
    Lock lock(localizationMutex_);
    std::vector<DistanceDisplayReading> readings;
    readings.reserve(distances_.size());
    const auto& limits = config_.distanceDisplay;
    for (const auto& binding : distances_) {
        const auto mm = binding.sensor->get();
        DistanceDisplayReading row{binding.sensor->get_port(), NAN, std::nullopt};
        if (mm > 0 && mm != PROS_ERR && mm != 9999) {
            row.rangeMeters = mm * 0.001;
            const int confidence = binding.sensor->get_confidence();
            if (poseReady && (mm <= 200 || (confidence >= limits.minConfidence && confidence <= 63)))
                row.position = state::wallPositionFromRange(walls_, binding.mount, pose, row.rangeMeters, limits);
        }
        readings.push_back(row);
    }
    return readings;
}

bool GuanTrain::resetFromDistance(std::uint8_t port, state::wall_reset::Axis axis, bool clearRay) {
    return resetFromDistance(port, axis, std::nullopt, clearRay);
}

bool GuanTrain::resetFromDistance(std::uint8_t port, state::wall_reset::Wall wall, bool clearRay) {
    using namespace guantrain::state::wall_reset;
    switch (wall) {
    case Wall::east:
    case Wall::west:
        return resetFromDistance(port, Axis::x, wall, clearRay);
    case Wall::north:
    case Wall::south:
        return resetFromDistance(port, Axis::y, wall, clearRay);
    }
    return false;
}

bool GuanTrain::resetFromDistance(std::uint8_t port, state::wall_reset::Axis axis,
                                  std::optional<state::wall_reset::Wall> wall, bool clearRay) {
    if (!clearRay) {
        return false;
    }
    Lock control(controlMutex_);
    // Stop the robot before applying the confirmed wall coordinate.
    stopLocked();
    Lock localization(localizationMutex_);
    if (!localizationReady_.load() || walls_.empty()) {
        return false;
    }
    const auto binding = std::find_if(distances_.begin(), distances_.end(), [port](const auto& candidate) {
        return candidate.sensor->get_port() == port;
    });
    if (binding == distances_.end()) {
        return false;
    }
    const auto mm = binding->sensor->get();
    if (mm <= 0 || mm == 9999 || mm == PROS_ERR) {
        return false;
    }
    const int confidence = mm > 200 ? binding->sensor->get_confidence() : -1;
    const auto pose = motion::fromLemLibPose(lemLib_.getPose(true, true), true, true);
    const auto correction = state::distanceResetPose(walls_, binding->mount, pose,
        mm * 0.001, confidence, config_.distanceReset, axis, wall);
    if (!correction) {
        return false;
    }
    const auto corrected = motion::toLemLibPose(*correction, true);
    lemLib_.setPose(corrected.x, corrected.y, corrected.theta, true);
    return true;
}

} // namespace guantrain
