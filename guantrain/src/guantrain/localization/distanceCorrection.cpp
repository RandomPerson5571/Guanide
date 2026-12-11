// This Source Code Form is subject to the terms of the Mozilla Public
// License, v. 2.0. If a copy of the MPL was not distributed with this
// file, You can obtain one at https://mozilla.org/MPL/2.0/.
#include "guantrain/chassis/localization/distanceCorrection.hpp"
#include <cmath>
#include <optional>

namespace guantrain::state {
namespace {
struct Hit { double range; std::size_t wall; double along; double incidence; double length; };
enum class RaySegments { all, perimeter };
double cross(double ax, double ay, double bx, double by) { return ax * by - ay * bx; }

// Same x/y field plane as LemLib; only length and heading units differ.
// Select the nearest finite intersection BEFORE rejecting corners/grazing rays:
// a bad nearer wall must never let a farther wall masquerade as the return.
std::optional<Hit> expectedRange(const std::vector<Wall>& walls, SensorMount mount,
                                motion::Pose pose, const DistanceMeasurementConfig& config,
                                RaySegments segments = RaySegments::all) {
    const double c = std::cos(pose.theta), s = std::sin(pose.theta);
    const double ox = pose.x + c * mount.x - s * mount.y;
    const double oy = pose.y + s * mount.x + c * mount.y;
    const double dx = std::cos(pose.theta + mount.yaw);
    const double dy = std::sin(pose.theta + mount.yaw);
    std::optional<Hit> nearest;
    for (std::size_t i = 0; i < walls.size(); ++i) {
        const auto& w = walls[i];
        if (w.obstacle && segments == RaySegments::perimeter) continue;
        const double sx = w.x2 - w.x1, sy = w.y2 - w.y1;
        const double length = std::hypot(sx, sy), denominator = cross(dx, dy, sx, sy);
        if (!std::isfinite(length) || length < 1e-6 || std::abs(denominator) < 1e-10) continue;
        const double range = cross(w.x1 - ox, w.y1 - oy, sx, sy) / denominator;
        const double along = cross(w.x1 - ox, w.y1 - oy, dx, dy) / denominator;
        if (!std::isfinite(range) || range <= 0 || !std::isfinite(along) || along < 0 || along > 1) continue;
        if (!nearest || range < nearest->range || (range == nearest->range && w.obstacle))
            nearest = Hit{range, i, along, std::abs(denominator) / length, length};
    }
    if (!nearest || walls[nearest->wall].obstacle ||
        nearest->incidence < config.minIncidenceCos ||
        nearest->along * nearest->length < config.wallEndpointMargin ||
        (1 - nearest->along) * nearest->length < config.wallEndpointMargin) return std::nullopt;
    return nearest;
}
} // namespace

std::optional<wall_reset::CoordinateEstimate> wallPositionFromRange(
        const std::vector<Wall>& walls, SensorMount mount, motion::Pose pose,
        double range, const DistanceMeasurementConfig& limits) {
    if (!motion::isFinite(pose) || !std::isfinite(range) || range <= 0) return std::nullopt;
    const auto hit = expectedRange(walls, mount, pose, limits);
    if (!hit) return std::nullopt;
    return distanceCoordinate(walls, hit->wall, pose.theta, mount, range, true, limits.minIncidenceCos);
}

std::optional<motion::Pose> distanceResetPose(
        const std::vector<Wall>& walls, SensorMount mount, motion::Pose current,
        double range, int confidence, const DistanceResetConfig& limits,
        wall_reset::Axis axis, std::optional<wall_reset::Wall> requiredWall) {
    using wall_reset::Axis;
    using WallSide = wall_reset::Wall;
    if (!std::isfinite(range) || range < limits.minDistance || range > limits.maxDistance ||
        (range > 0.2 && (confidence <= 0 || confidence < limits.minConfidence || confidence > 63)) ||
        (axis != Axis::x && axis != Axis::y) || !rectangularWallMap(walls) ||
        !motion::isFinite(current)) {
        return std::nullopt;
    }

    const double heading = current.theta;
    const double c = std::cos(heading), s = std::sin(heading);
    const double beamX = std::cos(heading + mount.yaw), beamY = std::sin(heading + mount.yaw);
    const double offsetX = c * mount.x - s * mount.y, offsetY = s * mount.x + c * mount.y;
    const bool xAxis = axis == Axis::x;
    const double projection = xAxis ? beamX : beamY;
    if (std::abs(projection) < limits.minIncidenceCos) return std::nullopt;
    const bool positive = projection > 0;
    const auto side = xAxis ? (positive ? WallSide::east : WallSide::west)
                            : (positive ? WallSide::north : WallSide::south);
    if (requiredWall && side != *requiredWall) return std::nullopt;

    const auto bounds = wallBounds(walls);
    const double low = xAxis ? bounds.minX : bounds.minY;
    const double high = xAxis ? bounds.maxX : bounds.maxY;
    const double wallCoordinate = positive ? high : low;
    auto corrected = current;
    auto& coordinate = xAxis ? corrected.x : corrected.y;
    coordinate = wallCoordinate - (xAxis ? offsetX : offsetY) - range * projection;
    if (coordinate < low || coordinate > high) return std::nullopt;

    // Validate the finite perimeter hit from the corrected pose. The caller
    // confirms that the return is unobstructed.
    const auto hit = expectedRange(walls, mount, corrected, limits, RaySegments::perimeter);
    if (!hit) return std::nullopt;
    const auto& wall = walls[hit->wall];
    if (std::abs((xAxis ? wall.x1 : wall.y1) - wallCoordinate) > 1e-9 ||
        std::abs((xAxis ? wall.x2 : wall.y2) - wallCoordinate) > 1e-9) {
        return std::nullopt;
    }

    return corrected;
}
} // namespace guantrain::state
