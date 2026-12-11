#pragma once

// Wall-map validation and adapters for explicit distance-based coordinate resets.
// Geometry uses world meters and CCW radians; sensor offsets are body-frame meters.
#include "guantrain/chassis/motion.hpp"
#include "guantrain/util/validation.hpp"

#include "guantrain/chassis/localization/wallReset.hpp"
#include <algorithm>
#include <cmath>
#include <optional>
#include <vector>

namespace guantrain::state {

// A finite segment, not an infinite line. Endpoint geometry is also used to
// reject incomplete or ambiguous rectangular boundary maps.
struct Wall {
    double x1, y1, x2, y2;
    bool obstacle = false; // Occludes a perimeter return and supplies no pose measurement.
    bool operator==(const Wall&) const = default;
};
struct SensorMount {
    double x = 0; // body forward, m
    double y = 0; // body left, m
    double yaw = 0; // CCW from body forward, rad
};
// Wall measurement settings. Margin is in meters and confidence is 0..63.
struct DistanceMeasurementConfig {
    int minConfidence = 20;
    double minIncidenceCos = 0.35;
    double wallEndpointMargin = 0.03;
};

inline bool validDistanceMeasurementConfig(const DistanceMeasurementConfig& config) {
    const double positive[] = {config.minIncidenceCos, config.wallEndpointMargin};
    return guantrain::allPositiveFinite(positive) &&
        config.minIncidenceCos < 1 &&
        config.minConfidence >= 0 && config.minConfidence <= 63;
}

struct DistanceResetConfig : DistanceMeasurementConfig {
    double minDistance = 0.02;
    double maxDistance = 2.0;
};

inline bool validDistanceResetConfig(const DistanceResetConfig& config) {
    return validDistanceMeasurementConfig(config) &&
        std::isfinite(config.minDistance) && config.minDistance > 0 &&
        std::isfinite(config.maxDistance) && config.minDistance < config.maxDistance;
}

// Axis-aligned extrema of the supplied wall endpoints in world coordinates.
struct WallBounds { double minX, maxX, minY, maxY; };

// Call only for maps with at least one perimeter segment.
inline WallBounds wallBounds(const std::vector<Wall>& walls) {
    const auto start = std::find_if(walls.begin(), walls.end(), [](const Wall& w) { return !w.obstacle; });
    double minX = start->x1, maxX = minX, minY = start->y1, maxY = minY;
    for (const auto& w : walls) {
        if (w.obstacle) continue;
        minX = std::min({minX, w.x1, w.x2}); maxX = std::max({maxX, w.x1, w.x2});
        minY = std::min({minY, w.y1, w.y2}); maxY = std::max({maxY, w.y1, w.y2});
    }
    return {minX, maxX, minY, maxY};
}

// Explicit resets infer field dimensions only from four complete boundary walls.
inline bool rectangularWallMap(const std::vector<Wall>& walls) {
    if (std::count_if(walls.begin(), walls.end(), [](const Wall& w) { return !w.obstacle; }) != 4) return false;
    for (const auto& w : walls)
        if (!std::isfinite(w.x1) || !std::isfinite(w.x2) ||
            !std::isfinite(w.y1) || !std::isfinite(w.y2)) return false;
    const auto b = wallBounds(walls);
    constexpr double eps = 1e-9;
    if (b.maxX - b.minX <= eps || b.maxY - b.minY <= eps) return false;
    unsigned sides = 0;
    for (const auto& w : walls) {
        if (w.obstacle) continue;
        unsigned side = 0;
        if (std::abs(w.x1-w.x2) < eps &&
            std::abs(std::min(w.y1,w.y2)-b.minY) < eps &&
            std::abs(std::max(w.y1,w.y2)-b.maxY) < eps) {
            if (std::abs(w.x1-b.minX) < eps) side = 1;
            else if (std::abs(w.x1-b.maxX) < eps) side = 2;
        } else if (std::abs(w.y1-w.y2) < eps &&
            std::abs(std::min(w.x1,w.x2)-b.minX) < eps &&
            std::abs(std::max(w.x1,w.x2)-b.maxX) < eps) {
            if (std::abs(w.y1-b.minY) < eps) side = 4;
            else if (std::abs(w.y1-b.maxY) < eps) side = 8;
        }
        if (!side || (sides & side)) return false;
        sides |= side;
    }
    return sides == 15;
}

// Adapt the existing corner-origin wall reset geometry to an arbitrary mapped
// origin and sensor yaw. The caller still validates finite hits/confidence.
// heading is robot world yaw; range is measured along the sensor beam.
// A successful result estimates only the coordinate perpendicular to the wall.
// clearRay is caller knowledge that no nearer obstacle produced the reading.
inline std::optional<wall_reset::CoordinateEstimate> distanceCoordinate(
    const std::vector<Wall>& walls, int wallIndex, double heading,
    SensorMount mount, double range, bool clearRay, double minProjection) {
    if (!rectangularWallMap(walls) || wallIndex < 0 || static_cast<std::size_t>(wallIndex) >= walls.size()) return std::nullopt;
    const auto [minX, maxX, minY, maxY] = wallBounds(walls);
    const auto& w = walls[wallIndex];
    if (w.obstacle) return std::nullopt;
    wall_reset::Wall side;
    constexpr double eps = 1e-9;
    if (std::abs(w.x1 - w.x2) < eps && std::abs(w.x1 - maxX) < eps) side = wall_reset::Wall::east;
    else if (std::abs(w.x1 - w.x2) < eps && std::abs(w.x1 - minX) < eps) side = wall_reset::Wall::west;
    else if (std::abs(w.y1 - w.y2) < eps && std::abs(w.y1 - maxY) < eps) side = wall_reset::Wall::north;
    else if (std::abs(w.y1 - w.y2) < eps && std::abs(w.y1 - minY) < eps) side = wall_reset::Wall::south;
    else return std::nullopt; // only rectangular boundary walls support explicit resets
    const double c = std::cos(mount.yaw), s = std::sin(mount.yaw);
    auto result = wall_reset::estimate({maxX - minX, maxY - minY}, heading + mount.yaw,
        {mount.x * c + mount.y * s, -mount.x * s + mount.y * c, wall_reset::Side::front},
        range, side, clearRay, minProjection);
    if (result) result->coordinate += result->axis == wall_reset::Axis::x ? minX : minY;
    return result;
}

std::optional<wall_reset::CoordinateEstimate> wallPositionFromRange(
    const std::vector<Wall>& walls, SensorMount mount, motion::Pose pose,
    double range, const DistanceMeasurementConfig& limits);

std::optional<motion::Pose> distanceResetPose(
    const std::vector<Wall>& walls, SensorMount mount, motion::Pose current,
    double range, int confidence, const DistanceResetConfig& limits,
    wall_reset::Axis axis, std::optional<wall_reset::Wall> requiredWall);
} // namespace guantrain::state
