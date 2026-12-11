#pragma once

// Adapters that produce owned trajectories from offline exports or cubic Béziers.

#include "guantrain/chassis/trajectory.hpp"
#include "guantrain/chassis/controllers/feedforward.hpp"
#include <optional>
#include <utility>

namespace guantrain::motion {

// Providers materialize owned, controller-independent samples before following.
// Do generation during initialization; it may allocate and take substantial time.
class TrajectoryProvider {
public:
    virtual ~TrajectoryProvider() = default;
    // Returns a value owning its sample arrays; check valid() before execution.
    virtual Trajectory generate() const = 0;
};

// Stores an owned offline path; generate() returns a copy of that path.
class OfflineTrajectoryProvider final : public TrajectoryProvider {
public:
    // Accepts either Trajectory::fromLqr/fromPlanner or a generated trajectory().
    explicit OfflineTrajectoryProvider(Trajectory trajectory) : trajectory_(std::move(trajectory)) {}
    Trajectory generate() const override { return trajectory_; }
private:
    Trajectory trajectory_;
};

struct BezierVoltageLimits {
    WheelFeedforward left, right;
    double maxReferenceVolts = 9.0;
};

// Rest-to-rest, with signed wheel speeds and local voltage/acceleration limits.
// An absent voltage model applies the kinematic limits alone.
class BezierTrajectoryProvider final : public TrajectoryProvider {
public:
    BezierTrajectoryProvider(CubicBezierPath path, TrajectoryConstraints constraints,
                             double maxWheelAccelerationIps2,
                             std::optional<BezierVoltageLimits> voltage = std::nullopt)
        : path_(path), constraints_(constraints), maxWheelAccelerationIps2_(maxWheelAccelerationIps2),
          voltage_(voltage) {}
    Trajectory generate() const override;
private:
    CubicBezierPath path_;
    TrajectoryConstraints constraints_;
    double maxWheelAccelerationIps2_;
    std::optional<BezierVoltageLimits> voltage_;
};

} // namespace guantrain::motion
