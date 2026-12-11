#include "guantrain/chassis/trajectory/trajectoryProvider.hpp"
#include <algorithm>
#include <array>
#include <cassert>
#include <cmath>
#include <limits>

using namespace guantrain::motion;
using guantrain::math::degreesToRadians;
constexpr double eps = 1e-7;
constexpr double wheelAcceleration = 85;

std::array<double, 2> wheels(const TrajectorySample& sample, double trackWidth) {
    const double turn = degreesToRadians(sample.velocity.omega) * trackWidth / 2;
    return {sample.velocity.v - turn, sample.velocity.v + turn};
}

void checkTiming(const Trajectory& trajectory, const BezierVoltageLimits& voltage) {
    assert(trajectory.valid());
    assert(trajectory.samples.front().velocity.v == 0);
    assert(trajectory.samples.front().velocity.omega == 0);
    assert(trajectory.samples.back().velocity.v == 0);
    assert(trajectory.samples.back().velocity.omega == 0);
    const auto& c = trajectory.constraints;
    const std::array models{voltage.left, voltage.right};
    for (std::size_t i = 1; i < trajectory.samples.size(); ++i) {
        const auto& a = trajectory.samples[i - 1];
        const auto& b = trajectory.samples[i];
        const double dt = b.time_s - a.time_s;
        const double acceleration = (std::abs(b.velocity.v) - std::abs(a.velocity.v)) / dt;
        assert(acceleration <= c.maxAcceleration + eps && acceleration >= -c.maxDeceleration - eps);
        assert(std::abs(b.velocity.omega - a.velocity.omega) / dt <= c.maxAngularAcceleration + eps);
        const auto previous = wheels(a, c.trackWidth);
        const auto current = wheels(b, c.trackWidth);
        for (std::size_t side = 0; side < models.size(); ++side) {
            const double peak = std::max(std::abs(previous[side]), std::abs(current[side]));
            const double rate = std::abs(current[side] - previous[side]) / dt;
            const auto& model = models[side];
            assert(rate <= wheelAcceleration + eps);
            assert(model.kS + model.kV * peak + model.kA * rate <= voltage.maxReferenceVolts + eps);
        }
    }
}

int main() {
    TrajectoryConstraints c;
    c.trackWidth = 12.16;
    c.maxVelocity = c.maxWheelVelocity = 55;
    c.maxAcceleration = 65;
    c.maxDeceleration = 50;
    c.maxAngularAcceleration = 250;
    const BezierVoltageLimits voltage{{0.8, 0.22, 0.08}, {1.2, 0.28, 0.09}, 9.0};
    const CubicBezierPath bend{{0, 0}, {10, 0}, {14, 9}, {14, 24}};
    const auto timed = BezierTrajectoryProvider(bend, c, wheelAcceleration, voltage).generate();
    checkTiming(timed, voltage);
    assert(timed.samples.front().pose.x == bend.start.xIn);
    assert(timed.samples.front().pose.y == bend.start.yIn);
    assert(timed.samples.front().pose.theta == 0);
    assert(timed.samples.back().pose.x == bend.end.xIn);
    assert(timed.samples.back().pose.y == bend.end.yIn);
    assert(std::abs(timed.samples.back().pose.theta - 90) < eps);
    // De Casteljau must pass through the cubic's midpoint, not through its handles.
    const double middleX = (bend.start.xIn + 3 * (bend.control1.xIn + bend.control2.xIn) + bend.end.xIn) / 8;
    const double middleY = (bend.start.yIn + 3 * (bend.control1.yIn + bend.control2.yIn) + bend.end.yIn) / 8;
    assert(std::any_of(timed.samples.begin(), timed.samples.end(), [&](const auto& sample) {
        return std::hypot(sample.pose.x - middleX, sample.pose.y - middleY) < eps;
    }));
    const auto unrestricted = BezierTrajectoryProvider(bend, c, wheelAcceleration).generate();
    assert(unrestricted.valid() && unrestricted.samples.back().time_s < timed.samples.back().time_s);

    CubicBezierPath tight{{0, 0}, {20, 0}, {22, 0}, {22, 2}};
    const auto local = BezierTrajectoryProvider(tight, c, wheelAcceleration, voltage).generate();
    checkTiming(local, voltage);
    double approachSpeed = 0, bendSpeed = 0;
    bool insideWheelReversed = false;
    for (const auto& sample : local.samples) {
        if (sample.pose.x < 14) approachSpeed = std::max(approachSpeed, sample.velocity.v);
        if (sample.pose.y > 1.5) bendSpeed = std::max(bendSpeed, sample.velocity.v);
        insideWheelReversed |= wheels(sample, c.trackWidth)[0] < -eps;
    }
    assert(bendSpeed > 0 && approachSpeed > 2 * bendSpeed && insideWheelReversed);

    tight.reversed = true;
    const auto reverse = BezierTrajectoryProvider(tight, c, wheelAcceleration, voltage).generate();
    checkTiming(reverse, voltage);
    assert(reverse.samples.front().pose.theta == 180);
    for (const auto& sample : reverse.samples) assert(sample.velocity.v <= 0);
    assert(reverse.samples[1].velocity.v < 0 && reverse.samples[1].velocity.omega > 0);

    const CubicBezierPath wrap{{0, 0}, {-5, 0.5}, {-10, 0.5}, {-15, 0}};
    const auto westward = BezierTrajectoryProvider(wrap, c, wheelAcceleration, voltage).generate();
    checkTiming(westward, voltage);
    assert(westward.samples.front().pose.theta < 180 && westward.samples.back().pose.theta > 180);

    const CubicBezierPath cusp{{0, 0}, {10, 0}, {-10, 0}, {0, 0}};
    const CubicBezierPath stationary{{0, 0}, {0, 0}, {10, 0}, {15, 0}};
    const CubicBezierPath nonfinite{{0, 0}, {1, 0}, {3, 0}, {std::numeric_limits<double>::infinity(), 0}};
    for (const auto& path : {cusp, stationary, nonfinite}) {
        assert(!BezierTrajectoryProvider(path, c, wheelAcceleration, voltage).generate().valid());
    }
    auto invalidVoltage = voltage;
    invalidVoltage.maxReferenceVolts = voltage.right.kS;
    assert(!BezierTrajectoryProvider(bend, c, wheelAcceleration, invalidVoltage).generate().valid());
}
