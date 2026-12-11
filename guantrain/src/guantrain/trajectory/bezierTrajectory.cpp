#include "guantrain/chassis/trajectory/trajectoryProvider.hpp"
#include "guantrain/util/validation.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace guantrain::motion {
namespace {
using Bezier = std::array<BezierPoint, 4>;

constexpr double maxStepIn = 0.75;
constexpr double minStepIn = 1e-6;
constexpr double tangentSlope = 0.0874886635; // tan(5 degrees)
constexpr unsigned maxSubdivisionDepth = 14;
constexpr std::size_t maxNodes = 1024;

struct Node {
    BezierPoint point;
    double heading;
    double curvature; // radians per inch along the curve, independent of drive direction
    double step; // chord distance from the previous node
    double speed = 0;
};

BezierPoint operator-(BezierPoint a, BezierPoint b) { return {a.xIn - b.xIn, a.yIn - b.yIn}; }
BezierPoint midpoint(BezierPoint a, BezierPoint b) { return {a.xIn / 2 + b.xIn / 2, a.yIn / 2 + b.yIn / 2}; }
double dot(BezierPoint a, BezierPoint b) { return a.xIn * b.xIn + a.yIn * b.yIn; }
double cross(BezierPoint a, BezierPoint b) { return a.xIn * b.yIn - a.yIn * b.xIn; }
double length(BezierPoint a) { return std::hypot(a.xIn, a.yIn); }

Node makeNode(BezierPoint point, BezierPoint tangent, BezierPoint adjacentEdge, bool start, double step) {
    const double norm = length(tangent);
    const double signedArea = start ? cross(tangent, adjacentEdge) : cross(adjacentEdge, tangent);
    // The endpoint derivatives of a cubic are 3e and 6 times the change in edge.
    const double curvature = (2.0 / 3.0) * signedArea / (norm * norm * norm);
    return {point, std::atan2(tangent.yIn, tangent.xIn), curvature, step};
}

bool appendNodes(const Bezier& curve, unsigned depth, std::vector<Node>& nodes) {
    const auto chord = curve[3] - curve[0];
    const double step = length(chord);
    const std::array edges{curve[1] - curve[0], curve[2] - curve[1], curve[3] - curve[2]};
    const auto pointsForward = [&](BezierPoint edge) {
        const double projection = dot(chord, edge);
        return projection > 0 && std::abs(cross(chord, edge)) <= tangentSlope * projection;
    };
    // The derivative is a convex combination of the edges. This acceptance
    // test bounds the tangent's deviation from the chord and excludes cusps.
    if (depth > 0 && step >= minStepIn && step <= maxStepIn &&
        std::all_of(edges.begin(), edges.end(), pointsForward)) {
        if (nodes.size() >= maxNodes) return false;
        auto node = makeNode(curve[3], edges[2], edges[1], false, step);
        if (!std::isfinite(node.curvature)) return false;
        node.heading = nodes.back().heading + wrapAngle(node.heading - nodes.back().heading);
        nodes.push_back(node);
        return true;
    }
    if (depth >= maxSubdivisionDepth) return false;

    const auto a = midpoint(curve[0], curve[1]);
    const auto b = midpoint(curve[1], curve[2]);
    const auto c = midpoint(curve[2], curve[3]);
    const auto d = midpoint(a, b);
    const auto e = midpoint(b, c);
    const auto middle = midpoint(d, e);
    return appendNodes({curve[0], a, d, middle}, depth + 1, nodes) &&
           appendNodes({middle, e, c, curve[3]}, depth + 1, nodes);
}

struct RateLimit {
    double ratio;
    double ratioChangePerIn;
    double maxAcceleration;
    WheelFeedforward model{};
    double voltageAfterStatic = std::numeric_limits<double>::infinity();

    bool fits(double speed, double pathAcceleration) const {
        // For rate = ratio(s) * speed, differentiate both factors. The
        // absolute bound also covers a wheel crossing zero in the interval.
        const double acceleration = ratio * pathAcceleration + ratioChangePerIn * speed * speed;
        return acceleration <= maxAcceleration &&
               model.kV * ratio * speed + model.kA * acceleration <= voltageAfterStatic;
    }
};

struct TimingLimits {
    const TrajectoryConstraints& constraints;
    double maxWheelAcceleration;
    double direction;
    const std::optional<BezierVoltageLimits>& voltage;
};

template <class Fits>
double largestFeasibleSpeed(double lower, double upper, const Fits& fits) {
    if (fits(upper)) return upper;
    for (int iteration = 0; iteration < 18; ++iteration) {
        const double speed = (lower + upper) / 2;
        if (fits(speed)) lower = speed;
        else upper = speed;
    }
    return lower;
}

struct Interval {
    double step;
    double maxSpeed;
    std::array<RateLimit, 3> rates;

    bool fits(double speed, double acceleration) const {
        return std::all_of(rates.begin(), rates.end(),
            [&](const auto& rate) { return rate.fits(speed, acceleration); });
    }
};

Interval makeInterval(const Node& a, const Node& b, const TimingLimits& limits) {
    const auto& c = limits.constraints;
    const double k = std::max(std::abs(a.curvature), std::abs(b.curvature));
    const double dkds = std::abs(b.curvature - a.curvature) / b.step;
    const double halfTrack = c.trackWidth / 2;
    const auto wheelRatio = [&](double offset) {
        return std::max(std::abs(limits.direction + offset * a.curvature),
                        std::abs(limits.direction + offset * b.curvature));
    };
    const double leftRatio = wheelRatio(-halfTrack), rightRatio = wheelRatio(halfTrack);
    Interval interval{b.step, std::min(c.maxVelocity, c.maxWheelVelocity / std::max(leftRatio, rightRatio)),
        {{{k, dkds, guantrain::math::degreesToRadians(c.maxAngularAcceleration)},
          {leftRatio, halfTrack * dkds, limits.maxWheelAcceleration},
          {rightRatio, halfTrack * dkds, limits.maxWheelAcceleration}}}};
    if (k > 0) {
        interval.maxSpeed = std::min({interval.maxSpeed, std::sqrt(c.maxCentripetalAcceleration / k),
                                     guantrain::math::degreesToRadians(c.maxAngularVelocity) / k});
    }
    if (limits.voltage) {
        interval.rates[1].model = limits.voltage->left;
        interval.rates[2].model = limits.voltage->right;
        interval.rates[1].voltageAfterStatic = limits.voltage->maxReferenceVolts - limits.voltage->left.kS;
        interval.rates[2].voltageAfterStatic = limits.voltage->maxReferenceVolts - limits.voltage->right.kS;
    }
    return interval;
}

void constrainSpeeds(std::vector<Node>& nodes, const TimingLimits& limits) {
    const auto& c = limits.constraints;
    // Cap both ends at a speed that can already handle the curvature change
    // with zero chassis acceleration. This makes equal-speed transitions feasible.
    nodes.front().speed = c.maxVelocity;
    for (std::size_t i = 1; i < nodes.size(); ++i) {
        const auto interval = makeInterval(nodes[i - 1], nodes[i], limits);
        const double cap = largestFeasibleSpeed(0, interval.maxSpeed,
            [&](double speed) { return interval.fits(speed, 0); });
        nodes[i - 1].speed = std::min(nodes[i - 1].speed, cap);
        nodes[i].speed = cap;
    }

    nodes.front().speed = nodes.back().speed = 0;
    const auto limitFaster = [&](Node& faster, const Node& slower, const Interval& interval, double acceleration) {
        const double upper = std::min(faster.speed,
            std::sqrt(slower.speed * slower.speed + 2 * acceleration * interval.step));
        faster.speed = largestFeasibleSpeed(slower.speed, upper, [&](double speed) {
            const double pathAcceleration = (speed - slower.speed) * (speed + slower.speed) / (2 * interval.step);
            return interval.fits(speed, pathAcceleration);
        });
    };
    for (std::size_t i = 1; i < nodes.size(); ++i) {
        if (nodes[i].speed > nodes[i - 1].speed)
            limitFaster(nodes[i], nodes[i - 1], makeInterval(nodes[i - 1], nodes[i], limits), c.maxAcceleration);
    }
    for (std::size_t i = nodes.size() - 1; i > 0; --i) {
        if (nodes[i - 1].speed > nodes[i].speed)
            limitFaster(nodes[i - 1], nodes[i], makeInterval(nodes[i - 1], nodes[i], limits), c.maxDeceleration);
    }
}
} // namespace

Trajectory BezierTrajectoryProvider::generate() const {
    const auto& c = constraints_;
    if (!guantrain::allPositiveFinite(std::array{c.maxVelocity, c.maxAcceleration, c.maxDeceleration,
            c.maxCentripetalAcceleration, c.maxAngularVelocity, c.maxAngularAcceleration,
            c.maxWheelVelocity, c.trackWidth, maxWheelAccelerationIps2_}) ||
        !(c.samplePeriod >= 0.005 && c.samplePeriod <= 0.1)) return {};
    if (voltage_ && (!std::isfinite(voltage_->maxReferenceVolts) ||
        !voltage_->left.toSI().valid() || !voltage_->right.toSI().valid() ||
        voltage_->maxReferenceVolts <= std::max(voltage_->left.kS, voltage_->right.kS))) return {};

    const Bezier curve{path_.start, path_.control1, path_.control2, path_.end};
    for (const auto& point : curve) if (!std::isfinite(point.xIn) || !std::isfinite(point.yIn)) return {};
    const auto first = curve[1] - curve[0];
    const auto last = curve[3] - curve[2];
    if (length(first) < minStepIn || length(last) < minStepIn) return {};
    auto start = makeNode(curve[0], first, curve[2] - curve[1], true, 0);
    if (!std::isfinite(start.curvature)) return {};

    std::vector<Node> nodes;
    nodes.reserve(128);
    nodes.push_back(start);
    if (!appendNodes(curve, 0, nodes)) return {};
    const double direction = path_.reversed ? -1 : 1;
    constrainSpeeds(nodes, {c, maxWheelAccelerationIps2_, direction, voltage_});

    Trajectory result;
    result.constraints = c;
    result.samples.reserve(nodes.size());
    double time = 0;
    double previousSpeed = 0;
    for (const auto& node : nodes) {
        if (node.step > 0) {
            const double speedSum = node.speed + previousSpeed;
            if (!guantrain::positiveFinite(speedSum)) return {};
            time += 2 * node.step / speedSum;
        }
        const double heading = node.heading + (path_.reversed ? guantrain::math::pi : 0);
        result.samples.push_back({time, {node.point.xIn, node.point.yIn, guantrain::math::radiansToDegrees(heading)},
            {direction * node.speed, guantrain::math::radiansToDegrees(node.curvature * node.speed)}, {}});
        previousSpeed = node.speed;
    }
    if (!result.valid()) return {};
    return result;
}
} // namespace guantrain::motion
