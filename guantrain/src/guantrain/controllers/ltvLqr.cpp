#include "guantrain/chassis/controllers/ltvLqr.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <limits>

namespace guantrain::detail {
using namespace guantrain::motion;
namespace {
constexpr double speedStep = 0.01; // m/s, WPILib scheduling interval
LqrSample invalidSample() {
    LqrSample sample{};
    sample.pose.x = std::numeric_limits<double>::quiet_NaN();
    return sample;
}
} // namespace

bool validTrajectory(LqrTrajectory trajectory, const DriveLimits &limits) {
    if (!validLimits(limits) || trajectory.samples == nullptr || trajectory.size < 2)
        return false;
    if (trajectory.samples[0].time_s != 0)
        return false;
    for (std::size_t i = 0; i < trajectory.size; ++i) {
        const auto &sample = trajectory.samples[i];
        if (!std::isfinite(sample.time_s) || !isFinite(sample.pose) || !isFinite(sample.velocity))
            return false;
        if (sample.wheelAcceleration &&
            (!std::isfinite(sample.wheelAcceleration->left) || !std::isfinite(sample.wheelAcceleration->right)))
            return false;
        if (i > 0 && sample.time_s <= trajectory.samples[i - 1].time_s)
            return false;
        const auto wheels = toWheelVelocity(trajectorySampleToSI(sample).velocity, limits.track_width_m);
        if (!isFinite(wheels) || peakWheelSpeed(wheels) / limits.max_wheel_speed_mps > 1.0 + 1e-9)
            return false;
    }
    // This follower stops at the endpoint; rolling handoffs need a different API.
    const auto &last = trajectory.samples[trajectory.size - 1];
    return std::abs(last.velocity.v) <= 1e-9 && std::abs(last.velocity.omega) <= 1e-9;
}

LqrSample sampleTrajectory(LqrTrajectory trajectory, double time_s) {
    if (!trajectory.samples || trajectory.size == 0 || !std::isfinite(time_s))
        return invalidSample();
    if (time_s <= trajectory.samples[0].time_s)
        return trajectory.samples[0];
    if (time_s >= trajectory.samples[trajectory.size - 1].time_s)
        return trajectory.samples[trajectory.size - 1];

    const auto *after =
        std::upper_bound(trajectory.samples, trajectory.samples + trajectory.size, time_s,
                         [](double time, const LqrSample &sample) { return time < sample.time_s; });
    const auto &a = *(after - 1);
    const auto &b = *after;
    const double fraction = (time_s - a.time_s) / (b.time_s - a.time_s);
    LqrSample result = a;
    result.time_s = time_s;
    result.pose = {a.pose.x + fraction * (b.pose.x - a.pose.x),
                   a.pose.y + fraction * (b.pose.y - a.pose.y),
                   a.pose.theta + fraction * (b.pose.theta - a.pose.theta)};
    result.velocity = {a.velocity.v + fraction * (b.velocity.v - a.velocity.v),
                       a.velocity.omega + fraction * (b.velocity.omega - a.velocity.omega)};
    if (a.wheelAcceleration && b.wheelAcceleration) {
        const auto& start = *a.wheelAcceleration;
        const auto& end = *b.wheelAcceleration;
        result.wheelAcceleration = WheelAccelerationInches{
            start.left + fraction * (end.left - start.left),
            start.right + fraction * (end.right - start.right)};
    } else {
        result.wheelAcceleration.reset();
    }
    return result;
}

// The longitudinal integrator and lateral/heading subsystem are independent.
// Structure-preserving doubling solves the 2x2 discrete algebraic Riccati
// equation, including at the near-zero scheduling speed, in bounded work.
namespace {
using M = std::array<std::array<double, 2>, 2>;
M add(M a, const M &b) {
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j)
            a[i][j] += b[i][j];
    return a;
}
M mul(const M &a, const M &b) {
    M c{};
    for (int i = 0; i < 2; ++i)
        for (int j = 0; j < 2; ++j)
            for (int k = 0; k < 2; ++k)
                c[i][j] += a[i][k] * b[k][j];
    return c;
}
M trans(const M &a) { return {{{a[0][0], a[1][0]}, {a[0][1], a[1][1]}}}; }
M inverse(const M &a) {
    const double d = a[0][0] * a[1][1] - a[0][1] * a[1][0];
    return {{{a[1][1] / d, -a[0][1] / d}, {-a[1][0] / d, a[0][0] / d}}};
}
LqrGain solveGain(double v, double dt, const LtvConfig &config) {
    const auto cost = [](double tolerance) { return 1 / (tolerance * tolerance); };
    const double qx = cost(config.stateTolerance[0]), r = cost(config.inputTolerance[0]);
    const double ry = cost(config.inputTolerance[1]);
    // exp(A dt) and integral exp(A t) B dt, exact since A^2 = 0.
    const M a{{{1, v * dt}, {0, 1}}};
    const std::array<double, 2> b{0.5 * v * dt * dt, dt};
    M ak = a, g{{{b[0] * b[0] / ry, b[0] * b[1] / ry}, {b[1] * b[0] / ry, b[1] * b[1] / ry}}};
    M h{{{cost(config.stateTolerance[1]), 0}, {0, cost(config.stateTolerance[2])}}};
    const M identity{{{1, 0}, {0, 1}}};
    bool converged = false;
    for (int iteration = 0; iteration < 64; ++iteration) {
        const auto inv = inverse(add(identity, mul(g, h)));
        const auto nextA = mul(mul(ak, inv), ak);
        const auto nextG = add(g, mul(mul(mul(ak, inv), g), trans(ak)));
        const auto nextH = add(h, mul(mul(mul(trans(ak), h), inv), ak));
        double change = 0, magnitude = 1;
        for (int i = 0; i < 2; ++i)
            for (int j = 0; j < 2; ++j) {
                change = std::max(change, std::abs(nextH[i][j] - h[i][j]));
                magnitude = std::max(magnitude, std::abs(nextH[i][j]));
            }
        ak = nextA;
        g = nextG;
        h = nextH;
        if (change < 1e-12 * magnitude) {
            converged = true;
            break;
        }
    }
    if (!converged)
        return {{{NAN, 0, 0}, {0, 0, 0}}};
    const double p = (qx + std::sqrt(qx * qx + 4 * qx * r / (dt * dt))) / 2;
    const double denominator =
        ry + b[0] * (h[0][0] * b[0] + h[0][1] * b[1]) + b[1] * (h[1][0] * b[0] + h[1][1] * b[1]);
    const auto ha = mul(h, a);
    return {{{dt * p / (r + dt * dt * p), 0, 0},
             {0, (b[0] * ha[0][0] + b[1] * ha[1][0]) / denominator,
              (b[0] * ha[0][1] + b[1] * ha[1][1]) / denominator}}};
}
} // namespace

LtvUnicycleController::LtvUnicycleController(double dt, LtvConfig config, double maxSpeed) {
    if (!validLtvConfig(config) || !std::isfinite(dt) || dt <= 0 || dt > .1 ||
        !std::isfinite(maxSpeed) || maxSpeed <= 0 || maxSpeed > 15)
        return;
    config.stateTolerance[0] *= 0.0254;
    config.stateTolerance[1] *= 0.0254;
    config.stateTolerance[2] *= 3.141592653589793 / 180;
    config.inputTolerance[0] *= 0.0254;
    config.inputTolerance[1] *= 3.141592653589793 / 180;
    minimumSpeed_ = -maxSpeed;
    gains_.reserve(static_cast<std::size_t>(std::ceil(2 * maxSpeed / speedStep)) + 1);
    for (double speed = minimumSpeed_; speed < maxSpeed; speed += speedStep) {
        const double modelSpeed = std::abs(speed) < 1e-4 ? 1e-4 : speed;
        const auto k = solveGain(modelSpeed, dt, config);
        if (!std::isfinite(k[0][0]) || !std::isfinite(k[1][1]) || !std::isfinite(k[1][2])) {
            gains_.clear();
            return;
        }
        forwardGain_ = k[0][0];
        gains_.push_back({k[1][1], k[1][2]});
    }
}

LqrGain LtvUnicycleController::gain(double velocity) const {
    if (!valid() || !std::isfinite(velocity))
        return {{{NAN, 0, 0}, {0, 0, 0}}};
    const double index = std::clamp((velocity - minimumSpeed_) / speedStep, 0.0,
                                    static_cast<double>(gains_.size() - 1));
    const auto low = static_cast<std::size_t>(index);
    const auto high = std::min(low + 1, gains_.size() - 1);
    const double fraction = index - low;
    const auto& a = gains_[low];
    const auto& b = gains_[high];
    return {{{forwardGain_, 0, 0},
             {0, a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1])}}};
}

Velocity LtvUnicycleController::calculate(const Pose &measured, const LqrSample &trajectoryReference) const {
    const auto reference = trajectorySampleToSI(trajectoryReference);
    const double dx = reference.pose.x - measured.x, dy = reference.pose.y - measured.y;
    const double c = std::cos(measured.theta), s = std::sin(measured.theta);
    const std::array<double, 3> error{c * dx + s * dy, -s * dx + c * dy,
                                      wrapAngle(reference.pose.theta - measured.theta)};
    const auto k = gain(reference.velocity.v);
    auto command = reference.velocity;
    for (int j = 0; j < 3; ++j) {
        command.v += k[0][j] * error[j];
        command.omega += k[1][j] * error[j];
    }
    return command;
}
} // namespace guantrain::detail

bool guantrain::motion::validLtvConfig(const LtvConfig &config) {
    // Bound inverse-square costs to keep arithmetic finite and well-conditioned.
    for (double t : config.stateTolerance)
        if (!std::isfinite(t) || t < 1e-4 || t > 1e4)
            return false;
    for (double t : config.inputTolerance)
        if (!std::isfinite(t) || t < 1e-4 || t > 1e4)
            return false;
    return true;
}
