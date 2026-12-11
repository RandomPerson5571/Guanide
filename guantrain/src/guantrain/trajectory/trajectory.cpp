#include "guantrain/chassis/trajectory.hpp"
#include "guantrain/util/validation.hpp"
#include "guantrain/util/math.hpp"
#include "guantrain/chassis/controllers/ltvLqr.hpp"
#include <algorithm>
#include <cmath>

namespace guantrain::motion {
namespace {
bool validConstraints(const TrajectoryConstraints& c) {
    const double values[] = {c.maxVelocity, c.maxAcceleration, c.maxDeceleration,
        c.maxCentripetalAcceleration, c.maxAngularVelocity, c.maxAngularAcceleration,
        c.maxWheelVelocity, c.trackWidth, c.samplePeriod};
    if (!guantrain::allPositiveFinite(values)) return false;
    return c.samplePeriod >= 0.005 && c.samplePeriod <= 0.1;
}
}

bool Trajectory::valid() const {
    if (!validConstraints(constraints) || !guantrain::detail::validTrajectory(view(),
        {constraints.trackWidth * 0.0254, constraints.maxWheelVelocity * 0.0254})) return false;
    if (!plannerSamples.empty() && plannerSamples.size() != samples.size()) return false;
    double previousEventTime = 0;
    for (const auto& event : events) {
        if (event.name.empty() || !std::isfinite(event.timeSeconds) ||
            event.timeSeconds < previousEventTime || event.timeSeconds > samples.back().time_s ||
            !std::isfinite(event.waypoint.xIn) || !std::isfinite(event.waypoint.yIn) ||
            !std::isfinite(event.arrivalRadiusIn) || event.arrivalRadiusIn < 0) return false;
        previousEventTime = event.timeSeconds;
    }
    constexpr double eps = 1e-7;
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto& s = samples[i];
        if (i && std::abs(s.pose.theta - samples[i - 1].pose.theta) >= 180) return false;
        if (std::abs(s.velocity.v) > constraints.maxVelocity + eps ||
            std::abs(s.velocity.omega) > constraints.maxAngularVelocity + eps ||
            std::abs(s.velocity.v * s.velocity.omega * guantrain::math::pi / 180) > constraints.maxCentripetalAcceleration + eps) return false;
        if (!plannerSamples.empty()) {
            const auto& p = plannerSamples[i];
            const auto wheels = toWheelVelocity(trajectorySampleToSI(s).velocity, constraints.trackWidth * 0.0254);
            // Planner acceleration is signed, including reverse paths. Limits
            // describe increasing/decreasing speed magnitude, not the sign of v.
            double direction = s.velocity.v;
            if (direction == 0 && i > 0) direction = samples[i - 1].velocity.v;
            if (direction == 0 && i + 1 < samples.size()) direction = samples[i + 1].velocity.v;
            const double acceleration = direction < 0 ? -p.a_ips2 : p.a_ips2;
            if (!std::isfinite(p.a_ips2) || !std::isfinite(p.curvature_degpin) ||
                !std::isfinite(p.left_ips) || !std::isfinite(p.right_ips) ||
                std::abs(p.left_ips - wheels.left / 0.0254) > eps || std::abs(p.right_ips - wheels.right / 0.0254) > eps ||
                acceleration > constraints.maxAcceleration + eps ||
                acceleration < -constraints.maxDeceleration - eps) return false;
        }
    }
    return true;
}

double Trajectory::speedScale(double requested, const DriveLimits& hardware) const {
    if (!valid() || !validLimits(hardware) || !std::isfinite(requested) || requested <= 0 ||
        std::abs(hardware.track_width_m - constraints.trackWidth * 0.0254) > 0.001) return 0;
    double scale = std::min(1.0, requested); // never speed up an offline optimized path
    for (std::size_t i = 0; i < samples.size(); ++i) {
        const auto wheels = toWheelVelocity(trajectorySampleToSI(samples[i]).velocity, hardware.track_width_m);
        const double peak = peakWheelSpeed(wheels);
        if (peak > 0) scale = std::min(scale, hardware.max_wheel_speed_mps / peak);
    }
    return scale;
}

Trajectory Trajectory::fromLqr(LqrTrajectory path, TrajectoryConstraints constraints) {
    Trajectory result;
    result.constraints = constraints;
    if (path.samples) result.samples.assign(path.samples, path.samples + path.size);
    return result;
}

} // namespace guantrain::motion
