#include "guantrain/chassis/controllers/motionProfile.hpp"

namespace guantrain::motion {

VoltageLimitedProfile::VoltageLimitedProfile(double distance, ProfileLimits limits, double voltage,
    double wheelInchesPerUnit, std::span<const WheelFeedforward> gains) : distance_(distance) {
    // Leave room below the steady-state speed, where acceleration reaches zero.
    double speedLimit = limits.velocity;
    for (const auto& wheel : gains) {
        speedLimit = std::min(speedLimit,
            0.98 * (voltage - wheel.kS) / (wheel.kV * wheelInchesPerUnit));
    }
    if (!std::isfinite(speedLimit) || speedLimit <= 0) return;

    constexpr int speedIntervals = 40;
    knots_.reserve(speedIntervals + 1);
    knots_.push_back({});
    for (int interval = 1; interval <= speedIntervals; ++interval) {
        const auto& low = knots_.back();
        const double highVelocity = speedLimit * interval / speedIntervals;
        double driveRate = limits.acceleration;
        double brakeRate = limits.braking;
        for (const auto& wheel : gains) {
            const double lowWheelSpeed = low.velocity * wheelInchesPerUnit;
            const double highWheelSpeed = highVelocity * wheelInchesPerUnit;
            const double voltsPerRate = wheel.kA * wheelInchesPerUnit;
            // The most voltage for acceleration is needed at the high end of the interval.
            driveRate = std::min(driveRate, (voltage - wheel.kS - wheel.kV * highWheelSpeed) / voltsPerRate);
            // Back EMF helps brake. Leave friction out because its compensation fades at low speed.
            brakeRate = std::min(brakeRate, (voltage + wheel.kV * lowWheelSpeed) / voltsPerRate);
        }

        const double remaining = distance - low.drive.position - low.brake.position;
        const double reciprocalRates = 1 / driveRate + 1 / brakeRate;
        const double peakVelocity = std::sqrt(low.velocity * low.velocity + 2 * remaining / reciprocalRates);
        const double velocity = std::min(highVelocity, peakVelocity);
        const double delta = velocity - low.velocity;
        if (delta <= 0) return;
        const double driveTime = delta / driveRate;
        const double brakeTime = delta / brakeRate;
        const double averageVelocity = (low.velocity + velocity) / 2;
        knots_.push_back({velocity,
            {low.drive.time + driveTime, low.drive.position + averageVelocity * driveTime},
            {low.brake.time + brakeTime, low.brake.position + averageVelocity * brakeTime}});
        if (peakVelocity <= highVelocity) return;
    }

    const auto& peak = knots_.back();
    cruiseSeconds_ = std::max(0.0, (distance - peak.drive.position - peak.brake.position) / peak.velocity);
}

double VoltageLimitedProfile::duration() const {
    const auto& peak = knots_.back();
    return peak.drive.time + cruiseSeconds_ + peak.brake.time;
}

ProfileReference VoltageLimitedProfile::samplePhase(double time, Phase Knot::*phase) const {
    const auto next = std::lower_bound(knots_.begin() + 1, knots_.end(), time,
        [phase](const Knot& knot, double target) { return (knot.*phase).time < target; });
    const auto high = std::min(next, knots_.end() - 1);
    const auto& low = *(high - 1);
    const auto& start = low.*phase;
    const auto& end = (*high).*phase;
    const double interval = end.time - start.time;
    const double acceleration = (high->velocity - low.velocity) / interval;
    const double elapsed = std::clamp(time - start.time, 0.0, interval);
    const double velocity = low.velocity + acceleration * elapsed;
    return {start.position + (low.velocity + velocity) * elapsed / 2, velocity, acceleration};
}

ProfileReference VoltageLimitedProfile::sample(double time) const {
    if (time <= 0) return {};
    const double totalTime = duration();
    if (time >= totalTime) return {distance_, 0, 0};
    const auto& peak = knots_.back();
    if (time < peak.drive.time) return samplePhase(time, &Knot::drive);
    const double cruiseTime = time - peak.drive.time;
    if (cruiseTime < cruiseSeconds_) return {peak.drive.position + cruiseTime * peak.velocity, peak.velocity, 0};
    const auto brake = samplePhase(totalTime - time, &Knot::brake);
    return {distance_ - brake.position, brake.velocity, -brake.acceleration};
}

std::optional<MotionProfile> makeMotionProfile(double distance, ProfileLimits limits,
    double voltage, double wheelInchesPerUnit, std::span<const WheelFeedforward> gains) {
    if (limits.braking > 0) {
        VoltageLimitedProfile profile(distance, limits, voltage, wheelInchesPerUnit, gains);
        if (!profile.valid()) return std::nullopt;
        return MotionProfile(std::move(profile));
    }

    for (const auto& wheel : gains) {
        limits.acceleration = std::min(limits.acceleration,
            (voltage - wheel.kS) / (2 * wheel.kA * wheelInchesPerUnit));
    }
    for (const auto& wheel : gains) {
        limits.velocity = std::min(limits.velocity, pointProfileVoltageSpeedLimit(wheel, voltage,
            limits.acceleration * wheelInchesPerUnit, limits.rampSeconds) / wheelInchesPerUnit);
    }
    if (!std::isfinite(limits.velocity) || limits.velocity <= 0 ||
        !std::isfinite(limits.acceleration) || limits.acceleration <= 0) return std::nullopt;
    return PointProfile(distance, limits.velocity, limits.acceleration, limits.rampSeconds);
}

} // namespace guantrain::motion
