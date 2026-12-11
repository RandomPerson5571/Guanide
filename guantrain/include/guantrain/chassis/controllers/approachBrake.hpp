#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <optional>

namespace guantrain::motion {

struct ApproachBrakeConfig {
    double deceleration = 0; // Chassis units per second squared. Zero disables the limit.
    double reactionSeconds = 0;

    bool valid() const {
        return std::isfinite(deceleration) && deceleration >= 0 &&
               std::isfinite(reactionSeconds) && reactionSeconds >= 0;
    }
};

struct ApproachBrake {
    double velocity, acceleration, blend;
};

inline std::optional<ApproachBrake> approachBrake(double remaining, double velocity,
    double settleSpeed, ApproachBrakeConfig config) {
    const double speed = std::abs(velocity);
    if (config.deceleration <= 0 || speed <= settleSpeed) return std::nullopt;

    const double direction = std::copysign(1.0, velocity);
    const double brakingDistance = speed * speed / (2 * config.deceleration);
    const double available = direction * remaining - speed * config.reactionSeconds;
    // Blend in just ahead of the stopping boundary and fade out above the stop speed.
    const double transition = std::max(brakingDistance / 4, speed * 0.02);
    const double proximity = std::clamp((brakingDistance + transition - available) / transition, 0.0, 1.0);
    const double speedBlend = std::min((speed - settleSpeed) / settleSpeed, 1.0);
    const double blend = proximity * speedBlend;
    if (blend <= 0) return std::nullopt;

    // Increase braking as the available distance shrinks. The motor voltage cap
    // still applies if the robot reaches or crosses the target at speed.
    const double deceleration = std::min(speed / std::max(config.reactionSeconds, 0.01),
        config.deceleration * brakingDistance / std::max(available, brakingDistance / 4));
    return ApproachBrake{velocity, -direction * deceleration, blend};
}

struct EndpointSettle {
    std::uint32_t settledMs = 0, outsideMs = 0;
    bool braking = false;

    bool finished(std::uint32_t settleTimeMs) const {
        return settledMs > 0 && settledMs >= settleTimeMs;
    }

    void update(double error, double tolerance, bool slow, std::uint32_t elapsedMs) {
        if (error <= tolerance && slow) {
            braking = true;
            settledMs += elapsedMs;
        } else {
            settledMs = 0;
        }
        outsideMs = braking && error > tolerance ? outsideMs + elapsedMs : 0;
        // Ignore a brief noisy crossing of the tolerance. Release promptly on real drift.
        if (outsideMs >= 30 || error >= 2 * tolerance) braking = false;
    }
};

} // namespace guantrain::motion
