#pragma once

#include "guantrain/chassis/controllers/pointProfile.hpp"
#include <optional>
#include <span>
#include <utility>
#include <variant>
#include <vector>

namespace guantrain::motion {

struct ProfileLimits {
    double velocity, acceleration, braking, rampSeconds;
};

// Integrates the voltage-limited acceleration and braking curves from rest.
// Each speed interval uses a conservative constant acceleration or braking rate.
class VoltageLimitedProfile {
public:
    VoltageLimitedProfile(double distance, ProfileLimits limits, double voltage,
                          double wheelInchesPerUnit, std::span<const WheelFeedforward> gains);
    bool valid() const { return knots_.size() > 1; }
    double duration() const;
    ProfileReference sample(double time) const;

private:
    struct Phase { double time = 0, position = 0; };
    struct Knot { double velocity; Phase drive, brake; };

    ProfileReference samplePhase(double time, Phase Knot::*phase) const;

    double distance_;
    double cruiseSeconds_ = 0;
    std::vector<Knot> knots_;
};

class MotionProfile {
public:
    MotionProfile(PointProfile profile) : profile_(profile) {}
    MotionProfile(VoltageLimitedProfile profile) : profile_(std::move(profile)) {}

    double duration() const {
        return std::visit([](const auto& profile) { return profile.duration(); }, profile_);
    }
    ProfileReference sample(double time) const {
        return std::visit([time](const auto& profile) { return profile.sample(time); }, profile_);
    }

private:
    std::variant<PointProfile, VoltageLimitedProfile> profile_;
};

std::optional<MotionProfile> makeMotionProfile(double distance, ProfileLimits limits,
    double voltage, double wheelInchesPerUnit, std::span<const WheelFeedforward> gains);

} // namespace guantrain::motion
