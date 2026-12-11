#include "guantrain/chassis/drivetrain/motorDrive.hpp"
#include "guantrain/util/validation.hpp"
#include "guantrain/util/math.hpp"
#include "pros/error.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace guantrain::motion {
namespace {
int port(pros::MotorGroup& group, int index) {
    if (group.size() != 2) throw std::invalid_argument("GuanTrain requires two motors per side");
    const int result = group.get_port(index);
    if (std::abs(result) < 1 || std::abs(result) > 21)
        throw std::invalid_argument("Invalid drivetrain motor port");
    return result;
}
}

MotorDrive::MotorDrive(pros::MotorGroup& left, pros::MotorGroup& right, MotorDriveConfigSI config)
    : motors_{pros::Motor(port(left, 0)), pros::Motor(port(left, 1)),
              pros::Motor(port(right, 0)), pros::Motor(port(right, 1))}, config_(config),
      speedPerRpm_(guantrain::math::wheelSpeedPerRpm(config.wheelDiameterM, config.wheelTurnsPerMotorTurn)) {
    const double geometry[] = {config.wheelDiameterM, config.trackWidthM, config.motorRpm,
        config.wheelTurnsPerMotorTurn};
    if (!guantrain::allPositiveFinite(geometry) || !(config.maxWheelSpeedMps > 0) ||
        !(config.maxWheelAccelerationMps2 > 0))
        throw std::invalid_argument("Invalid motor geometry/limits");
    if (config.useFeedforward &&
        (!config.leftFeedforward.valid() || !config.rightFeedforward.valid()))
        throw std::invalid_argument("Invalid wheel feedforward gains");
    if (config.motorRpm != 100 && config.motorRpm != 200 && config.motorRpm != 600)
        throw std::invalid_argument("Motor RPM must match a V5 cartridge: 100, 200 or 600");
    for (std::size_t i = 0; i < motors_.size(); ++i)
        for (std::size_t j = 0; j < i; ++j)
            if (std::abs(motors_[i].get_port()) == std::abs(motors_[j].get_port()))
                throw std::invalid_argument("Duplicate drivetrain motor port");
}

DriveLimits MotorDrive::limitsSI() const {
    return {config_.trackWidthM, std::min(config_.maxWheelSpeedMps,
        speedPerRpm_ * config_.motorRpm), config_.maxWheelAccelerationMps2};
}
bool MotorDrive::writeVoltage(double leftVolts, double rightVolts) {
    if (!std::isfinite(leftVolts) || !std::isfinite(rightVolts)) { stop(); return false; }
    return applyVoltage(leftVolts, rightVolts);
}

bool MotorDrive::readWheelSpeeds(WheelVelocity& measured) {
    measured = {};
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const double rpm = motors_[i].get_actual_velocity();
        if (!std::isfinite(rpm) || rpm == PROS_ERR_F) return false;
        // PROS reports RPM in each motor's configured positive direction.
        (i < 2 ? measured.left : measured.right) += rpm * speedPerRpm_ / 2;
    }
    return true;
}

bool MotorDrive::applyVoltage(double leftVolts, double rightVolts) {
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        if (swingHold_ && i / 2 == swingHold_->side) continue;
        const double volts = i < 2 ? leftVolts : rightVolts;
        const auto result = motors_[i].move_voltage(static_cast<int>(std::lround(
            std::clamp(volts, -maxVoltage, maxVoltage) * 1000)));
        if (result == PROS_ERR) {
            stop(); return false;
        }
    }
    reset();
    return true;
}
void MotorDrive::reset() {
    previous_ = {};
}
bool MotorDrive::setBrakeMode(pros::motor_brake_mode_e_t mode) {
    bool ok = true;
    for (auto& motor : motors_) {
        if (motor.set_brake_mode(mode) == PROS_ERR) ok = false;
    }
    return ok;
}
bool MotorDrive::holdSwingSide(bool left) {
    if (swingHold_) return false;
    SwingHold hold{left ? 0u : 1u, {}};
    for (std::size_t i = 0; i < hold.originalModes.size(); ++i) {
        hold.originalModes[i] = static_cast<pros::motor_brake_mode_e_t>(motors_[hold.side * 2 + i].get_brake_mode());
        if (hold.originalModes[i] == pros::E_MOTOR_BRAKE_INVALID) return false;
    }
    swingHold_ = hold;
    for (std::size_t i = 0; i < hold.originalModes.size(); ++i) {
        auto& motor = motors_[hold.side * 2 + i];
        if (motor.set_brake_mode(pros::E_MOTOR_BRAKE_HOLD) == PROS_ERR || motor.brake() == PROS_ERR) {
            stop();
            return false;
        }
    }
    return true;
}
bool MotorDrive::brake() {
    bool ok = true;
    for (auto& motor : motors_) {
        if (motor.brake() == PROS_ERR) ok = false;
    }
    reset();
    return ok;
}
bool MotorDrive::stop() {
    bool ok = brake();
    if (swingHold_) {
        const auto hold = *swingHold_;
        swingHold_.reset();
        for (std::size_t i = 0; i < hold.originalModes.size(); ++i) {
            if (motors_[hold.side * 2 + i].set_brake_mode(hold.originalModes[i]) == PROS_ERR) ok = false;
        }
    }
    return ok;
}
WheelVelocity slewWheelVelocity(WheelVelocity desired, WheelVelocity previous,
                               double acceleration, double dtSeconds) {
    if (acceleration == std::numeric_limits<double>::infinity()) return desired;
    const double peak = peakWheelSpeed({desired.left - previous.left, desired.right - previous.right});
    const double fraction = peak > 0 ? std::min(1.0, acceleration * dtSeconds / peak) : 1;
    return {previous.left + fraction * (desired.left - previous.left),
            previous.right + fraction * (desired.right - previous.right)};
}
bool MotorDrive::writeVelocitySI(WheelVelocity targets, double dtSeconds) {
    if (!isFinite(targets) ||
        !std::isfinite(dtSeconds) || dtSeconds <= 0 || dtSeconds > 0.25) { stop(); return false; }
    if (!config_.useFeedforward) return applyVelocity(targets, dtSeconds, nullptr);
    if (targets.left == 0 && targets.right == 0) return stop();
    targets = slewWheelVelocity(limitWheelVelocity(targets, limitsSI().max_wheel_speed_mps),
                               previous_, config_.maxWheelAccelerationMps2, dtSeconds);
    std::array<int, 4> commands{};
    WheelVelocity measured;
    if (!readWheelSpeeds(measured)) { stop(); return false; }
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const double target = i < 2 ? targets.left : targets.right;
        const double previous = i < 2 ? previous_.left : previous_.right;
        const auto& gains = i < 2 ? config_.leftFeedforward : config_.rightFeedforward;
        const double volts = gains.calculate(target, (target - previous) / dtSeconds);
        if (!std::isfinite(volts)) { stop(); return false; }
        commands[i] = static_cast<int>(std::lround(std::clamp(volts, -maxVoltage, maxVoltage) * 1000));
    }
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        const auto result = motors_[i].move_voltage(commands[i]);
        if (result == PROS_ERR) { stop(); return false; }
    }
    previous_ = targets;
    return true;
}

bool MotorDrive::applyVelocity(WheelVelocity targets, double dtSeconds, WheelOutputSample* output) {
    if (targets.left == 0 && targets.right == 0 && !output) return stop();
    WheelVelocity measured;
    if (!readWheelSpeeds(measured)) { stop(); return false; }
    const auto speedLimit = limitsSI().max_wheel_speed_mps;
    const int maxRpm = static_cast<int>(std::floor(speedLimit / speedPerRpm_));
    const bool atRest = targets.left == 0 && targets.right == 0;
    if (!atRest)
        targets = slewWheelVelocity(limitWheelVelocity(targets, speedLimit),
                                   previous_, config_.maxWheelAccelerationMps2, dtSeconds);
    const auto motorRpm = [&](double speed) {
        return std::clamp(static_cast<int>(std::lround(speed / speedPerRpm_)), -maxRpm, maxRpm);
    };
    const int left = motorRpm(targets.left), right = motorRpm(targets.right);
    if (output) {
        *output = {{left * speedPerRpm_, right * speedPerRpm_}, measured};
        // The V5 loop owns the voltage. Read its current output before changing
        // the setpoint, ignoring telemetry errors that don't affect control.
        std::array<int, 2> count{};
        for (std::size_t i = 0; i < motors_.size(); ++i) {
            const auto millivolts = motors_[i].get_voltage();
            if (millivolts == PROS_ERR) continue;
            (i < 2 ? output->leftVolts : output->rightVolts) += millivolts / 1000.0;
            ++count[i / 2];
            output->voltageLimited |= std::abs(millivolts) >= 11800;
        }
        if (count[0]) output->leftVolts /= count[0];
        if (count[1]) output->rightVolts /= count[1];
    }
    if (atRest) return stop();
    for (std::size_t i = 0; i < motors_.size(); ++i) {
        if (motors_[i].move_velocity(i < 2 ? left : right) == PROS_ERR) { stop(); return false; }
    }
    previous_ = targets;
    return true;
}

bool validWheelFeedback(const WheelFeedback& feedback) {
    return std::isfinite(feedback.leftKp) && feedback.leftKp >= 0 &&
        std::isfinite(feedback.rightKp) && feedback.rightKp >= 0 &&
        std::isfinite(feedback.maxCorrectionVolts) && feedback.maxCorrectionVolts >= 0 &&
        feedback.maxCorrectionVolts <= MotorDrive::maxVoltage;
}

bool MotorDrive::writeTrajectorySI(WheelVelocity targets, WheelVelocity reference,
                                   WheelAcceleration referenceAcceleration, double dtSeconds,
                                   WheelOutputMode mode, WheelFeedback feedback, WheelOutputSample* output) {
    if (!isFinite(targets) || !isFinite(reference) || !std::isfinite(referenceAcceleration.left) ||
        !std::isfinite(referenceAcceleration.right) ||
        !std::isfinite(dtSeconds) || dtSeconds <= 0 || dtSeconds > 0.25) { stop(); return false; }
    if (mode == WheelOutputMode::V5Velocity || (mode == WheelOutputMode::Configured && !config_.useFeedforward))
        return applyVelocity(targets, dtSeconds, output);
    if (!config_.useFeedforward || !validWheelFeedback(feedback)) { stop(); return false; }
    WheelVelocity measured;
    if (!readWheelSpeeds(measured)) { stop(); return false; }

    const auto feedforward = [](WheelFeedforwardSI gains, double speed, double acceleration) {
        constexpr double staticFadeMps = guantrain::math::metersPerInch; // 1 in/s
        const double friction = gains.kS * std::clamp(speed / staticFadeMps, -1.0, 1.0);
        return friction + gains.kV * speed + gains.kA * acceleration;
    };
    const auto& left = config_.leftFeedforward;
    const auto& right = config_.rightFeedforward;
    const double leftFeedforward = feedforward(left, reference.left, referenceAcceleration.left);
    const double rightFeedforward = feedforward(right, reference.right, referenceAcceleration.right);
    if (!std::isfinite(leftFeedforward) || !std::isfinite(rightFeedforward)) { stop(); return false; }
    // Scale both wheel demands to the voltage limit, including across multiple samples.
    const double feedforwardScale = std::max(1.0, std::max(std::abs(leftFeedforward),
        std::abs(rightFeedforward)) / trajectoryFeedforwardVoltage);
    const double leftBase = leftFeedforward / feedforwardScale;
    const double rightBase = rightFeedforward / feedforwardScale;

    targets = limitWheelVelocity(targets, limitsSI().max_wheel_speed_mps);
    const bool useP = mode == WheelOutputMode::FeedforwardPlusP;
    const auto pVolts = [&](double kp, double error) {
        const double limit = feedback.maxCorrectionVolts;
        return useP ? std::clamp(kp * guantrain::math::metersToInches(error), -limit, limit) : 0;
    };
    const double leftCorrection = left.kV * (targets.left - reference.left) +
        pVolts(feedback.leftKp, targets.left - measured.left);
    const double rightCorrection = right.kV * (targets.right - reference.right) +
        pVolts(feedback.rightKp, targets.right - measured.right);
    const auto availableScale = [](double base, double correction) {
        if (correction == 0) return 1.0;
        return (maxVoltage - std::copysign(1.0, correction) * base) / std::abs(correction);
    };
    // Scale the pair together so saturation preserves the steering correction.
    const double correctionScale = std::max(0.0, std::min({1.0, availableScale(leftBase, leftCorrection),
        availableScale(rightBase, rightCorrection)}));
    const double leftVolts = leftBase + leftCorrection * correctionScale;
    const double rightVolts = rightBase + rightCorrection * correctionScale;
    if (output) *output = {targets, measured, leftVolts, rightVolts,
        feedforwardScale > 1 || correctionScale < 1 ||
        std::max(std::abs(leftVolts), std::abs(rightVolts)) >= maxVoltage};
    return applyVoltage(leftVolts, rightVolts);
}
} // namespace guantrain::motion
