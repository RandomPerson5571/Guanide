#include "guantrain/chassis/controllers/pointMove.hpp"
#include "guantrain/chassis/guanTrain.hpp"
#include "internal.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace guantrain {

void GuanTrain::runPointMove(float x, float y, int timeout, lemlib::MoveToPointParams params) {
    // The queue worker has exclusive output ownership until this function
    // returns. Cancellation waits for that acknowledgment before another owner
    // writes, so this loop must never acquire controlMutex_.
    using motion::FollowStatus;
    const auto publish = config_.publishTelemetry;
    const auto finish = [&](FollowStatus status) {
        const bool stopped = motors_.stop();
        if (!publish) return;
        const auto now = pros::millis();
        if (stopped) {
            publish("point.left_command_volts", 0, now);
            publish("point.right_command_volts", 0, now);
        }
        publish("point.status", static_cast<int>(stopped ? status : FollowStatus::OutputFailed), now);
    };
    const auto& tuning = config_.pointMove;
    const auto& motorConfig = motors_.configSI();
    const auto started = pros::millis();
    auto tick = started;
    auto lastTelemetry = started - 50;
    if (publish && std::isfinite(x) && std::isfinite(y)) {
        publish("point.target_x_in", x, started);
        publish("point.target_y_in", y, started);
    }
    if (!motors_.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE)) {
        finish(FollowStatus::OutputFailed);
        return;
    }
    auto pose = getPose(true);
    if (!std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) {
        finish(FollowStatus::InvalidPose);
        return;
    }
    const double startX = pose.x, startY = pose.y;
    const double length = std::hypot(x - startX, y - startY);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(length) ||
        !std::isfinite(params.maxSpeed) || params.maxSpeed <= 0 ||
        !std::isfinite(params.minSpeed) || params.minSpeed < 0 ||
        !std::isfinite(params.earlyExitRange) || params.earlyExitRange < 0 ||
        timeout <= 0) {
        finish(FollowStatus::InvalidInput);
        return;
    }
    if (length <= std::max(tuning.positionToleranceIn, static_cast<double>(params.earlyExitRange))) {
        finish(FollowStatus::Completed);
        return;
    }
    const double maxCommand = std::min(static_cast<double>(params.maxSpeed), 127.0);
    const double cap = 12 * maxCommand / 127;
    const double minDriveVolts = 12 * std::min(static_cast<double>(params.minSpeed), maxCommand) / 127;
    motion::WheelFeedforward left, right;
    std::optional<motion::MotionProfile> profile;
    if (tuning.useMotionProfile) {
        if (!motorConfig.leftFeedforward.valid() || !motorConfig.rightFeedforward.valid()) {
            finish(FollowStatus::InvalidInput);
            return;
        }
        left = motion::WheelFeedforward::fromSI(motorConfig.leftFeedforward);
        right = motion::WheelFeedforward::fromSI(motorConfig.rightFeedforward);
        const double staticVoltage = std::max(left.kS, right.kS);
        if (cap <= staticVoltage) {
            finish(FollowStatus::InvalidInput);
            return;
        }
        const auto limits = driveLimits();
        // Reduce the feedback reserve when the cap is close to static friction.
        const double feedforwardBudget = cap - std::min(cap * tuning.feedbackVoltageReserveFraction,
                                                        (cap - staticVoltage) * 0.5);
        const motion::ProfileLimits profileLimits{
            std::min(tuning.maxVelocityIps, limits.max_wheel_speed_ips) * maxCommand / 127,
            std::min(tuning.maxAccelerationIps2, limits.max_wheel_acceleration_ips2),
            tuning.maxBrakingIps2, tuning.accelerationRampSeconds};
        profile = motion::makeMotionProfile(length, profileLimits, feedforwardBudget, 1, std::array{left, right});
        if (!profile) {
            finish(FollowStatus::InvalidInput);
            return;
        }
    }
    if (publish) publish("point.status", static_cast<int>(FollowStatus::Running), pros::millis());
    const double ux = (x - startX) / length, uy = (y - startY) / length;
    const motion::PointMovePlan plan{startX, startY, x, y, length, ux, uy, std::atan2(ux, uy), cap,
        guantrain::math::metersToInches(motorConfig.trackWidthM), params.forwards, minDriveVolts, params.earlyExitRange,
        std::move(profile), tuning, left, right, lateralPid_, angularPid_};
    motion::PointMoveState state{pose.theta};
    auto previousTime = started;
    auto status = FollowStatus::Cancelled;
    while (!profiledCancel_.load() && !shutdown_.load()) {
        const auto now = pros::millis();
        const auto elapsedMs = now - previousTime;
        if (elapsedMs == 0) { guantrain::detail::waitForNextTick(tick, 10); continue; }
        if (now - started >= static_cast<std::uint32_t>(timeout) || elapsedMs > 100) {
            status = FollowStatus::TimedOut;
            break;
        }
        pose = getPose(true);
        if (!localizationReady_.load() ||
            !std::isfinite(pose.x) || !std::isfinite(pose.y) || !std::isfinite(pose.theta)) {
            status = FollowStatus::InvalidPose;
            break;
        }
        const auto step = plan.step(state, {pose.x, pose.y, pose.theta}, elapsedMs);
        profiledProgress_.store(std::max(0.0, step.progress));
        if (profiledCancel_.load()) break;
        if (step.complete) {
            status = FollowStatus::Completed;
            break;
        }
        const bool outputOk = step.state.settling.braking
            ? state.settling.braking || motors_.brake()
            : motors_.writeVoltage(step.leftCommand, step.rightCommand);
        if (!outputOk) {
            status = FollowStatus::OutputFailed;
            break;
        }
        if (publish && now - lastTelemetry >= 50) {
            lastTelemetry = now;
            publish("point.reference_position_in", step.reference.position, now);
            publish("point.reference_speed_ips", step.reference.velocity, now);
            publish("point.reference_acceleration_ips2", step.reference.acceleration, now);
            publish("point.progress_in", step.progress, now);
            publish("point.remaining_in", step.remaining, now);
            publish("point.along_error_in", length - step.progress, now);
            publish("point.measured_speed_ips", step.state.measuredVelocity, now);
            publish("point.heading_error_deg", step.headingError, now);
            publish("point.drive_feedforward_volts", step.driveFeedforwardVolts, now);
            publish("point.distance_feedback_volts", step.distanceFeedbackVolts, now);
            publish("point.left_command_volts", step.leftCommand, now);
            publish("point.right_command_volts", step.rightCommand, now);
        }
        state = step.state;
        previousTime = now;
        guantrain::detail::waitForNextTick(tick, 10);
    }
    finish(status);
}

} // namespace guantrain
