#include "guantrain/chassis/guanTrain.hpp"
#include "guantrain/chassis/controllers/motionProfile.hpp"
#include "internal.hpp"
#include "guantrain/util/math.hpp"
#include <algorithm>
#include <array>
#include <cmath>

namespace guantrain {

namespace {
bool validPose(lemlib::Pose pose) {
    return std::isfinite(pose.x) && std::isfinite(pose.y) && std::isfinite(pose.theta);
}

double directedAngle(double angle, lemlib::AngularDirection direction) {
    angle = std::remainder(angle, 360.0);
    if (direction == lemlib::AngularDirection::CW_CLOCKWISE && angle < 0) return angle + 360;
    if (direction == lemlib::AngularDirection::CCW_COUNTERCLOCKWISE && angle > 0) return angle - 360;
    return angle;
}
} // namespace

void GuanTrain::runTurn(const TurnRequest& request, int timeout) {
    // Like the point controller, this runs on the motion worker and must not
    // acquire controlMutex_ while a takeover is waiting for it to finish.
    using motion::FollowStatus;
    using guantrain::math::radiansToDegrees;
    const auto publish = config_.publishTelemetry;
    const auto finish = [&](FollowStatus status) {
        const bool stopped = motors_.stop();
        if (publish) publish("turn.status", static_cast<int>(stopped ? status : FollowStatus::OutputFailed),
                             pros::millis());
    };
    if (timeout <= 0 || !std::isfinite(request.headingDegrees) ||
        (request.targetPoint && !validPose(*request.targetPoint)) ||
        !std::isfinite(request.maxSpeed) || request.maxSpeed <= 0 ||
        !std::isfinite(request.minSpeed) || !std::isfinite(request.earlyExitRange) || request.earlyExitRange < 0) {
        finish(FollowStatus::InvalidInput);
        return;
    }
    const auto initialPose = getPose();
    if (!localizationReady_.load() || !validPose(initialPose)) {
        finish(FollowStatus::InvalidPose);
        return;
    }
    const auto headingToPoint = [&](lemlib::Pose pose, double previous) {
        const double dx = static_cast<double>(request.targetPoint->x) - pose.x;
        const double dy = static_cast<double>(request.targetPoint->y) - pose.y;
        if (dx == 0 && dy == 0) return previous;
        return radiansToDegrees(std::atan2(dx, dy)) + (request.forwards ? 0 : 180);
    };
    double goalHeading = request.targetPoint ? headingToPoint(initialPose, initialPose.theta) : request.headingDegrees;
    const double initialTravel = directedAngle(goalHeading - initialPose.theta, request.direction);
    const double direction = initialTravel < 0 ? -1 : 1;
    const auto& tuning = config_.turnMove;
    const double cap = motion::MotorDrive::maxVoltage * std::min(request.maxSpeed, 127.0) / 127;
    const double floor = motion::MotorDrive::maxVoltage * std::min(std::abs(request.minSpeed),
                                                                  std::min(request.maxSpeed, 127.0)) / 127;
    const double exitRange = floor > 0 ? std::max(tuning.positionToleranceDeg, request.earlyExitRange)
                                       : tuning.positionToleranceDeg;
    if (std::abs(initialTravel) <= exitRange) {
        finish(FollowStatus::Completed);
        return;
    }

    const bool leftLocked = request.lockedSide == lemlib::DriveSide::LEFT;
    const bool rightLocked = request.lockedSide == lemlib::DriveSide::RIGHT;
    const auto limits = driveLimits();
    const double inPerDegree = guantrain::math::degreesToRadians(1) * limits.track_width_in /
                               (request.lockedSide ? 1 : 2);
    const std::array wheelTravel{leftLocked ? 0.0 : inPerDegree, rightLocked ? 0.0 : -inPerDegree};
    std::array<motion::WheelFeedforward, 2> gains{};
    std::optional<motion::MotionProfile> profile;
    if (tuning.useMotionProfile) {
        const auto& motorConfig = motors_.configSI();
        gains = {motion::WheelFeedforward::fromSI(motorConfig.leftFeedforward),
                 motion::WheelFeedforward::fromSI(motorConfig.rightFeedforward)};
        const double staticVoltage = std::max(leftLocked ? 0 : gains[0].kS, rightLocked ? 0 : gains[1].kS);
        if (cap <= staticVoltage) {
            finish(FollowStatus::InvalidInput);
            return;
        }
        const double budget = cap - std::min(cap * tuning.feedbackVoltageReserveFraction,
                                             (cap - staticVoltage) * 0.5);
        const motion::ProfileLimits profileLimits{
            std::min(tuning.maxVelocityDegPerSecond, limits.max_wheel_speed_ips / inPerDegree),
            std::min(tuning.maxAccelerationDegPerSecondSquared, limits.max_wheel_acceleration_ips2 / inPerDegree),
            tuning.maxBrakingDegPerSecondSquared, tuning.accelerationRampSeconds};
        const auto activeGains = std::span{gains}.subspan(leftLocked ? 1 : 0, request.lockedSide ? 1 : gains.size());
        profile = motion::makeMotionProfile(std::abs(initialTravel), profileLimits, budget, inPerDegree, activeGains);
        if (!profile) {
            finish(FollowStatus::InvalidInput);
            return;
        }
    }
    if (request.lockedSide && !motors_.holdSwingSide(leftLocked)) {
        finish(FollowStatus::OutputFailed);
        return;
    }

    const auto started = pros::millis();
    auto tick = started, previousTime = started, lastTelemetry = started - 50;
    double previousHeading = initialPose.theta, travel = 0, goalTravel = initialTravel;
    double measuredRate = 0, integralVolts = 0;
    bool referenceFinished = !profile;
    motion::EndpointSettle settling;
    auto status = FollowStatus::Cancelled;
    if (publish) publish("turn.status", static_cast<int>(FollowStatus::Running), started);
    while (!profiledCancel_.load() && !shutdown_.load()) {
        const auto now = pros::millis();
        const auto elapsedMs = now - previousTime;
        if (now - started >= static_cast<std::uint32_t>(timeout) || elapsedMs > 100) {
            status = FollowStatus::TimedOut;
            break;
        }
        if (elapsedMs == 0) { guantrain::detail::waitForNextTick(tick, 10); continue; }
        const auto pose = getPose();
        if (!localizationReady_.load() || !validPose(pose)) {
            status = FollowStatus::InvalidPose;
            break;
        }
        const double dt = elapsedMs / 1000.0;
        const double delta = std::remainder(static_cast<double>(pose.theta) - previousHeading, 360.0);
        travel += delta;
        measuredRate += dt / (tuning.rateFilterSeconds + dt) * (delta / dt - measuredRate);
        profiledProgress_.store(std::abs(travel));
        if (request.targetPoint) {
            const double heading = headingToPoint(pose, goalHeading);
            goalTravel += std::remainder(heading - goalHeading, 360.0);
            goalHeading = heading;
        }
        const double remaining = goalTravel - travel;
        const bool inTolerance = std::abs(remaining) <= tuning.positionToleranceDeg;
        if (floor > 0 && (std::abs(remaining) <= exitRange || direction * remaining <= 0)) {
            status = FollowStatus::EarlyExit;
            break;
        }
        const double time = (now - started) / 1000.0;
        motion::ProfileReference reference;
        if (profile) {
            referenceFinished = referenceFinished || time >= profile->duration() || direction * remaining <= exitRange;
            reference = profile->sample(referenceFinished ? profile->duration() : time);
        }
        const bool wasBraking = settling.braking;
        if (referenceFinished) {
            settling.update(std::abs(remaining), tuning.positionToleranceDeg,
                            std::abs(measuredRate) <= tuning.settleSpeedDegPerSecond, elapsedMs);
        }
        if (settling.finished(tuning.settleTimeMs)) {
            status = FollowStatus::Completed;
            break;
        }

        const double error = profile ? goalTravel * (reference.position / std::abs(initialTravel)) - travel : remaining;
        const double pd = angularPid_.kP * error + angularPid_.kD * (direction * reference.velocity - measuredRate);
        const auto brake = profile && floor == 0
            ? motion::approachBrake(remaining, measuredRate, tuning.settleSpeedDegPerSecond, tuning.approachBrake)
            : std::nullopt;
        std::array<double, 2> ff{};
        const double frictionScale = referenceFinished ? motion::endpointFrictionScale(
            remaining, tuning.positionToleranceDeg, measuredRate * inPerDegree, 1) : 0;
        for (std::size_t side = 0; side < ff.size(); ++side) {
            if (wheelTravel[side] == 0) continue;
            ff[side] = motion::pointFeedforward(gains[side], direction * reference.velocity * wheelTravel[side],
                direction * reference.acceleration * wheelTravel[side], 1);
            ff[side] += std::copysign(1.0, wheelTravel[side]) * gains[side].kS * frictionScale;
        }
        const double peakFeedforwardVolts = std::max(std::abs(ff[0]), std::abs(ff[1]));
        const double headroom = std::max(0.0, cap - peakFeedforwardVolts);
        const double integralScale = brake ? 1 - brake->blend : 1;
        integralVolts = inTolerance || settling.braking ? 0 : motion::integrateErrorVoltage(
            integralVolts, error, angularPid_, dt, integralScale, tuning.maxIntegralVolts,
            pd + integralScale * integralVolts, headroom);
        std::array<double, 2> command{};
        for (std::size_t side = 0; side < command.size(); ++side) {
            if (settling.braking || wheelTravel[side] == 0) continue;
            const double sign = side == 0 ? 1 : -1;
            double volts = ff[side] + sign * (pd + integralScale * integralVolts);
            if (brake) volts = motion::limitApproachVoltage(volts, gains[side], *brake, wheelTravel[side], 1);
            command[side] = std::clamp(volts, -cap, cap);
            if (floor > 0) {
                const double turnSign = sign * direction;
                command[side] = turnSign * std::max(turnSign * command[side], floor);
            }
        }
        if (profiledCancel_.load()) break;
        const bool outputOk = settling.braking ? wasBraking || motors_.brake()
                                              : motors_.writeVoltage(command[0], command[1]);
        if (!outputOk) {
            status = FollowStatus::OutputFailed;
            break;
        }
        if (publish && now - lastTelemetry >= 50) {
            lastTelemetry = now;
            publish("turn.heading_error_deg", remaining, now);
            publish("turn.measured_rate_degps", measuredRate, now);
            if (profile) {
                publish("turn.reference_rate_degps", direction * reference.velocity, now);
                publish("turn.peak_feedforward_volts", peakFeedforwardVolts, now);
            }
            publish("turn.left_command_volts", command[0], now);
            publish("turn.right_command_volts", command[1], now);
        }
        previousTime = now;
        previousHeading = pose.theta;
        guantrain::detail::waitForNextTick(tick, 10);
    }
    finish(status);
}

} // namespace guantrain
