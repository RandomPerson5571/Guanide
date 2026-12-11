#include "guantrain/chassis/guanTrain.hpp"
#include "internal.hpp"
#include "guantrain/chassis/trajectory/trajectoryProvider.hpp"

#include "guantrain/chassis/controllers/ltvLqr.hpp"
#include "guantrain/util/competition.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace guantrain {

using namespace guantrain::detail;
using motion::Pose;

namespace {
bool validOptions(const TrajectoryFollowOptions& options) {
    return std::isfinite(options.periodSeconds) && options.periodSeconds >= 0.001 &&
           options.periodSeconds <= 0.1 && std::isfinite(options.timeoutSeconds) && options.timeoutSeconds > 0 &&
           options.timeoutSeconds <=
               static_cast<std::uint32_t>(std::numeric_limits<std::int32_t>::max()) / 1000.0 &&
           std::isfinite(options.positionToleranceIn) && options.positionToleranceIn >= 0 &&
           std::isfinite(options.headingToleranceDeg) && options.headingToleranceDeg >= 0 &&
           std::isfinite(options.endpointCorrectionSeconds) && options.endpointCorrectionSeconds >= 0 &&
           std::isfinite(options.earlyExitRange) && options.earlyExitRange >= 0 &&
           std::isfinite(options.settleSeconds) && options.settleSeconds >= 0 &&
           motion::validWheelFeedback(options.wheelFeedback);
}

bool trajectoryEnabled(const TrajectoryFollowOptions& options) {
    if (options.runInDriverControl)
        return !pros::competition::is_disabled() && !pros::competition::is_autonomous();
    return guantrain::autonomousEnabled();
}

motion::Velocity correctEndpoint(const Pose& pose, const Pose& goal, const motion::DriveLimits& limits,
                                  bool positionReached, bool reverse) {
    constexpr double maxSpeed = guantrain::math::inchesToMeters(6);
    constexpr double maxYawRate = guantrain::math::degreesToRadians(60);
    const double dx = goal.x - pose.x, dy = goal.y - pose.y;
    const double bearing = std::atan2(dy, dx) + (reverse ? guantrain::math::pi : 0);
    const double headingError = motion::wrapAngle((positionReached ? goal.theta : bearing) - pose.theta);
    double yawRate = std::clamp(2.5 * headingError, -maxYawRate, maxYawRate);
    if (positionReached && yawRate != 0) {
        // At the final heading, request enough wheel speed to engage static feedforward.
        const double minYawRate = std::min(maxYawRate, 2 * guantrain::math::metersPerInch / limits.track_width_m);
        yawRate = std::copysign(std::max(minYawRate, std::abs(yawRate)), yawRate);
    }
    const double speed = positionReached ? 0 : std::min(maxSpeed, 2.5 * std::hypot(dx, dy)) *
                                               std::max(0.0, std::cos(headingError));
    return {reverse ? -speed : speed, yawRate};
}

double voltageLimitedScale(const motion::WheelFeedforwardSI& gains, double peakSpeed, double acceleration) {
    const double budget = motion::MotorDrive::trajectoryFeedforwardVoltage - gains.kS;
    const double speedVolts = gains.kV * peakSpeed;
    const double accelerationVolts = gains.kA * std::abs(acceleration);
    if (speedVolts + accelerationVolts == 0) return 1;
    if (budget <= 0) return 0;
    if (speedVolts + accelerationVolts <= budget) return 1;
    // Slowing the path by s scales speed by s and acceleration by s².
    return 2 * budget / (speedVolts + std::sqrt(speedVolts * speedVolts + 4 * accelerationVolts * budget));
}

// The caller has already validated the trajectory and its wheel-speed scale.
double limitReferenceScale(const motion::Trajectory& trajectory, double scale,
                           const motion::DriveLimits& limits, const motion::MotorDriveConfigSI& motors,
                           bool usePlannedAcceleration) {
    auto previous = motion::toWheelVelocity(motion::trajectorySampleToSI(trajectory.samples.front()).velocity,
                                            limits.track_width_m);
    for (std::size_t i = 1; i < trajectory.samples.size(); ++i) {
        const auto& current = trajectory.samples[i];
        const auto wheels = motion::toWheelVelocity(motion::trajectorySampleToSI(current).velocity,
                                                    limits.track_width_m);
        const double dt = current.time_s - trajectory.samples[i - 1].time_s;
        double leftAcceleration = std::abs((wheels.left - previous.left) / dt);
        double rightAcceleration = std::abs((wheels.right - previous.right) / dt);
        if (usePlannedAcceleration) {
            for (const auto* sample : {&trajectory.samples[i - 1], &current}) {
                if (!sample->wheelAcceleration) continue;
                const auto& acceleration = *sample->wheelAcceleration;
                leftAcceleration = std::max(leftAcceleration, guantrain::math::inchesToMeters(std::abs(acceleration.left)));
                rightAcceleration = std::max(rightAcceleration, guantrain::math::inchesToMeters(std::abs(acceleration.right)));
            }
        }
        const double peakAcceleration = std::max(leftAcceleration, rightAcceleration);
        if (peakAcceleration > 0) {
            scale = std::min(scale, std::sqrt(limits.max_wheel_acceleration_mps2 / peakAcceleration));
        }
        if (motors.useFeedforward) {
            scale = std::min({scale,
                voltageLimitedScale(motors.leftFeedforward, std::max(std::abs(previous.left), std::abs(wheels.left)),
                                    leftAcceleration),
                voltageLimitedScale(motors.rightFeedforward, std::max(std::abs(previous.right), std::abs(wheels.right)),
                                    rightAcceleration)});
        }
        previous = wheels;
    }
    return scale;
}
} // namespace

motion::FollowResult GuanTrain::followLtvLqr(const motion::Trajectory& trajectory,
    motion::LtvConfig config, TrajectoryFollowOptions options, bool async) {
    return ltv(trajectory, config, std::move(options), async);
}

motion::FollowResult GuanTrain::followBezier(const motion::CubicBezierPath& path,
    motion::LtvConfig config, TrajectoryFollowOptions options, bool async) {
    auto controller = std::make_shared<motion::LtvController>(options.periodSeconds, config,
                                                            driveLimits().max_wheel_speed_ips);
    return executeTrajectory(path, std::move(controller), std::move(options), async);
}

motion::FollowResult GuanTrain::ltv(const motion::Trajectory& trajectory,
    motion::LtvConfig config, TrajectoryFollowOptions options, bool async) {
    return executeTrajectory(trajectory,
        std::make_shared<motion::LtvController>(options.periodSeconds, config,
                                              motors_.limits().max_wheel_speed_ips),
        std::move(options), async);
}

template <class Path>
motion::FollowResult GuanTrain::executeTrajectory(const Path& trajectory,
    std::shared_ptr<motion::LtvController> controller,
    TrajectoryFollowOptions options, bool async) {
    if (async) {
        // Publish ownership and pending work under one lock so an immediate wait
        // sees the trajectory even before the worker gets scheduled. Own a copy
        // of the path/options; callers may pass temporary generated trajectories.
        Lock lock(controlMutex_);
        stopLocked();
        if (!motionTask_ || !localizationReady_.load()) {
            trajectoryResult_ = {};
            return trajectoryResult_;
        }
        advancedActive_.store(true);
        owner_ = Owner::LtvLqr;
        const auto token = generation_;
        trajectoryResult_ = {};
        trajectoryResult_.status = motion::FollowStatus::Running;
        pendingTrajectory_ = [this, trajectory, controller, options = std::move(options), token]() mutable {
            runTrajectory(trajectory, controller, std::move(options), token);
        };
        return trajectoryResult_;
    }
    const auto token = beginTrajectory();
    return runTrajectory(trajectory, controller, std::move(options), token);
}

motion::FollowResult GuanTrain::runTrajectory(const motion::CubicBezierPath& path,
    std::shared_ptr<motion::LtvController> controller,
    TrajectoryFollowOptions options, std::uint32_t token) {
    if (!localizationReady_.load() || !validOptions(options) || !controller->valid())
        return finishTrajectory(token, {});

    const auto limits = driveLimits();
    motion::TrajectoryConstraints constraints;
    constraints.trackWidth = limits.track_width_in;
    constraints.maxVelocity = constraints.maxWheelVelocity = limits.max_wheel_speed_ips;
    constraints.samplePeriod = std::max(0.005, options.periodSeconds);

    const auto& motors = motors_.configSI();
    std::optional<motion::BezierVoltageLimits> voltage;
    double wheelAcceleration = limits.max_wheel_acceleration_ips2;
    if (motors.useFeedforward) {
        // Match the planner's default budget to leave room for feedback.
        voltage = motion::BezierVoltageLimits{motion::WheelFeedforward::fromSI(motors.leftFeedforward),
            motion::WheelFeedforward::fromSI(motors.rightFeedforward), 0.75 * motion::MotorDrive::maxVoltage};
        // The planner needs a finite acceleration envelope. Its voltage model
        // tightens this from-rest limit further as wheel speed increases.
        const auto accelerationFromRest = [budget = voltage->maxReferenceVolts](motion::WheelFeedforward gains) {
            return (budget - gains.kS) / gains.kA;
        };
        wheelAcceleration = std::min({wheelAcceleration, accelerationFromRest(voltage->left),
                                      accelerationFromRest(voltage->right)});
    }
    if (wheelAcceleration == std::numeric_limits<double>::infinity()) {
        wheelAcceleration = constraints.maxAcceleration;
    }
    constraints.maxAcceleration = constraints.maxDeceleration = wheelAcceleration;
    auto trajectory = motion::BezierTrajectoryProvider(path, constraints, wheelAcceleration, voltage).generate();
    return runTrajectory(trajectory, std::move(controller), std::move(options), token);
}

motion::FollowResult GuanTrain::runTrajectory(const motion::Trajectory& trajectory,
    std::shared_ptr<motion::LtvController> controller,
    TrajectoryFollowOptions options, std::uint32_t token) {
    motion::FollowResult result;
    {
        Lock lock(controlMutex_);
        if (generation_ != token) {
            result.status = motion::FollowStatus::Cancelled;
            return result;
        }
        if (config_.publishTelemetry)
            config_.publishTelemetry("trajectory.status", static_cast<int>(motion::FollowStatus::Running),
                                     pros::millis());
    }
    // Acquire ownership before validation so even a rejected replacement motion
    // cancels the old one. Every exit goes through generation-aware cleanup.
    const auto limits = driveLimitsSI();
    double scale = trajectory.speedScale(options.speedScale, limits);
    if (!validOptions(options) || scale == 0 || !localizationReady_.load() ||
        !controller->valid() || (!trajectory.events.empty() && !options.onEvent) ||
        (!motors_.configSI().useFeedforward &&
         (options.wheelOutput == motion::WheelOutputMode::FeedforwardVoltage ||
          options.wheelOutput == motion::WheelOutputMode::FeedforwardPlusP))) {
        return finishTrajectory(token, result);
    }
    scale = limitReferenceScale(trajectory, scale, limits, motors_.configSI(),
                                options.usePlannedWheelAcceleration);
    if (!std::isfinite(scale) || scale <= 0) return finishTrajectory(token, result);
    const auto start = pros::millis();
    auto previousMs = start;
    auto tick = start;
    const auto periodMs = static_cast<std::uint32_t>(std::lround(options.periodSeconds * 1000));
    auto lastTelemetry = start - 100;
    auto lastWheelTelemetry = start - options.wheelTelemetryPeriodMs;
    auto initialVelocity = motion::trajectorySampleToSI(trajectory.samples.front()).velocity;
    initialVelocity.v *= scale;
    initialVelocity.omega *= scale;
    auto previousReference = motion::toWheelVelocity(initialVelocity, limits.track_width_m);
    motion::WheelAcceleration referenceAcceleration{};
    const auto endpoint = motion::trajectorySampleToSI(trajectory.samples.back());
    bool correctingEndpoint = false;
    bool reverseEndpointApproach = false;
    std::optional<std::uint32_t> settledSince;
    std::vector<bool> fired(trajectory.events.size());
    std::size_t firstPending = 0;
    result.events_pending = trajectory.events.size();
    double leftSquareError = 0, rightSquareError = 0;
    while (true) {
        const auto now = pros::millis();
        result.elapsed_s = (now - start) / 1000.0;
        if ((options.cancel && options.cancel()) || !trajectoryEnabled(options)) {
            result.status = motion::FollowStatus::Cancelled;
            break;
        }
        const Pose pose = motion::fromLemLibPose(getPose(true, true), true, true);
        if (!localizationReady_.load() || !motion::isFinite(pose)) {
            result.status = motion::FollowStatus::InvalidPose;
            break;
        }
        result.final_x_error_in = guantrain::math::metersToInches(pose.x - endpoint.pose.x);
        result.final_y_error_in = guantrain::math::metersToInches(pose.y - endpoint.pose.y);
        result.position_error_in = std::hypot(result.final_x_error_in, result.final_y_error_in);
        result.heading_error_deg = std::abs(motion::wrapAngle(pose.theta - endpoint.pose.theta)) * 180 / 3.141592653589793;
        const double time = result.elapsed_s * scale;
        auto reference = sampleTrajectory(trajectory.view(), time);
        reference.velocity.v *= scale;
        reference.velocity.omega *= scale;
        const auto referenceSI = motion::trajectorySampleToSI(reference);
        const double trackingErrorIn = guantrain::math::metersToInches(
            std::hypot(pose.x - referenceSI.pose.x, pose.y - referenceSI.pose.y));
        result.peak_position_error_in = std::max(result.peak_position_error_in, trackingErrorIn);
        const double crossTrackIn = guantrain::math::metersToInches(
            -(pose.x - referenceSI.pose.x) * std::sin(referenceSI.pose.theta) +
             (pose.y - referenceSI.pose.y) * std::cos(referenceSI.pose.theta));
        result.peak_cross_track_error_in = std::max(result.peak_cross_track_error_in, std::abs(crossTrackIn));
        if (result.elapsed_s >= options.timeoutSeconds) {
            result.status = motion::FollowStatus::TimedOut;
            break;
        }
        if ((options.earlyExitRange > 0 && result.position_error_in <= options.earlyExitRange) ||
            (options.exitWhen && options.exitWhen())) {
            result.status = motion::FollowStatus::EarlyExit;
            break;
        }
        if (firstPending < fired.size() && trajectory.events[firstPending].timeSeconds <= time) {
            Lock lock(controlMutex_);
            if (generation_ != token || !trajectoryEnabled(options)) {
                result.status = motion::FollowStatus::Cancelled;
                break;
            }
            for (auto i = firstPending; i < fired.size() && trajectory.events[i].timeSeconds <= time; ++i) {
                const auto& event = trajectory.events[i];
                if (fired[i]) continue;
                if (event.arrivalRadiusIn > 0 && std::hypot(
                    guantrain::math::metersToInches(pose.x) - event.waypoint.xIn,
                    guantrain::math::metersToInches(pose.y) - event.waypoint.yIn) > event.arrivalRadiusIn) continue;
                if (options.onEvent(event)) {
                    fired[i] = true;
                    ++result.events_fired;
                    --result.events_pending;
                }
            }
            while (firstPending < fired.size() && fired[firstPending]) ++firstPending;
        }
        const bool positionReached = result.position_error_in <= options.positionToleranceIn;
        bool holdingEndpoint = false;
        if (time >= endpoint.time_s) {
            if (positionReached && result.heading_error_deg <= options.headingToleranceDeg) {
                if (!settledSince) settledSince = now;
                if ((now - *settledSince) / 1000.0 >= options.settleSeconds) {
                    result.status = motion::FollowStatus::Completed;
                    break;
                }
                holdingEndpoint = true;
                correctingEndpoint = false;
            } else {
                settledSince.reset();
                if (options.endpointCorrectionSeconds == 0 ||
                    result.elapsed_s >= endpoint.time_s / scale + options.endpointCorrectionSeconds) {
                    result.status = motion::FollowStatus::EndError;
                    break;
                }
                if (!correctingEndpoint) {
                    const double goalBearing = std::atan2(endpoint.pose.y - pose.y, endpoint.pose.x - pose.x);
                    reverseEndpointApproach = std::abs(motion::wrapAngle(goalBearing - pose.theta)) > guantrain::math::pi / 2;
                    correctingEndpoint = true;
                }
            }
        }
        motion::Velocity velocity{};
        if (correctingEndpoint) {
            velocity = correctEndpoint(pose, endpoint.pose, limits, positionReached, reverseEndpointApproach);
        } else if (!holdingEndpoint) {
            velocity = controller->calculate(pose, reference);
        }
        double deltaSeconds =
            result.elapsed_s == 0 ? options.periodSeconds : (now - previousMs) / 1000.0;
        if (deltaSeconds <= 0) {
            deltaSeconds = options.periodSeconds;
        }
        if (!motion::isFinite(velocity)) {
            result.status = motion::FollowStatus::InvalidInput;
            break;
        }
        auto wheels = motion::toWheelVelocity(velocity, limits.track_width_m);
        auto referenceWheels = motion::toWheelVelocity(referenceSI.velocity, limits.track_width_m);
        if (correctingEndpoint) {
            constexpr double endpointAcceleration = guantrain::math::inchesToMeters(30);
            referenceWheels = motion::slewWheelVelocity(wheels, previousReference,
                std::min(endpointAcceleration, limits.max_wheel_acceleration_mps2), deltaSeconds);
            wheels = referenceWheels;
        }
        if (holdingEndpoint) {
            referenceWheels = {};
            referenceAcceleration = {};
        } else if (!correctingEndpoint && options.usePlannedWheelAcceleration && reference.wheelAcceleration) {
            referenceAcceleration = {
                guantrain::math::inchesToMeters(reference.wheelAcceleration->left) * scale * scale,
                guantrain::math::inchesToMeters(reference.wheelAcceleration->right) * scale * scale};
        } else {
            // Interpolated spline samples can change their acceleration abruptly.
            constexpr double accelerationFilterSeconds = 0.04;
            const double blend = deltaSeconds / (accelerationFilterSeconds + deltaSeconds);
            referenceAcceleration.left += blend *
                ((referenceWheels.left - previousReference.left) / deltaSeconds - referenceAcceleration.left);
            referenceAcceleration.right += blend *
                ((referenceWheels.right - previousReference.right) / deltaSeconds - referenceAcceleration.right);
        }
        {
            Lock lock(controlMutex_);
            if (generation_ != token) {
                result.status = motion::FollowStatus::Cancelled;
                break;
            }
            // Recheck ownership under the same lock as the motor write. A driver
            // takeover between pose sampling and control calculation wins.
            motion::WheelOutputSample wheelOutput;
            const bool outputOk = holdingEndpoint ? motors_.stop()
                : motors_.writeTrajectorySI(wheels, referenceWheels, referenceAcceleration, deltaSeconds,
                                            options.wheelOutput, options.wheelFeedback, &wheelOutput);
            if (!outputOk) {
                result.status = motion::FollowStatus::OutputFailed;
                break;
            }
            if (!holdingEndpoint) {
                const double leftError = guantrain::math::metersToInches(wheelOutput.target.left - wheelOutput.measured.left);
                const double rightError = guantrain::math::metersToInches(wheelOutput.target.right - wheelOutput.measured.right);
                leftSquareError += leftError * leftError;
                rightSquareError += rightError * rightError;
                ++result.wheel_output_samples;
                result.voltage_limited_samples += wheelOutput.voltageLimited;
            }
            const auto emit = [&](const char* topic, double value) {
                config_.publishTelemetry(topic, value, now);
            };
            if (config_.publishTelemetry && now - lastTelemetry >= 100) {
                lastTelemetry = now;
                emit("trajectory.controller", 0); // LTV-LQR controller ID in existing logs.
                emit("trajectory.elapsed_s", result.elapsed_s);
                emit("trajectory.speed_scale", scale);
                emit("trajectory.reference_time_s", std::min(time, endpoint.time_s));
                emit("trajectory.endpoint_correction", correctingEndpoint);
                emit("trajectory.reference_x_m", referenceSI.pose.x);
                emit("trajectory.reference_y_m", referenceSI.pose.y);
                emit("trajectory.reference_heading_rad", referenceSI.pose.theta);
                emit("trajectory.reference_mps", referenceSI.velocity.v);
                emit("trajectory.reference_radps", referenceSI.velocity.omega);
                emit("trajectory.cross_track_error_in", crossTrackIn);
            }
            if (config_.publishTelemetry && !holdingEndpoint && options.wheelTelemetryPeriodMs &&
                now - lastWheelTelemetry >= options.wheelTelemetryPeriodMs) {
                lastWheelTelemetry = now;
                emit("trajectory.wheel_output_mode", static_cast<int>(options.wheelOutput));
                emit("trajectory.left_request_mps", wheelOutput.target.left);
                emit("trajectory.right_request_mps", wheelOutput.target.right);
                emit("trajectory.left_measured_mps", wheelOutput.measured.left);
                emit("trajectory.right_measured_mps", wheelOutput.measured.right);
                emit("trajectory.left_reference_accel_mps2", referenceAcceleration.left);
                emit("trajectory.right_reference_accel_mps2", referenceAcceleration.right);
                emit("trajectory.left_voltage_v", wheelOutput.leftVolts);
                emit("trajectory.right_voltage_v", wheelOutput.rightVolts);
                emit("trajectory.voltage_limited", wheelOutput.voltageLimited);
            }
        }
        previousReference = referenceWheels;
        ++result.lqr_updates;
        previousMs = now;
        waitForNextTick(tick, periodMs);
    }
    if (result.wheel_output_samples) {
        result.left_wheel_error_rms_ips = std::sqrt(leftSquareError / result.wheel_output_samples);
        result.right_wheel_error_rms_ips = std::sqrt(rightSquareError / result.wheel_output_samples);
    }
    return finishTrajectory(token, result);
}

motion::FollowResult GuanTrain::ltv(motion::LqrTrajectory path, motion::LtvConfig config,
                                             const motion::FollowOptions& options,
                                             motion::CancelRequested cancel, bool async) {
    motion::TrajectoryConstraints constraints;
    constraints.trackWidth = options.limits.track_width_in;
    constraints.maxWheelVelocity = options.limits.max_wheel_speed_ips;
    // Generated LQR headers carry wheel limits; planner-wide metadata can instead
    // be supplied with Trajectory::fromLqr.
    constraints.maxVelocity = constraints.maxAngularVelocity =
        constraints.maxCentripetalAcceleration = 1e9;
    TrajectoryFollowOptions follow;
    follow.periodSeconds = options.period_s;
    follow.timeoutSeconds = options.timeout_s;
    follow.positionToleranceIn = options.position_tolerance_in;
    follow.headingToleranceDeg = options.heading_tolerance_deg;
    follow.earlyExitRange = options.early_exit_range_in;
    follow.settleSeconds = options.settle_s;
    follow.endpointCorrectionSeconds = options.endpoint_correction_s;
    follow.exitWhen = options.exit_when;
    follow.cancel = std::move(cancel);
    return ltv(motion::Trajectory::fromLqr(path, constraints), config, std::move(follow), async);
}

} // namespace guantrain
