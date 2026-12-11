#include "guantrain/chassis/controllers/pointMove.hpp"

namespace guantrain::motion {
namespace {
constexpr double pi = 3.14159265358979323846;
double wrap(double radians) { return std::remainder(radians, 2 * pi); }
}

PointMoveStep PointMovePlan::step(PointMoveState state, PointObservation pose, std::uint32_t elapsedMs) const {
    const double dt = elapsedMs / 1000.0;
    const double direction = forwards ? 1 : -1;
    const double progress = (pose.x - startX) * ux + (pose.y - startY) * uy;
    const double cross = ux * (pose.y - startY) - uy * (pose.x - startX);
    const double remaining = std::hypot(x - pose.x, y - pose.y);
    // Filter the projected velocity to damp braking without amplifying odometry jitter.
    const double rawVelocity = (progress - state.previousProgress) / dt;
    state.measuredVelocity += dt / (tuning.velocityFilterSeconds + dt) * (rawVelocity - state.measuredVelocity);
    const double targetBearing = state.aligned ? bearing : std::atan2(x - pose.x, y - pose.y);
    const double headingError = wrap(targetBearing + (forwards ? 0 : pi) - pose.theta) * 180 / pi;
    const bool atTarget = remaining <= tuning.positionToleranceIn;
    const bool insideExitRange = earlyExitRange > 0 && remaining <= earlyExitRange;
    const bool pastEndpoint = minDriveVolts > 0 && (atTarget || progress >= length);
    if (insideExitRange || pastEndpoint)
        return {state, {}, progress, remaining, headingError, 0, 0, true};

    if (!state.aligned) {
        const double headingRateRad = wrap(pose.theta - state.previousHeading) / dt;
        const double headingRate = headingRateRad * 180 / pi;
        state.measuredHeadingRate += dt / (0.03 + dt) * (headingRate - state.measuredHeadingRate);
        // Aim inside the arrival radius before handing off to the straight drive.
        const double arrivalRadius = std::max(tuning.positionToleranceIn, earlyExitRange);
        const double alignmentToleranceDeg = std::min(5.0, std::atan2(arrivalRadius, remaining) * 180 / pi);
        constexpr double alignmentSettleRateDegPerSecond = 8;
        if (!atTarget && (std::abs(headingError) > alignmentToleranceDeg ||
                          std::abs(state.measuredHeadingRate) > alignmentSettleRateDegPerSecond)) {
            const double headingPd = angularPid.kP * headingError - angularPid.kD * state.measuredHeadingRate;
            const double turnCap = std::min(cap, tuning.maxHeadingVolts);
            state.headingIntegralVolts = integrateErrorVoltage(state.headingIntegralVolts, headingError,
                angularPid, dt, 1, tuning.maxIntegralVolts, headingPd + state.headingIntegralVolts, turnCap);
            const double headingFeedback = headingPd + state.headingIntegralVolts;
            const double turnWheelSpeed = std::abs(headingRateRad) * trackWidthIn / 2;
            const double alignmentFriction = headingFeedback == 0 ? 0 : std::copysign(
                std::max(0.0, 1.0 - turnWheelSpeed / tuning.staticFadeIps), headingFeedback);
            const double leftCommand = std::clamp(headingFeedback + left.kS * alignmentFriction, -turnCap, turnCap);
            const double rightCommand = std::clamp(-headingFeedback - right.kS * alignmentFriction, -turnCap, turnCap);
            state.previousProgress = progress;
            state.previousHeading = pose.theta;
            return {state, {}, progress, remaining, headingError, leftCommand, rightCommand, false};
        }
        state.aligned = true;
        state.headingIntegralVolts = 0;
    }

    if (profile) {
        state.profileTime = std::min(profile->duration(), state.profileTime + dt);
        // If odometry reaches the target early, stop advancing the reference and
        // damp the measured motion. Keep correcting if the robot slides past it.
        if (atTarget || (progress >= length && std::abs(cross) <= tuning.positionToleranceIn))
            state.profileTime = profile->duration();
    }
    const auto reference = profile ? profile->sample(state.profileTime) : ProfileReference{length};
    const bool correctingEndpoint = !profile || state.profileTime >= profile->duration();
    if (correctingEndpoint) {
        state.settling.update(remaining, tuning.positionToleranceIn,
                              std::abs(state.measuredVelocity) <= tuning.settleSpeedIps, elapsedMs);
    }
    if (state.settling.finished(tuning.settleTimeMs))
        return {state, reference, progress, remaining, headingError, 0, 0, true};
    if (state.settling.braking) {
        state.distanceIntegralVolts = 0;
        state.previousProgress = progress;
        return {state, reference, progress, remaining, headingError, 0, 0, false};
    }

    std::optional<ApproachBrake> brake;
    if (profile && minDriveVolts == 0) {
        double distanceToStop = length - progress;
        if (earlyExitRange > std::abs(cross) && distanceToStop > 0) {
            // Brake for the near edge of the exit radius along this line of travel.
            distanceToStop -= std::sqrt((earlyExitRange - cross) * (earlyExitRange + cross));
        }
        brake = approachBrake(distanceToStop, state.measuredVelocity, tuning.settleSpeedIps, tuning.approachBrake);
    }
    const double distanceError = reference.position - progress;
    const double distancePd = lateralPid.kP * distanceError + lateralPid.kD * (reference.velocity - state.measuredVelocity);
    const double integralScale = brake ? 1 - brake->blend : 1;
    state.distanceIntegralVolts = !atTarget ? integrateErrorVoltage(
        state.distanceIntegralVolts, distanceError, lateralPid, dt, integralScale, tuning.maxIntegralVolts,
        distancePd + integralScale * state.distanceIntegralVolts, std::min(cap, tuning.maxDistanceFeedbackVolts)) : 0;
    const double distanceFeedback = std::clamp(
        direction * (distancePd + integralScale * state.distanceIntegralVolts),
        -tuning.maxDistanceFeedbackVolts, tuning.maxDistanceFeedbackVolts);
    // Near rest, a small endpoint error may need more voltage than feedback alone
    // supplies. Fade the static compensation as the wheels start moving.
    const double endpointFriction = profile && correctingEndpoint && lateralPid.kP > 0
        ? endpointFrictionScale(direction * distanceError, tuning.positionToleranceIn,
                                state.measuredVelocity, tuning.staticFadeIps) : 0;
    const double leftFeedforward = pointFeedforward(left, direction * reference.velocity,
        direction * reference.acceleration, tuning.staticFadeIps);
    const double rightFeedforward = pointFeedforward(right, direction * reference.velocity,
        direction * reference.acceleration, tuning.staticFadeIps);
    double leftVolts = leftFeedforward + left.kS * endpointFriction + distanceFeedback;
    double rightVolts = rightFeedforward + right.kS * endpointFriction + distanceFeedback;
    if (brake) {
        // Reduce both sides by the same voltage to preserve feedforward balance.
        const double sign = std::copysign(1.0, direction * brake->velocity);
        const double leftLimit = limitApproachVoltage(leftVolts, left, *brake, direction, tuning.staticFadeIps);
        const double rightLimit = limitApproachVoltage(rightVolts, right, *brake, direction, tuning.staticFadeIps);
        const double reduction = sign * std::max(sign * (leftVolts - leftLimit), sign * (rightVolts - rightLimit));
        leftVolts -= reduction;
        rightVolts -= reduction;
    }
    // Scale both sides together when the requested voltage saturates.
    const double scale = std::max(1.0, std::max(std::abs(leftVolts), std::abs(rightVolts)) / cap);
    double leftCommand = leftVolts / scale, rightCommand = rightVolts / scale;
    if (minDriveVolts > 0) {
        // Preserve the drive floor and the feedforward difference that fits within the voltage cap.
        const double drive = direction *
            std::clamp(direction * (leftCommand + rightCommand) / 2, minDriveVolts, cap);
        const double differenceLimit = cap - std::abs(drive);
        const double difference = std::clamp((leftCommand - rightCommand) / 2, -differenceLimit, differenceLimit);
        leftCommand = drive + difference;
        rightCommand = drive - difference;
    }
    state.previousProgress = progress;
    return {state, reference, progress, remaining, headingError, leftCommand, rightCommand, false,
            (leftFeedforward + rightFeedforward) / 2, distanceFeedback};
}
} // namespace guantrain::motion
