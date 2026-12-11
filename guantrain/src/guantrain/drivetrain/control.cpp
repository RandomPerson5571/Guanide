#include "guantrain/chassis/guanTrain.hpp"
#include "internal.hpp"

#include <cmath>

namespace guantrain {

using namespace guantrain::detail;

void GuanTrain::stopLocked() {
    // Increment even when already idle: tokens held by older followers must
    // become invalid before a new owner can issue a motor command.
    ++generation_;
    profiledCancel_.store(true);
    if (advancedActive_.load()) {
        trajectoryResult_.status = motion::FollowStatus::Cancelled;
        if (config_.publishTelemetry) {
            config_.publishTelemetry("trajectory.status", static_cast<int>(trajectoryResult_.status),
                                     pros::millis());
        }
    }
    advancedActive_.store(false);
    pendingTrajectory_ = {};
    for (auto& ticket : queue_) {
        ticket->done.store(true);
    }
    queue_.clear();
    // Raw LemLib is only called by our single worker. Reissue cancellation to
    // cover a worker dispatched just before cancellation acquired the lock.
    do {
        lemLib_.cancelAllMotions();
    } while (workerActive_.load());
    motors_.stop();
    owner_ = Owner::Idle;
}

void GuanTrain::cancelAllMotions() {
    Lock lock(controlMutex_);
    stopLocked();
}

void GuanTrain::cancelMotion() {
    Lock lock(controlMutex_);
    if (owner_ != Owner::LemLib) {
        stopLocked();
        return;
    }
    profiledCancel_.store(true);
    do {
        lemLib_.cancelMotion();
    } while (workerActive_.load());
}

GuanTrain::Owner GuanTrain::owner() {
    Lock lock(controlMutex_);
    return owner_;
}

void GuanTrain::submit(std::function<void()> motion, bool async, bool profiled) {
    // Tickets distinguish completion of this request from the queue becoming
    // empty. Cancellation releases synchronous callers by marking pending tickets.
    auto ticket = std::make_shared<MotionTicket>();
    ticket->motion = std::move(motion);
    ticket->profiled = profiled;
    {
        Lock lock(controlMutex_);
        if (!motionTask_ || !localizationReady_.load()) {
            return;
        }
        if (owner_ != Owner::LemLib) {
            stopLocked();
        }
        owner_ = Owner::LemLib;
        queue_.push_back(ticket);
    }
    if (!async) {
        while (!ticket->done.load() && !shutdown_.load()) {
            pros::delay(motionPollPeriodMs);
        }
    }
}

void GuanTrain::motionLoop() {
    while (!shutdown_.load()) {
        std::shared_ptr<MotionTicket> ticket;
        std::function<void()> trajectory;
        {
            Lock lock(controlMutex_);
            if (pendingTrajectory_) {
                trajectoryWorkerActive_.store(true);
                trajectory = std::move(pendingTrajectory_);
                pendingTrajectory_ = {};
            } else if (!queue_.empty()) {
                ticket = queue_.front();
                queue_.pop_front();
                profiledCancel_.store(false);
                profiledProgress_.store(0);
                profiledActive_.store(ticket->profiled);
                workerActive_.store(true);
            } else if (owner_ == Owner::LemLib) {
                owner_ = Owner::Idle;
            }
        }
        if (trajectory) {
            // Trajectory writes use generation checks rather than workerActive_:
            // stopLocked() can revoke ownership without waiting on this loop.
            trajectory();
            trajectoryWorkerActive_.store(false);
        } else if (ticket) {
            // Never hold controlMutex_ across a blocking LemLib call: stopLocked
            // must be able to request cancellation while the worker is running.
            ticket->motion();
            ticket->done.store(true);
            // A synchronous LemLib return acknowledges its final motor stop.
            workerActive_.store(false);
            profiledActive_.store(false);
        } else {
            pros::delay(motionPollPeriodMs);
        }
    }
}

bool GuanTrain::isInMotion() {
    Lock lock(controlMutex_);
    return workerActive_.load() || !queue_.empty() || advancedActive_.load() ||
           trajectoryWorkerActive_.load();
}

void GuanTrain::waitUntilDone() {
    while (isInMotion()) {
        pros::delay(motionPollPeriodMs);
    }
}

bool GuanTrain::waitUntilWithin(float x, float y, float distance, std::uint32_t timeoutMs) {
    if (!std::isfinite(x) || !std::isfinite(y) ||
        !std::isfinite(distance) || distance < 0) return false;

    const auto started = pros::millis();
    while (true) {
        const bool moving = isInMotion();
        if (!localizationReady_.load()) return false;
        const auto pose = getPose();
        if (!std::isfinite(pose.x) || !std::isfinite(pose.y)) return false;
        if (std::hypot(x - pose.x, y - pose.y) <= distance) return true;
        if (!moving || (timeoutMs != 0 && pros::millis() - started >= timeoutMs)) return false;
        pros::delay(motionPollPeriodMs);
    }
}

void GuanTrain::waitUntil(float distance) {
    while (isInMotion() && !workerActive_.load()) {
        pros::delay(motionPollPeriodMs);
    }
    if (profiledActive_.load()) {
        while (workerActive_.load() && profiledActive_.load() &&
               profiledProgress_.load() < distance) {
            pros::delay(motionPollPeriodMs);
        }
    } else if (workerActive_.load()) {
        lemLib_.waitUntil(distance);
    }
}

void GuanTrain::driver(const std::function<void()>& command) {
    Lock lock(controlMutex_);
    if (owner_ != Owner::Driver) {
        stopLocked();
        owner_ = Owner::Driver;
    }
    command();
}

std::uint32_t GuanTrain::beginTrajectory() {
    // A trajectory replaces queued work rather than joining the LemLib queue.
    Lock lock(controlMutex_);
    stopLocked();
    advancedActive_.store(true);
    trajectoryResult_ = {};
    trajectoryResult_.status = motion::FollowStatus::Running;
    owner_ = Owner::LtvLqr;
    return generation_;
}

motion::FollowResult GuanTrain::finishTrajectory(std::uint32_t token, motion::FollowResult result) {
    Lock lock(controlMutex_);
    // A preempted follower must never stop the new owner's motors.
    if (generation_ != token) {
        result.status = motion::FollowStatus::Cancelled;
        return result;
    }
    if (!motors_.stop()) {
        result.status = motion::FollowStatus::OutputFailed;
    }
    owner_ = Owner::Idle;
    trajectoryResult_ = result;
    if (config_.publishTelemetry) {
        const auto now = pros::millis();
        config_.publishTelemetry("trajectory.status", static_cast<int>(result.status), now);
        if (result.lqr_updates || result.status == motion::FollowStatus::EarlyExit) {
            config_.publishTelemetry("trajectory.peak_position_error_in", result.peak_position_error_in, now);
            config_.publishTelemetry("trajectory.peak_cross_track_error_in", result.peak_cross_track_error_in, now);
            config_.publishTelemetry("trajectory.final_position_error_in", result.position_error_in, now);
            config_.publishTelemetry("trajectory.final_heading_error_deg", result.heading_error_deg, now);
            config_.publishTelemetry("trajectory.final_x_error_in", result.final_x_error_in, now);
            config_.publishTelemetry("trajectory.final_y_error_in", result.final_y_error_in, now);
            config_.publishTelemetry("trajectory.left_wheel_error_rms_ips", result.left_wheel_error_rms_ips, now);
            config_.publishTelemetry("trajectory.right_wheel_error_rms_ips", result.right_wheel_error_rms_ips, now);
            config_.publishTelemetry("trajectory.voltage_limited_samples", result.voltage_limited_samples, now);
            config_.publishTelemetry("trajectory.wheel_output_samples", result.wheel_output_samples, now);
            config_.publishTelemetry("trajectory.events_fired", result.events_fired, now);
            config_.publishTelemetry("trajectory.events_pending", result.events_pending, now);
        }
    }
    advancedActive_.store(false);
    return result;
}

motion::FollowResult GuanTrain::trajectoryResult() {
    Lock lock(controlMutex_);
    return trajectoryResult_;
}

} // namespace guantrain
