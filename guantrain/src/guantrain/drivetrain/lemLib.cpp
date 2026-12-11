#include "guantrain/chassis/guanTrain.hpp"
#include "internal.hpp"

namespace guantrain {

using guantrain::detail::Lock;

// Direct wheel commands have their own owner so switching from joystick output
// resets the acceleration baseline. Periodic calls preserve the slew history.
bool GuanTrain::driveVelocity(double leftIps, double rightIps, double dtSeconds) {
    Lock lock(controlMutex_);
    if (owner_ != Owner::WheelVelocity) stopLocked();
    owner_ = Owner::WheelVelocity;
    const bool ok = motors_.writeVelocity({leftIps, rightIps}, dtSeconds);
    if (!ok || (leftIps == 0 && rightIps == 0)) owner_ = Owner::Idle;
    return ok;
}

// Driver input revokes motion ownership once per takeover.
void GuanTrain::tank(int left, int right, bool disableDriveCurve) {
    driver([&] { lemLib_.tank(left, right, disableDriveCurve); });
}

void GuanTrain::arcade(int throttle, int turn, bool disableDriveCurve, float desaturateBias) {
    driver([&] { lemLib_.arcade(throttle, turn, disableDriveCurve, desaturateBias); });
}

void GuanTrain::curvature(int throttle, int turn, bool disableDriveCurve) {
    driver([&] { lemLib_.curvature(throttle, turn, disableDriveCurve); });
}

void GuanTrain::stopDriver() {
    Lock lock(controlMutex_);
    if (owner_ == Owner::Driver) motors_.stop();
}

void GuanTrain::setBrakeMode(pros::motor_brake_mode_e_t mode) {
    Lock lock(controlMutex_);
    motors_.setBrakeMode(mode);
}

// The point controller and blocking LemLib calls share one queue worker.
// The caller's async flag controls ticket waiting.
void GuanTrain::moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params,
                            bool async) {
    submit([=, this] { runPointMove(x, y, timeout, params); }, async, true);
}

void GuanTrain::moveToPose(float x, float y, float theta, int timeout,
                           lemlib::MoveToPoseParams params, bool async) {
    submit([=, this] { lemLib_.moveToPose(x, y, theta, timeout, params, false); }, async);
}

void GuanTrain::turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params,
                            bool async) {
    const bool usePoseController = !config_.turnMove.useMotionProfile || config_.motors.useFeedforward;
    submit([=, this] {
        if (usePoseController) runTurn({.targetPoint = lemlib::Pose{x, y, 0}, .forwards = params.forwards,
            .direction = params.direction, .maxSpeed = static_cast<double>(params.maxSpeed),
            .minSpeed = static_cast<double>(params.minSpeed), .earlyExitRange = params.earlyExitRange}, timeout);
        else lemLib_.turnToPoint(x, y, timeout, params, false);
    }, async, usePoseController);
}

void GuanTrain::turnToHeading(float theta, int timeout, lemlib::TurnToHeadingParams params,
                              bool async) {
    const bool usePoseController = !config_.turnMove.useMotionProfile || config_.motors.useFeedforward;
    submit([=, this] {
        if (usePoseController) runTurn({.headingDegrees = theta, .direction = params.direction,
            .maxSpeed = static_cast<double>(params.maxSpeed), .minSpeed = static_cast<double>(params.minSpeed),
            .earlyExitRange = params.earlyExitRange}, timeout);
        else lemLib_.turnToHeading(theta, timeout, params, false);
    }, async, usePoseController);
}

void GuanTrain::swingToPoint(float x, float y, lemlib::DriveSide side, int timeout,
                             lemlib::SwingToPointParams params, bool async) {
    const bool usePoseController = !config_.turnMove.useMotionProfile || config_.motors.useFeedforward;
    submit([=, this] {
        if (usePoseController) runTurn({.targetPoint = lemlib::Pose{x, y, 0}, .lockedSide = side,
            .forwards = params.forwards, .direction = params.direction, .maxSpeed = params.maxSpeed,
            .minSpeed = params.minSpeed, .earlyExitRange = params.earlyExitRange}, timeout);
        else lemLib_.swingToPoint(x, y, side, timeout, params, false);
    }, async, usePoseController);
}

void GuanTrain::swingToHeading(float theta, lemlib::DriveSide side, int timeout,
                               lemlib::SwingToHeadingParams params, bool async) {
    const bool usePoseController = !config_.turnMove.useMotionProfile || config_.motors.useFeedforward;
    submit([=, this] {
        if (usePoseController) runTurn({.headingDegrees = theta, .lockedSide = side, .direction = params.direction,
            .maxSpeed = params.maxSpeed, .minSpeed = params.minSpeed, .earlyExitRange = params.earlyExitRange}, timeout);
        else lemLib_.swingToHeading(theta, side, timeout, params, false);
    }, async, usePoseController);
}

void GuanTrain::follow(const asset& path, float lookahead, int timeout, bool forwards, bool async) {
    submit([=, this] { lemLib_.follow(path, lookahead, timeout, forwards, false); }, async);
}

} // namespace guantrain
