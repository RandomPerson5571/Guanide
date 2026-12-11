#include "guantrain/chassis/guanTrain.hpp"
#include "internal.hpp"
#include "guantrain/util/math.hpp"

#include <cmath>
#include <stdexcept>

namespace guantrain {

using namespace guantrain::detail;

namespace {
pros::MotorGroup& requiredGroup(pros::MotorGroup* group) {
    if (!group) {
        throw std::invalid_argument("Missing drivetrain motor group");
    }
    return *group;
}

motion::VoltagePidGains voltagePid(lemlib::ControllerSettings settings) {
    for (double value : {settings.kP, settings.kI, settings.kD, settings.windupRange}) {
        if (!std::isfinite(value) || value < 0)
            throw std::invalid_argument("Invalid LemLib PID settings");
    }
    // LemLib uses motor power and sums/differences error once per 10 ms update.
    constexpr double voltsPerPower = motion::MotorDrive::maxVoltage / 127;
    constexpr double lemlibPeriodSeconds = 0.01;
    return {settings.kP * voltsPerPower, settings.kI * voltsPerPower / lemlibPeriodSeconds,
            settings.kD * voltsPerPower * lemlibPeriodSeconds, settings.windupRange};
}

motion::MotorDriveConfigSI checkedHardware(lemlib::Drivetrain drivetrain, GuanTrainConfigSI config) {
    // Both controller families drive the same motors, so geometry must agree
    // before either can acquire ownership. LemLib configuration uses inches.
    const bool missingHardware = !drivetrain.leftMotors || !drivetrain.rightMotors;
    const bool invalidGeometry = !std::isfinite(drivetrain.trackWidth) ||
                                 !std::isfinite(drivetrain.wheelDiameter) ||
                                 !std::isfinite(drivetrain.rpm);
    const bool mismatchedGeometry =
        std::abs(guantrain::math::inchesToMeters(drivetrain.trackWidth) - config.motors.trackWidthM) > 0.001 ||
        std::abs(guantrain::math::inchesToMeters(drivetrain.wheelDiameter) - config.motors.wheelDiameterM) > 0.001 ||
        std::abs(drivetrain.rpm - config.motors.motorRpm * config.motors.wheelTurnsPerMotorTurn) >
            1;
    if (missingHardware || invalidGeometry || mismatchedGeometry) {
        throw std::invalid_argument("LemLib/advanced drivetrain configuration mismatch");
    }
    if (!state::validDistanceResetConfig(config.distanceReset)) {
        throw std::invalid_argument("Invalid distance reset configuration");
    }
    if (!state::validDistanceMeasurementConfig(config.distanceDisplay)) {
        throw std::invalid_argument("Invalid distance display configuration");
    }
    const auto& point = config.pointMove;
    const double pointPositive[] = {point.maxDistanceFeedbackVolts, point.maxHeadingVolts, point.staticFadeIps,
        point.positionToleranceIn, point.accelerationRampSeconds, point.settleSpeedIps, point.velocityFilterSeconds};
    for (double value : pointPositive) {
        if (!std::isfinite(value) || value <= 0)
            throw std::invalid_argument("Invalid point motion limits");
    }
    const auto& turn = config.turnMove;
    for (double limit : {point.maxIntegralVolts, turn.maxIntegralVolts}) {
        if (!std::isfinite(limit) || limit < 0)
            throw std::invalid_argument("Invalid motion integral voltage limit");
    }
    for (double limit : {point.maxVelocityIps, point.maxAccelerationIps2, turn.maxVelocityDegPerSecond,
                         turn.maxAccelerationDegPerSecondSquared}) {
        if (!(limit > 0)) throw std::invalid_argument("Invalid motion speed or acceleration limit");
    }
    if (!point.approachBrake.valid() || !turn.approachBrake.valid()) {
        throw std::invalid_argument("Invalid approach braking configuration");
    }
    for (double braking : {point.maxBrakingIps2, turn.maxBrakingDegPerSecondSquared}) {
        if (!(braking >= 0))
            throw std::invalid_argument("Invalid motion braking limit");
    }
    for (double reserve : {point.feedbackVoltageReserveFraction, turn.feedbackVoltageReserveFraction}) {
        if (!std::isfinite(reserve) || reserve < 0 || reserve >= 1)
            throw std::invalid_argument("Invalid motion feedback voltage reserve");
    }
    for (double value : {turn.accelerationRampSeconds, turn.positionToleranceDeg, turn.settleSpeedDegPerSecond,
                         turn.rateFilterSeconds}) {
        if (!std::isfinite(value) || value <= 0)
            throw std::invalid_argument("Invalid turn motion limits");
    }
    return config.motors;
}
} // namespace

GuanTrain::GuanTrain(lemlib::Drivetrain drivetrain, lemlib::ControllerSettings lateral,
                     lemlib::ControllerSettings angular, lemlib::OdomSensors sensors,
                     GuanTrainConfigSI config, lemlib::DriveCurve* throttleCurve,
                     lemlib::DriveCurve* steerCurve)
    : lemLib_(drivetrain, lateral, angular, sensors, throttleCurve, steerCurve),
      motors_(requiredGroup(drivetrain.leftMotors), requiredGroup(drivetrain.rightMotors),
              checkedHardware(drivetrain, config)),
      config_(config), lateralPid_(voltagePid(lateral)), angularPid_(voltagePid(angular)) {}

GuanTrain::~GuanTrain() {
    // Revoke motor ownership before joining the motion worker.
    cancelAllMotions();
    shutdown_.store(true);
    if (motionTask_) {
        motionTask_->join();
    }
}

void GuanTrain::calibrate(bool calibrateImu) {
    // Start the motion worker after LemLib has calibrated its odometry.
    Lock control(controlMutex_);
    stopLocked();
    Lock localization(localizationMutex_);
    localizationReady_.store(false);
    lemLib_.calibrate(calibrateImu);
    localizationReady_.store(true);
    if (!motionTask_) {
        motionTask_ = std::make_unique<pros::Task>([this] { motionLoop(); }, "GuanTrain motions");
    }
}

} // namespace guantrain
