#pragma once

// Converts differential-drive wheel velocities into validated native V5 motor commands.

#include "guantrain/chassis/motion.hpp"
#include "guantrain/chassis/controllers/feedforward.hpp"
#include "pros/motor_group.hpp"
#include "pros/motors.hpp"
#include <array>
#include <limits>
#include <optional>

namespace guantrain::motion {

// Dimensions and limits are SI. motorRpm must match the cartridge rating;
// wheelTurnsPerMotorTurn accounts for the external drivetrain gearing.
struct MotorDriveConfigSI {
    double wheelDiameterM = 0.06985;
    double trackWidthM = 0.3302;
    double motorRpm = 600;
    double wheelTurnsPerMotorTurn = 0.6; // blue cartridge -> 360 wheel RPM
    double maxWheelSpeedMps = std::numeric_limits<double>::infinity();
    double maxWheelAccelerationMps2 = std::numeric_limits<double>::infinity();
    bool useFeedforward = false;
    WheelFeedforwardSI leftFeedforward, rightFeedforward;
};

// Preferred robot-facing geometry and limits: inches, in/s, in/s².
struct MotorDriveConfig {
    double wheelDiameterIn = 2.75;
    double trackWidthIn = 13;
    double motorRpm = 600;
    double wheelTurnsPerMotorTurn = 0.6;
    // Finite values add software limits to the motor's geared speed and voltage limits.
    double maxWheelSpeedIps = std::numeric_limits<double>::infinity();
    double maxWheelAccelerationIps2 = std::numeric_limits<double>::infinity();
    bool useFeedforward = false;
    WheelFeedforward leftFeedforward, rightFeedforward;
    MotorDriveConfigSI toSI() const {
        return {guantrain::math::inchesToMeters(wheelDiameterIn), guantrain::math::inchesToMeters(trackWidthIn),
                motorRpm, wheelTurnsPerMotorTurn, guantrain::math::inchesToMeters(maxWheelSpeedIps),
                guantrain::math::inchesToMeters(maxWheelAccelerationIps2),
                useFeedforward, leftFeedforward.toSI(), rightFeedforward.toSI()};
    }
    static MotorDriveConfig fromSI(const MotorDriveConfigSI& value) {
        return {guantrain::math::metersToInches(value.wheelDiameterM), guantrain::math::metersToInches(value.trackWidthM),
                value.motorRpm, value.wheelTurnsPerMotorTurn, guantrain::math::metersToInches(value.maxWheelSpeedMps),
                guantrain::math::metersToInches(value.maxWheelAccelerationMps2),
                value.useFeedforward, WheelFeedforward::fromSI(value.leftFeedforward),
                WheelFeedforward::fromSI(value.rightFeedforward)};
    }
};
struct WheelVelocityInches { double left = 0, right = 0; }; // in/s

enum class WheelOutputMode { Configured, FeedforwardVoltage, V5Velocity, FeedforwardPlusP };
struct WheelFeedback {
    double leftKp = 0, rightKp = 0; // V per in/s
    double maxCorrectionVolts = 2.4;
};
bool validWheelFeedback(const WheelFeedback& feedback);

struct WheelOutputSample {
    WheelVelocity target{}, measured{};
    double leftVolts = 0, rightVolts = 0;
    bool voltageLimited = false;
};

// Four native V5 motors. Wheel m/s is converted to cartridge motor RPM;
// With feedforward enabled, limited targets and their acceleration drive voltage
// through the side-specific model. Otherwise use the built-in motor velocity PID.
class MotorDrive {
public:
    static constexpr double maxVoltage = 12.0;
    static constexpr double trajectoryFeedforwardVoltage = maxVoltage;

    // Requires two distinct valid motor ports per side. Invalid geometry,
    // duplicate ports or unsupported cartridge RPM throws invalid_argument.
    MotorDrive(pros::MotorGroup& left, pros::MotorGroup& right, MotorDriveConfigSI config);
    MotorDrive(pros::MotorGroup& left, pros::MotorGroup& right, MotorDriveConfig config)
        : MotorDrive(left, right, config.toSI()) {}
    bool writeVelocity(WheelVelocityInches targets, double dtSeconds) {
        return writeVelocitySI({guantrain::math::inchesToMeters(targets.left),
                                guantrain::math::inchesToMeters(targets.right)}, dtSeconds);
    }
    TrajectoryDriveLimits limits() const {
        const auto value = limitsSI();
        return {guantrain::math::metersToInches(value.track_width_m),
                guantrain::math::metersToInches(value.max_wheel_speed_mps),
                guantrain::math::metersToInches(value.max_wheel_acceleration_mps2)};
    }
    // Explicit numerical-core compatibility interface. Targets are m/s and dtSeconds is the elapsed control interval. Applies
    // speed/acceleration limits; false reports invalid input or hardware failure.
    // An all-zero target stops immediately instead of slewing down gradually.
    bool writeVelocitySI(WheelVelocity targets, double dtSeconds);
    // Trajectory acceleration is supplied by the reference, in m/s².
    bool writeTrajectorySI(WheelVelocity targets, WheelVelocity reference,
                           WheelAcceleration referenceAcceleration, double dtSeconds,
                           WheelOutputMode mode = WheelOutputMode::Configured,
                           WheelFeedback feedback = {}, WheelOutputSample* output = nullptr);
    // Explicit volts for profiled reference feedforward plus voltage feedback.
    // Does not re-differentiate feedback or apply the wheel-velocity slew limiter.
    bool writeVoltage(double leftVolts, double rightVolts);
    // Hold one side during voltage commands until stop() restores its brake modes.
    bool holdSwingSide(bool left);
    bool setBrakeMode(pros::motor_brake_mode_e_t mode);
    // Applies the configured brake mode without releasing the held swing side.
    bool brake();
    // Brakes and releases the held swing side.
    // Returns false if any motor rejects its command.
    bool stop();
    // Clears remembered targets only; this does not send a motor command.
    void reset();
    // Reports geared speed and any tighter configured limits.
    DriveLimits limitsSI() const;
    WheelVelocity previousTargetsSI() const { return previous_; }
    const MotorDriveConfigSI& configSI() const { return config_; }
private:
    struct SwingHold {
        std::size_t side;
        std::array<pros::motor_brake_mode_e_t, 2> originalModes;
    };
    bool readWheelSpeeds(WheelVelocity& measured);
    bool applyVoltage(double leftVolts, double rightVolts);
    bool applyVelocity(WheelVelocity targets, double dtSeconds, WheelOutputSample* output);
    std::array<pros::Motor, 4> motors_;
    std::optional<SwingHold> swingHold_;
    MotorDriveConfigSI config_;
    WheelVelocity previous_{};
    double speedPerRpm_;
};

// Limits the largest wheel-speed change to acceleration * dtSeconds, scaling
// both changes together. Units are m/s, m/s^2 and seconds; caller validates them.
WheelVelocity slewWheelVelocity(WheelVelocity desired, WheelVelocity previous,
                               double acceleration, double dtSeconds);

} // namespace guantrain::motion
