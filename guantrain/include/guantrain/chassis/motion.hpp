#pragma once

// Shared motion data contracts. Read the unit comments before passing Pose or Velocity
// between stored trajectory samples and internal controller/localization code.

#include "guantrain/util/math.hpp"
#include <array>
#include <cstddef>
#include <cstdint>
#include <functional>
#include <optional>

namespace guantrain::motion {

// World coordinates: meters, radians CCW from +x. Positive v is forward.
struct Pose { double x = 0; double y = 0; double theta = 0; };
struct Velocity { double v = 0; double omega = 0; };
struct WheelVelocity { double left = 0; double right = 0; }; // m/s
struct WheelAcceleration { double left = 0; double right = 0; }; // m/s²
struct WheelAccelerationInches { double left = 0; double right = 0; }; // in/s²
// Explicit robot-facing values; controller/localization cores still use SI Pose/Velocity.
struct PoseInchesDegrees { double xIn = 0, yIn = 0, headingDeg = 0; }; // CCW from +x
struct VelocityInchesDegrees { double linearIps = 0, angularDegps = 0; };
inline Pose poseToSI(PoseInchesDegrees pose) {
    return {guantrain::math::inchesToMeters(pose.xIn), guantrain::math::inchesToMeters(pose.yIn),
            guantrain::math::degreesToRadians(pose.headingDeg)};
}
inline VelocityInchesDegrees velocityFromSI(Velocity value) {
    return {guantrain::math::metersToInches(value.v), guantrain::math::radiansToDegrees(value.omega)};
}
// Two output rows (linear/yaw velocity), three robot-frame error columns
// (forward displacement, left displacement and heading).
using LqrGain = std::array<std::array<double, 3>, 2>;

// Trajectory samples: inches, degrees CCW from +x, seconds; v in in/s, omega in deg/s.
// Pose/Velocity elsewhere are internal SI controller/localization values.
struct TrajectorySample {
    double time_s;
    Pose pose;
    Velocity velocity;
    LqrGain gain{}; // Legacy storage only; ignored by the speed-scheduled controller.
    std::optional<WheelAccelerationInches> wheelAcceleration{};
};

using LqrSample = TrajectorySample; // Compatibility with existing generated headers.

// SI references stay separate from the stored trajectory unit contract.
struct ControllerReference { double time_s; Pose pose; Velocity velocity; };
inline Pose trajectoryPoseToSI(Pose pose) {
    return {guantrain::math::inchesToMeters(pose.x), guantrain::math::inchesToMeters(pose.y),
            guantrain::math::degreesToRadians(pose.theta)};
}
inline ControllerReference trajectorySampleToSI(const LqrSample& sample) {
    return {sample.time_s, trajectoryPoseToSI(sample.pose),
            {guantrain::math::inchesToMeters(sample.velocity.v),
             guantrain::math::degreesToRadians(sample.velocity.omega)}};
}

// Samples must outlive the blocking follow call.
struct TrajectoryView { const TrajectorySample* samples = nullptr; std::size_t size = 0; };
using LqrTrajectory = TrajectoryView;

struct DriveLimits {
    double track_width_m = 0;
    double max_wheel_speed_mps = 0;
    double max_wheel_acceleration_mps2 = 0;
};

// Angles use radians here. wrapAngle preserves the signed +/-pi boundary;
// finite checks reject NaN and infinity without changing the supplied values.
double wrapAngle(double radians);
bool isFinite(const Pose& pose);
bool isFinite(const Velocity& velocity);
bool isFinite(const WheelVelocity& velocity);
bool validLimits(const DriveLimits& limits);
// Differential-drive conversion in SI: positive omega makes the right wheel
// faster than the left. Hardware geometry must be validated by the caller.
WheelVelocity toWheelVelocity(Velocity velocity, double track_width_m);
double peakWheelSpeed(WheelVelocity velocity);
// Common scaling preserves the requested curvature when wheels saturate.
WheelVelocity limitWheelVelocity(WheelVelocity velocity, double max_speed_mps);

// Public trajectory tuning: inches, degrees, seconds. Converted for the SI numerical model.
struct LtvConfig {
    std::array<double, 3> stateTolerance{0.0625 / 0.0254, 0.125 / 0.0254, 2.0 * 180 / 3.141592653589793}; // forward in, left in, deg
    std::array<double, 2> inputTolerance{1.0 / 0.0254, 2.0 * 180 / 3.141592653589793}; // in/s, deg/s
};
// Tolerances must be finite and within the supported numerical range. Smaller
// tolerances penalize the corresponding state/input more strongly.
bool validLtvConfig(const LtvConfig& config);

struct TrajectoryDriveLimits {
    double track_width_in = 0;
    double max_wheel_speed_ips = 0;
    double max_wheel_acceleration_ips2 = 0;
};

// Compatibility options for sample-only LQR exports. Unlike DriveLimits, the
// supplied geometry/speed limits are inches and in/s; times remain seconds.
struct FollowOptions {
    TrajectoryDriveLimits limits;
    double period_s = 0.01;
    double timeout_s = 15;
    double position_tolerance_in = 0.03 / 0.0254;
    double heading_tolerance_deg = 0.05 * 180 / 3.141592653589793;
    double early_exit_range_in = 0;
    double settle_s = 0;
    double endpoint_correction_s = 0;
    std::function<bool()> exit_when;
};

// Completed means endpoint tolerances were satisfied. EarlyExit is an intentional
// stop by radius or predicate. EndError means the endpoint requirements were not met.
enum class FollowStatus {
    Completed, EndError, TimedOut, Cancelled, InvalidInput, InvalidPose, OutputFailed, Running, EarlyExit
};

// Outcome and diagnostics from one follow attempt. Error values use robot-facing
// inches/degrees; update counters identify which controller actually ran.
struct FollowResult {
    FollowStatus status = FollowStatus::InvalidInput;
    double elapsed_s = 0;
    std::uint32_t lqr_updates = 0;
    double position_error_in = 0;
    double heading_error_deg = 0;
    double peak_position_error_in = 0; // Largest distance from the timed reference.
    double peak_cross_track_error_in = 0;
    double left_wheel_error_rms_ips = 0, right_wheel_error_rms_ips = 0;
    double final_x_error_in = 0, final_y_error_in = 0;
    std::uint32_t wheel_output_samples = 0, voltage_limited_samples = 0;
    std::size_t events_fired = 0, events_pending = 0;
};

// Optional nonblocking predicate polled during following; true requests a stop.
using CancelRequested = std::function<bool()>;

} // namespace guantrain::motion
