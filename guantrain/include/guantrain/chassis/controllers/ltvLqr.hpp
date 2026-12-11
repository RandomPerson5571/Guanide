#pragma once

// Numerical LTV-LQR controller and sampled-path helpers; motor ownership stays in GuanTrain.
#include "guantrain/chassis/trajectory.hpp"
#include <vector>

namespace guantrain::detail {
// Checks sample storage, timing, finite values and wheel-speed compatibility
// against SI hardware limits before interpolation or following. A valid path
// starts at time zero, has at least two samples and ends with zero velocity.
bool validTrajectory(motion::LqrTrajectory trajectory, const motion::DriveLimits &limits);
// Nonuniform interpolation of pose and feedforward; legacy sample gains are ignored.
// Endpoint times clamp to endpoint samples. Empty input or a nonfinite query
// produces an invalid sample rather than extrapolating beyond the stored path.
motion::LqrSample sampleTrajectory(motion::LqrTrajectory trajectory, double time_s);

// WPILib's robot-frame unicycle LQR model, with a precomputed speed lookup.
// Construct outside the timed loop. No allocations or Riccati solves in calculate().
class LtvUnicycleController {
  public:
    // dt is the control period in seconds and maxSpeed is m/s. Tolerances in
    // config use the public inches/degrees contract and are converted internally.
    // Invalid inputs or a failed gain solve leave valid() false.
    LtvUnicycleController(double dt, motion::LtvConfig config = {}, double maxSpeed = 3);
    bool valid() const { return !gains_.empty(); }
    // Interpolates the precomputed table using signed reference velocity (m/s).
    // Interpolates signed speeds, including across the zero-speed model.
    motion::LqrGain gain(double velocity) const;
    // measured is SI; reference is a stored inches/degrees trajectory sample.
    // Returns feedforward plus feedback in m/s and rad/s, without motor writes.
    motion::Velocity calculate(const motion::Pose &measured,
                               const motion::LqrSample &reference) const;

  private:
    double minimumSpeed_ = 0;
    double forwardGain_ = 0;
    std::vector<std::array<double, 2>> gains_; // lateral and heading gains for yaw
};
} // namespace guantrain::detail

namespace guantrain::motion {
class LtvController final {
public:
    LtvController(double periodSeconds, LtvConfig config = {}, double maxSpeedIps = 3 / guantrain::math::metersPerInch)
        : controller_(periodSeconds, config, guantrain::math::inchesToMeters(maxSpeedIps)) {}
    VelocityInchesDegrees calculatePublic(PoseInchesDegrees measured, const TrajectorySample& reference) const {
        return velocityFromSI(calculate(poseToSI(measured), reference));
    }
    bool valid() const { return controller_.valid(); }
    Velocity calculate(Pose measured, const TrajectorySample& reference) const {
        return controller_.calculate(measured, reference);
    }
private:
    guantrain::detail::LtvUnicycleController controller_;
};
} // namespace guantrain::motion
