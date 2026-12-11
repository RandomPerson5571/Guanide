#pragma once

// Owned trajectory data and export adapters shared by all path providers and controllers.

#include "guantrain/chassis/motion.hpp"
#include <string>
#include <vector>

namespace guantrain::motion {

struct BezierPoint { double xIn, yIn; };

// Field coordinates in inches, ordered as P0, P1, P2, P3. The endpoint
// handles set the travel tangents. Reverse travel faces away from the tangent.
struct CubicBezierPath {
    BezierPoint start, control1, control2, end;
    bool reversed = false;
};

// Field names/units match apps/vex-tools' constraints.json, schemaVersion 2 (inches, degrees, seconds).
struct TrajectoryConstraints {
    double maxVelocity = 2 / 0.0254;
    double maxAcceleration = 3 / 0.0254;
    double maxDeceleration = 3 / 0.0254;
    double maxCentripetalAcceleration = 3 / 0.0254;
    double maxAngularVelocity = 6 * 180 / 3.141592653589793;
    double maxAngularAcceleration = 12 * 180 / 3.141592653589793;
    double maxWheelVelocity = 2 / 0.0254;
    double trackWidth = 13;
    double samplePeriod = 0.01;
};

// Full input row accepted by fromPlanner(), including existing generated paths.
struct PlannerSample {
    double time_s, x_in, y_in, theta_deg, v_ips, omega_degps;
    double a_ips2, curvature_degpin, left_ips, right_ips;
};

// Stored alongside the follow sample for validation.
struct PlannerMetadata {
    double a_ips2, curvature_degpin, left_ips, right_ips;
};

struct TrajectoryEvent {
    std::string name;
    double timeSeconds = 0; // In the stored reference clock.
    BezierPoint waypoint{};
    double arrivalRadiusIn = 0; // Optional measured position gate.
};

// Owns a copy of the samples supplied by generated headers.
class Trajectory {
public:
    // Minimal timed pose/velocity references used during following. Headings
    // must be continuous so adjacent samples do not jump by 180 degrees or more.
    std::vector<TrajectorySample> samples;
    // Optional metadata for consistency checks; when populated, it must have
    // exactly one entry per follow sample.
    std::vector<PlannerMetadata> plannerSamples;
    TrajectoryConstraints constraints;
    std::vector<TrajectoryEvent> events;
    // Borrowed view into samples; mutation or destruction can invalidate it.
    TrajectoryView view() const { return {samples.data(), samples.size()}; }
    // Validates timing, units-compatible limits, headings and optional planner
    // metadata. Building a trajectory does not automatically validate it.
    bool valid() const;
    // Safe constant time stretch. Returns <= requestedScale, preserving the curve.
    // Never speeds up the stored path above 1. Returns zero on invalid input
    // or incompatible track width; otherwise honors the hardware wheel-speed cap.
    double speedScale(double requestedScale, const DriveLimits& hardware) const;
    // Copies borrowed LQR samples so the returned trajectory owns its storage.
    static Trajectory fromLqr(LqrTrajectory path, TrajectoryConstraints constraints);
    // Accepts samples from legacy planner exports.
    template <class Sample>
    static Trajectory fromPlanner(const Sample* data, std::size_t size,
                                  TrajectoryConstraints constraints) {
        Trajectory result;
        result.constraints = constraints;
        if (!data) return result;
        result.samples.reserve(size);
        result.plannerSamples.reserve(size);
        for (std::size_t i = 0; i < size; ++i) {
            const auto& s = data[i];
            result.plannerSamples.push_back({s.a_ips2, s.curvature_degpin, s.left_ips, s.right_ips});
            result.samples.push_back({s.time_s, {s.x_in, s.y_in, s.theta_deg},
                                      {s.v_ips, s.omega_degps}, {}});
        }
        return result;
    }
};

} // namespace guantrain::motion
