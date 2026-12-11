#pragma once

#include <optional>

// Robot-facing drivetrain facade: coordinates motion ownership, localization and path following.

#include "guantrain/chassis/drivetrain/motorDrive.hpp"
#include "guantrain/chassis/trajectory.hpp"
#include "guantrain/chassis/controllers/pointProfile.hpp"
#include "guantrain/chassis/controllers/turnMove.hpp"
#include "guantrain/chassis/controllers/ltvLqr.hpp"
#include "guantrain/chassis/adapters/lemlibCoordinates.hpp"
#include "lemlib/chassis/chassis.hpp"
#include "guantrain/chassis/localization/publicUnits.hpp"
#include "pros/distance.hpp"
#include "pros/rtos.hpp"
#include <atomic>
#include <deque>
#include <functional>
#include <memory>

namespace guantrain {

// Motor and distance sensor settings use SI internally.
struct GuanTrainConfigSI {
    motion::MotorDriveConfigSI motors;
    state::DistanceResetConfig distanceReset;
    state::DistanceMeasurementConfig distanceDisplay;
    motion::PointMoveConfig pointMove;
    // Optional nonblocking publisher; called from the motion owner task.
    void (*publishTelemetry)(const char*, double, std::uint32_t) = nullptr;
    motion::TurnMoveConfig turnMove;
};

// Preferred public configuration in inches, degrees and seconds.
struct GuanTrainConfig {
    motion::MotorDriveConfig motors;
    state::DistanceResetConfigInches distanceReset;
    state::DistanceMeasurementConfigInches distanceDisplay;
    motion::PointMoveConfig pointMove;
    // Optional nonblocking publisher; called from the motion owner task.
    void (*publishTelemetry)(const char*, double, std::uint32_t) = nullptr;
    motion::TurnMoveConfig turnMove;
    GuanTrainConfigSI toSI() const {
        return {motors.toSI(), distanceReset.toSI(), distanceDisplay.toSI(), pointMove,
                publishTelemetry, turnMove};
    }
};

// Public follow tuning uses inches/degrees for pose tolerances, seconds for
// timing and a dimensionless speed scale. No option transfers motor ownership
// outside this chassis; cancellation is checked by its follower.
struct TrajectoryFollowOptions {
    // Wall-clock cadence/timeout; speedScale stretches the reference timeline.
    double periodSeconds = 0.01;
    double timeoutSeconds = 15;
    double speedScale = 1;
    double positionToleranceIn = 0.03 / 0.0254;
    double headingToleranceDeg = 0.05 * 180 / 3.141592653589793;
    motion::CancelRequested cancel;
    bool runInDriverControl = false; // Use enabled driver mode for this run.
    double endpointCorrectionSeconds = 0; // Optional low-speed correction after the reference ends.
    double earlyExitRange = 0; // Measured radius in inches around the endpoint, ignoring heading. Zero disables it.
    double settleSeconds = 0; // Continuous time inside both endpoint tolerances after the reference ends.
    std::function<bool()> exitWhen; // Optional nonblocking predicate for a successful early exit.
    motion::WheelOutputMode wheelOutput = motion::WheelOutputMode::Configured;
    motion::WheelFeedback wheelFeedback;
    bool usePlannedWheelAcceleration = false;
    std::uint32_t wheelTelemetryPeriodMs = 100; // Zero disables per-wheel telemetry.
    // Return true after acting. False retries while this follow owns the chassis.
    // Called under the output lock: mechanism commands must be nonblocking and
    // must not call back into GuanTrain.
    std::function<bool(const motion::TrajectoryEvent&)> onEvent;
};

// One drivetrain interface. Composition keeps the underlying LemLib chassis
// private, so motions cannot bypass arbitration. Hardware must outlive this object.
class GuanTrain {
  public:
    // Diagnostic owner of drivetrain output; it is not a command to change mode.
    enum class Owner { Idle, Driver, LemLib, LtvLqr, WheelVelocity = 5 };
    /// @param drivetrain Motor groups, gearing and wheel geometry used by LemLib.
    /// @param lateral LemLib gains and exit conditions for linear motion.
    /// @param angular LemLib gains and exit conditions for turns.
    /// @param sensors Tracking wheels and IMU used by LemLib odometry.
    /// @param config Drive and localization settings in SI units.
    /// @param throttleCurve Joystick response curve for throttle input. Keep the curve alive for the chassis lifetime.
    /// @param steerCurve Joystick response curve for steering input. Keep the curve alive for the chassis lifetime.
    GuanTrain(lemlib::Drivetrain drivetrain, lemlib::ControllerSettings lateral,
              lemlib::ControllerSettings angular, lemlib::OdomSensors sensors,
              GuanTrainConfigSI config,
              lemlib::DriveCurve* throttleCurve = &lemlib::defaultDriveCurve,
              lemlib::DriveCurve* steerCurve = &lemlib::defaultDriveCurve);
    /// @param drivetrain Motor groups, gearing and wheel geometry used by LemLib.
    /// @param lateral LemLib gains and exit conditions for linear motion.
    /// @param angular LemLib gains and exit conditions for turns.
    /// @param sensors Tracking wheels and IMU used by LemLib odometry.
    /// @param config Drive and localization settings in inches and degrees.
    /// @param throttleCurve Joystick response curve for throttle input. Keep the curve alive for the chassis lifetime.
    /// @param steerCurve Joystick response curve for steering input. Keep the curve alive for the chassis lifetime.
    GuanTrain(lemlib::Drivetrain drivetrain, lemlib::ControllerSettings lateral,
              lemlib::ControllerSettings angular, lemlib::OdomSensors sensors,
              GuanTrainConfig config,
              lemlib::DriveCurve* throttleCurve = &lemlib::defaultDriveCurve,
              lemlib::DriveCurve* steerCurve = &lemlib::defaultDriveCurve)
        : GuanTrain(drivetrain, lateral, angular, sensors, config.toSI(), throttleCurve, steerCurve) {}
    ~GuanTrain();
    GuanTrain(const GuanTrain&) = delete;
    GuanTrain& operator=(const GuanTrain&) = delete;

    // Localization and explicit position resets.
    // Call during initialization before submitting motion. Starts the chassis
    // workers and calibrates the IMU unless calibrateImu is false.
    /// @param calibrateImu True to calibrate the IMU during startup.
    void calibrate(bool calibrateImu = true);
    // True after LemLib's odometry calibration has completed.
    bool localizationReady() const {
        return localizationReady_.load();
    }
    struct OdometrySnapshot {
        motion::Pose pose; // Meters and radians counterclockwise from +x.
        double forwardMps, lateralMps, yawRadps;
        std::uint32_t timestampMs;
    };
    OdometrySnapshot odometrySnapshot();
    struct DistanceDisplayReading {
        unsigned port;
        double rangeMeters;
        std::optional<state::wall_reset::CoordinateEstimate> position;
    };
    std::vector<DistanceDisplayReading> distanceReadings(motion::Pose pose, bool poseReady);
    // Public position is inches. Heading is clockwise from +y by default;
    // radians changes its unit and standardPos requests CCW from +x.
    /// @param radians True for radians. False for degrees. Applies only to the heading.
    /// @param standardPos True for counterclockwise heading from +x. False for clockwise heading from +y.
    lemlib::Pose getPose(bool radians = false, bool standardPos = false);
    // Explicitly seeds localization and LemLib using inches and the default
    // LemLib heading convention (degrees unless radians is true).
    /// @param x Field x coordinate in inches.
    /// @param y Field y coordinate in inches.
    /// @param theta Heading clockwise from field +y, in the unit selected by radians.
    /// @param radians True for radians. False for degrees. Applies only to the heading.
    bool setPose(float x, float y, float theta, bool radians = false);
    /// @param pose Field position in inches and heading clockwise from +y, in the unit selected by radians.
    /// @param radians True for radians. False for degrees. Applies only to the heading.
    bool setPose(lemlib::Pose pose, bool radians = false);
    // Resets x/y to zero while preserving the current heading.
    void resetLocalPosition();
    // World wall coordinates are inches. Mounts use body-forward/left inches and CCW degrees.
    /// @param walls Field wall segment endpoints in inches.
    bool setWalls(const std::vector<state::WallInches>& walls) {
        std::vector<state::Wall> si;
        si.reserve(walls.size());
        for (const auto& wall : walls) si.push_back(wall.toSI());
        return setWallsSI(si);
    }
    /// @param sensor Distance sensor to register. The device must outlive the chassis.
    /// @param mount Forward and left offsets in inches and counterclockwise beam yaw in degrees.
    bool addDistanceSensor(pros::Distance& sensor, state::SensorMountInchesDegrees mount) {
        return addDistanceSensorSI(sensor, mount.toSI());
    }
    /// @param walls Field wall segment endpoints in meters.
    bool setWallsSI(const std::vector<state::Wall>& walls);
    /// @param sensor Distance sensor to register. The device must outlive the chassis.
    /// @param mount Forward and left offsets in meters and counterclockwise beam yaw in radians.
    bool addDistanceSensorSI(pros::Distance& sensor, state::SensorMount mount);
    // Stop motion and reset one field coordinate from a registered sensor.
    // Use the heading and sensor mount to select the wall on the requested axis.
    /// @param port Smart port of the registered distance sensor to read.
    /// @param axis Field coordinate to reset (x or y).
    /// @param clearRay Set true when the sensor has an unobstructed return from the field wall.
    bool resetFromDistance(std::uint8_t port, state::wall_reset::Axis axis, bool clearRay = false);
    // Use this overload when the return must come from a specific wall.
    /// @param port Smart port of the registered distance sensor to read.
    /// @param wall Field wall that the sensor beam intersects.
    /// @param clearRay Set true to confirm an unobstructed beam to the selected wall. False rejects the reset.
    bool resetFromDistance(std::uint8_t port, state::wall_reset::Wall wall, bool clearRay = false);

    // Trajectories block by default. With async=true, return Running immediately;
    // waitUntilDone() waits for completion, then trajectoryResult() reads the outcome.
    // Controller tuning is independent of the path and shared execution options.
    /// @param trajectory Timed field poses and velocities, such as GuanPlanner's trajectory() export. Headings are degrees CCW from +x.
    /// @param config LTV-LQR state tolerances (in, in, deg) and input tolerances (in/s, deg/s).
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult followLtvLqr(const motion::Trajectory& trajectory,
        motion::LtvConfig config = {}, TrajectoryFollowOptions options = {}, bool async = false);
    // Generate a rest-to-rest cubic Bézier on the robot and follow it with LTV-LQR.
    // The robot starts at the first field point, aligned with its endpoint tangent.
    motion::FollowResult followBezier(const motion::CubicBezierPath& path,
        motion::LtvConfig config = {}, TrajectoryFollowOptions options = {}, bool async = false);
    /// @param trajectory Timed field poses and velocities, such as GuanPlanner's trajectory() export. Headings are degrees CCW from +x.
    /// @param config LTV-LQR state tolerances (in, in, deg) and input tolerances (in/s, deg/s).
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult ltv(const motion::Trajectory& trajectory,
                             motion::LtvConfig config = {},
                             TrajectoryFollowOptions options = {}, bool async = false);
    // Sample-only exports use the same LTV controller and private executor.
    /// @param trajectory Borrowed timed LQR samples, copied before following.
    /// @param config LTV-LQR state tolerances (in, in, deg) and input tolerances (in/s, deg/s).
    /// @param options Track width, wheel-speed limit, control period, timeout and endpoint tolerances.
    /// @param cancel Optional callback that returns true to stop following.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    motion::FollowResult ltv(motion::LqrTrajectory trajectory, motion::LtvConfig config,
                             const motion::FollowOptions& options,
                             motion::CancelRequested cancel = {}, bool async = false);
    // Snapshot of the latest trajectory outcome; read after waitUntilDone()
    // when an asynchronous follow was started.
    motion::FollowResult trajectoryResult();
    motion::TrajectoryDriveLimits driveLimits() const { return motors_.limits(); }
    motion::DriveLimits driveLimitsSI() const { return motors_.limitsSI(); }
    Owner owner();

    // Follow the start-to-target line with odometry PID and optional profiled feedforward.
    // maxSpeed caps voltage and any profile speed. minSpeed floors drive output after alignment.
    // A positive earlyExitRange ends the move inside that radius in inches.
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param params Travel direction, speed limits and early-exit distance.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    void moveToPoint(float x, float y, int timeout, lemlib::MoveToPointParams params = {},
                     bool async = true);
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param theta Target heading in degrees clockwise from field +y.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param params Travel direction, approach curvature, speed limits and early-exit distance.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    void moveToPose(float x, float y, float theta, int timeout,
                    lemlib::MoveToPoseParams params = {}, bool async = true);
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param params Front/rear facing, turn direction, speed limits and early-exit angle.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    void turnToPoint(float x, float y, int timeout, lemlib::TurnToPointParams params = {},
                     bool async = true);
    /// @param theta Target heading in degrees clockwise from field +y.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param params Turn direction, speed limits and early-exit angle.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    void turnToHeading(float theta, int timeout, lemlib::TurnToHeadingParams params = {},
                       bool async = true);
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param side Drivetrain side to lock while the opposite side pivots.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param params Front/rear facing, turn direction, speed limits and early-exit angle.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    void swingToPoint(float x, float y, lemlib::DriveSide side, int timeout,
                      lemlib::SwingToPointParams params = {}, bool async = true);
    /// @param theta Target heading in degrees clockwise from field +y.
    /// @param side Drivetrain side to lock while the opposite side pivots.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param params Turn direction, speed limits and early-exit angle.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    void swingToHeading(float theta, lemlib::DriveSide side, int timeout,
                        lemlib::SwingToHeadingParams params = {}, bool async = true);
    /// @param path Embedded LemLib path asset to follow.
    /// @param lookahead Pure pursuit lookahead distance in inches.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param forwards True to drive the path forward. False to drive it in reverse.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    void follow(const asset& path, float lookahead, int timeout, bool forwards = true,
                bool async = true);
    // Driver commands take ownership from any active motion.
    // Direct wheel targets in in/s. Call periodically with the actual interval;
    // takes wheel-velocity ownership and uses MotorDrive's feedforward/limits.
    // Send (0,0) or cancelAllMotions() to stop. False means output/input failure.
    /// @param leftIps Signed left wheel speed in inches per second.
    /// @param rightIps Signed right wheel speed in inches per second.
    /// @param dtSeconds Elapsed seconds since the previous wheel command, used to limit acceleration.
    bool driveVelocity(double leftIps, double rightIps, double dtSeconds);
    /// @param left Left joystick command from -127 to 127.
    /// @param right Right joystick command from -127 to 127.
    /// @param disableDriveCurve True to use linear joystick input and bypass the configured drive curve.
    void tank(int left, int right, bool disableDriveCurve = false);
    /// @param throttle Forward/backward joystick command from -127 to 127.
    /// @param turn Steering joystick command from -127 to 127.
    /// @param disableDriveCurve True to use linear joystick input and bypass the configured drive curve.
    /// @param desaturateBias Priority when wheel commands saturate, from 0 for translation to 1 for rotation.
    void arcade(int throttle, int turn, bool disableDriveCurve = false, float desaturateBias = 0.5);
    /// @param throttle Forward/backward joystick command from -127 to 127.
    /// @param turn Steering joystick command from -127 to 127.
    /// @param disableDriveCurve True to use linear joystick input and bypass the configured drive curve.
    void curvature(int throttle, int turn, bool disableDriveCurve = false);
    // Send neutral output only while the joystick owns the drivetrain.
    void stopDriver();
    /// @param mode PROS motor brake mode (coast, brake or hold).
    void setBrakeMode(pros::motor_brake_mode_e_t mode);
    // Motion completion and cancellation through the shared drivetrain owner.
    // LemLib progress threshold is inches. waitUntilDone() also waits for the
    // shared trajectory worker; neither call submits additional movement.
    /// @param distance Progress threshold in inches for moves or degrees for turns.
    void waitUntil(float distance);
    void waitUntilDone();
    // Return true once getPose() is inside the radius, including an already-reached target.
    // Return false for invalid inputs or pose, an idle drivetrain outside the radius, or a timeout.
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param distance Nonnegative acceptance radius around target in inches.
    /// @param timeoutMs Optional additional time limit for this wait. Zero waits until the drivetrain is idle.
    bool waitUntilWithin(float x, float y, float distance, std::uint32_t timeoutMs = 0);
    bool isInMotion();
    // For LemLib, cancelMotion targets current work while retaining queued work.
    // Other owners use a full stop; cancelAllMotions always clears the queue.
    void cancelMotion();
    void cancelAllMotions();

  private:
    struct MotionTicket {
        std::atomic<bool> done{false};
        std::function<void()> motion;
        bool profiled = false;
    };
    struct DistanceBinding {
        pros::Distance* sensor;
        state::SensorMount mount;
    };

    // Hardware and configuration. Ownership transfers and native motor writes
    // use controlMutex_; the LemLib worker runs its blocking calls outside it.
    lemlib::Chassis lemLib_;
    motion::MotorDrive motors_;
    GuanTrainConfigSI config_;
    const motion::VoltagePidGains lateralPid_, angularPid_;

    // Localization state is guarded by localizationMutex_. When both locks are
    // needed, acquire controlMutex_ first, then localizationMutex_.
    pros::Mutex localizationMutex_;
    std::vector<DistanceBinding> distances_;
    std::vector<state::Wall> walls_;
    std::atomic<bool> localizationReady_{false};

    // Motion ownership and queue are guarded by controlMutex_. A generation
    // change invalidates outstanding trajectory output and cleanup.
    pros::Mutex controlMutex_;
    std::deque<std::shared_ptr<MotionTicket>> queue_;
    std::function<void()> pendingTrajectory_;
    motion::FollowResult trajectoryResult_;
    Owner owner_ = Owner::Idle;
    std::uint32_t generation_ = 0;
    std::atomic<bool> workerActive_{false};
    std::atomic<bool> profiledActive_{false};
    std::atomic<bool> profiledCancel_{false};
    std::atomic<float> profiledProgress_{0};
    std::atomic<bool> advancedActive_{false};
    std::atomic<bool> trajectoryWorkerActive_{false};

    // Started by calibrate() and joined during destruction.
    std::unique_ptr<pros::Task> motionTask_;
    std::atomic<bool> shutdown_{false};

    // Motion arbitration. stopLocked() requires controlMutex_.
    void stopLocked();
    /// @param motion Blocking motion to execute on the chassis worker.
    /// @param async True to return after queuing. False to wait for this motion to finish.
    /// @param profiled True when the motion worker supplies progress from its pose controller.
    void submit(std::function<void()> motion, bool async, bool profiled = false);
    /// @param x Target field x coordinate in inches.
    /// @param y Target field y coordinate in inches.
    /// @param timeout Maximum motion duration in milliseconds, measured from execution.
    /// @param params Travel direction, speed limits and early-exit distance.
    void runPointMove(float x, float y, int timeout, lemlib::MoveToPointParams params);
    struct TurnRequest {
        double headingDegrees = 0;
        std::optional<lemlib::Pose> targetPoint;
        std::optional<lemlib::DriveSide> lockedSide;
        bool forwards = true;
        lemlib::AngularDirection direction = lemlib::AngularDirection::AUTO;
        double maxSpeed = 127, minSpeed = 0, earlyExitRange = 0;
    };
    void runTurn(const TurnRequest& request, int timeout);
    void motionLoop();
    /// @param command Driver command to apply after acquiring drivetrain ownership.
    void driver(const std::function<void()>& command);
    std::uint32_t beginTrajectory();
    /// @param trajectory Timed samples or a cubic Bézier.
    /// @param controller Feedback controller for this motion.
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param async True to return Running once accepted. False to wait for the final FollowResult.
    template <class Path>
    motion::FollowResult executeTrajectory(const Path& trajectory,
        std::shared_ptr<motion::LtvController> controller,
        TrajectoryFollowOptions options, bool async);
    motion::FollowResult runTrajectory(const motion::CubicBezierPath& path,
        std::shared_ptr<motion::LtvController> controller,
        TrajectoryFollowOptions options, std::uint32_t token);
    /// @param trajectory Timed field poses and velocities, such as GuanPlanner's trajectory() export. Headings are degrees CCW from +x.
    /// @param controller Feedback controller for this motion.
    /// @param options Control period, timeout, speed scale, endpoint tolerances and optional cancellation callback.
    /// @param token Generation assigned when this motion acquired the drivetrain.
    motion::FollowResult runTrajectory(const motion::Trajectory& trajectory,
        std::shared_ptr<motion::LtvController> controller,
        TrajectoryFollowOptions options, std::uint32_t token);
    /// @param token Generation assigned when this motion acquired the drivetrain.
    /// @param result Follower status, tracking errors and update counts to publish on completion.
    motion::FollowResult finishTrajectory(std::uint32_t token, motion::FollowResult result);

    bool resetFromDistance(std::uint8_t port, state::wall_reset::Axis axis,
                           std::optional<state::wall_reset::Wall> wall, bool clearRay);
};

} // namespace guantrain
