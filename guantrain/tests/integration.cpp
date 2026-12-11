
#include "guantrain/chassis/guanTrain.hpp"
#include "guantrain/chassis/controllers/pointMove.hpp"
#include "lemlib/chassis/odom.hpp"
#include "pros/misc.hpp"
#include "../src/guantrain/drivetrain/internal.hpp"
#include <cassert>
#include <cstring>
#include <deque>
#include <limits>
#include <map>
#include <optional>
#include <string>

using guantrain::GuanTrain;
using guantrain::GuanTrainConfig;
using guantrain::TrajectoryFollowOptions;
namespace motion = guantrain::motion;
namespace state = guantrain::state;

namespace {
lemlib::Pose localSpeed{0, 0, 0};
constexpr motion::VoltagePidGains testLateralPid{1.4, .1, .15, 0};
constexpr motion::VoltagePidGains testAngularPid{.10, .01, 0, 0};

constexpr lemlib::ControllerSettings lemlibSettings(motion::VoltagePidGains gains) {
    constexpr double powerPerVolt = 127.0 / 12;
    return {static_cast<float>(gains.kP * powerPerVolt), static_cast<float>(gains.kI * powerPerVolt * .01),
            static_cast<float>(gains.kD * powerPerVolt / .01), static_cast<float>(gains.windupRange)};
}
}

lemlib::Pose lemlib::getLocalSpeed(bool radians) {
    assert(radians);
    return localSpeed;
}

void testOdometrySnapshot(GuanTrain& chassis) {
    localSpeed = {4, -20, 1.5};
    const auto moving = chassis.odometrySnapshot();
    localSpeed = {0, 0, 0};
    assert(std::abs(moving.forwardMps + .508) < 1e-9);
    assert(std::abs(moving.lateralMps - .1016) < 1e-9);
    assert(moving.yawRadps == -1.5);
}

void testAutonomousWallReset() {
    using Axis = state::wall_reset::Axis;
    using Wall = state::wall_reset::Wall;
    pros::MotorGroup left{-1, -3}, right{2, 4};
    pros::Distance frontSensor{2}, leftSensor{1};
    GuanTrain chassis({&left, &right, 13, 2.75, 360}, {}, {}, {nullptr}, GuanTrainConfig{});
    chassis.calibrate(false);
    assert(chassis.setWalls({{-72, -72, 72, -72}, {72, -72, 72, 72},
                             {72, 72, -72, 72}, {-72, 72, -72, -72}}));
    assert(chassis.addDistanceSensor(frontSensor, {-5, -5.75, 0}));
    assert(chassis.addDistanceSensor(leftSensor, {-.5, 5.75, 90}));
    assert(chassis.setPose(-55, -26, 258));

    // Wall ranges for (-57.25, -24.6) at 258 degrees, rounded to sensor millimeters.
    frontSensor.rangeMm = 479;
    leftSensor.rangeMm = 1088;
    assert(chassis.resetFromDistance(2, Axis::x, true));
    assert(frontSensor.reads == 1 && leftSensor.reads == 0);
    const auto afterFront = chassis.getPose();
    assert(std::abs(afterFront.x + 57.25) < .03 && std::abs(afterFront.y + 26) < .001);
    assert(chassis.resetFromDistance(1, Wall::south, true));
    const auto corrected = chassis.getPose();
    assert(std::abs(corrected.x - afterFront.x) < .001 && std::abs(corrected.y + 24.6) < .03);
    assert(std::abs(corrected.theta - 258) < .001);

    leftSensor.rangeMm = 9999;
    assert(!chassis.resetFromDistance(1, Wall::south, true));
    assert(std::abs(chassis.getPose().y - corrected.y) < .001);
}

void testDistanceAxisSelection() {
    using Axis = state::wall_reset::Axis;
    using Wall = state::wall_reset::Wall;
    pros::MotorGroup left{-1, -3}, right{2, 4};
    pros::Distance leftSensor{1}, backSensor{15};
    GuanTrain chassis({&left, &right, 13, 2.75, 360}, {}, {}, {nullptr}, GuanTrainConfig{});
    chassis.calibrate(false);
    std::vector<state::WallInches> walls = {
        {-72, -72, 72, -72}, {72, -72, 72, 72}, {72, 72, -72, 72}, {-72, 72, -72, -72}};
    assert(chassis.setWalls(walls));
    assert(chassis.addDistanceSensor(leftSensor, {-.5, -5.75, 90}));
    assert(chassis.addDistanceSensor(backSensor, {1.84645, 6, 180}));
    assert(chassis.setPose(-50, -36, 0));
    leftSensor.rangeMm = 762;
    backSensor.rangeMm = 1016;

    assert(!chassis.resetFromDistance(1, Axis::x));
    assert(!chassis.resetFromDistance(21, Axis::x, true));
    assert(leftSensor.reads == 0 && backSensor.reads == 0);
    assert(!chassis.resetFromDistance(1, Axis::y, true));
    assert(!chassis.resetFromDistance(1, Wall::east, true));
    leftSensor.confidence = 19;
    assert(!chassis.resetFromDistance(1, Axis::x, true));
    leftSensor.confidence = 63;

    assert(std::abs(chassis.getPose().x + 50) < .001);
    // A confirmed perimeter return can reset X even with an obstacle in the map.
    walls.push_back({-58, -50, -58, -20, true});
    assert(chassis.setWalls(walls));

    assert(chassis.resetFromDistance(1, Axis::x, true));
    walls.pop_back();
    assert(chassis.setWalls(walls));
    const auto afterLeft = chassis.getPose();
    assert(std::abs(afterLeft.x + 47.75) < .001 && std::abs(afterLeft.y + 36) < .001);
    assert(backSensor.reads == 0);
    assert(chassis.resetFromDistance(15, Axis::y, true));
    assert(std::abs(chassis.getPose().x + 47.75) < .001);
    assert(std::abs(chassis.getPose().y + 33.84645) < .001);

    // Rotate the same left sensor toward the north wall and reset Y.
    assert(chassis.setPose(-48, 46, 90));
    const auto reading = chassis.distanceReadings(chassis.odometrySnapshot().pose, true).front();
    assert(reading.port == 1 && reading.position && reading.position->axis == Axis::y);
    assert(std::abs(reading.position->coordinate / .0254 - 47.75) < .001);
    assert(std::abs(chassis.getPose().y - 46) < .001);
    assert(chassis.resetFromDistance(1, Axis::y, true));
    const auto north = chassis.getPose();
    assert(std::abs(north.x + 48) < .001 && std::abs(north.y - 47.75) < .001);
    assert(std::abs(north.theta - 90) < .001);

    // Reject a projected return on the corner, even with a valid range.
    assert(chassis.setPose(-71.5, 46, 90));
    assert(!chassis.resetFromDistance(1, Axis::y, true));
    assert(std::abs(chassis.getPose().y - 46) < .001);
}

// Exercise generated planner input and the values actually sent to the logger.
void testPlannerReferenceTelemetry() {
    const double halfDifferential = guantrain::math::degreesToRadians(30) * 13 / 2;
    const motion::PlannerSample samples[] = {
        {0, 24, -12, 90, 10, 30, 0, 3, 10 - halfDifferential, 10 + halfDifferential},
        {1, 24, -12, 90, 0, 0, 0, 0, 0, 0},
    };
    auto path = motion::Trajectory::fromPlanner(samples, 2, {});
    assert(path.valid());

    pros::MotorGroup left{-1,-3}, right{2,4};
    static std::map<std::string, double> readings;
    GuanTrainConfig config;
    config.publishTelemetry = [](const char* name, double value, std::uint32_t) {
        readings[name] = value;
    };
    GuanTrain chassis({&left,&right,13,2.75,360},{},{},{nullptr},config);
    chassis.calibrate(false);
    TrajectoryFollowOptions options;
    options.speedScale = .5;
    options.cancel = [] { return readings.count("trajectory.reference_radps") != 0; };
    const auto result = chassis.followLtvLqr(path, {}, options);
    assert(result.status == motion::FollowStatus::Cancelled && result.lqr_updates == 1);
    assert(readings.at("trajectory.controller") == 0);
    const auto close = [](double a, double b) { return std::abs(a - b) < 1e-9; };
    assert(close(readings.at("trajectory.reference_x_m"), 24 * .0254));
    assert(close(readings.at("trajectory.reference_y_m"), -12 * .0254));
    assert(close(readings.at("trajectory.reference_heading_rad"), guantrain::math::pi / 2));
    assert(close(readings.at("trajectory.reference_mps"), 5 * .0254));
    assert(close(readings.at("trajectory.reference_radps"), guantrain::math::pi / 12));

    path.plannerSamples.front().left_ips += 1;
    assert(!path.valid());
}

void testTrajectoryVoltageRetiming() {
    motion::Trajectory path;
    path.samples = {{0, {0, 0, 0}, {0, 0}},
                    {.2, {2.5, 0, 0}, {25, 0}},
                    {.4, {5, 0, 0}, {0, 0}}};
    assert(path.valid());

    pros::MotorGroup left{-1,-3}, right{2,4};
    GuanTrainConfig config;
    config.motors.useFeedforward = true;
    config.motors.leftFeedforward = {.79384, .37581, .08045};
    config.motors.rightFeedforward = config.motors.leftFeedforward;
    config.motors.maxWheelSpeedIps = 29.8;
    config.motors.maxWheelAccelerationIps2 = 139.3;
    GuanTrain chassis({&left,&right,13,2.75,360},{},{},{nullptr},config);
    chassis.calibrate(false);
    chassis.setPose(0, 0, 90);

    const auto result = chassis.followLtvLqr(path);
    assert(result.status == motion::FollowStatus::EndError && result.lqr_updates > 0);
    const double scale = path.samples.back().time_s / result.elapsed_s;
    const auto fit = config.motors.leftFeedforward;
    const double peakVolts = fit.kS + fit.kV * 25 * scale + fit.kA * 125 * scale * scale;
    assert(peakVolts <= motion::MotorDrive::maxVoltage);
    assert(peakVolts > 11.5); // Allow rounding up to the next control tick.
}

void testPlannedAccelerationAndWaypointEvents() {
    motion::Trajectory path;
    path.samples = {
        {0, {0, 0, 0}, {0, 0}, {}, motion::WheelAccelerationInches{40, 40}},
        {.05, {.15, 0, 0}, {6, 0}, {}, motion::WheelAccelerationInches{-40, -40}},
        {.1, {.3, 0, 0}, {0, 0}, {}, motion::WheelAccelerationInches{}},
    };
    path.events = {{"raise", .025, {.3, 0}, 0}, {"close", .025, {.3, 0}, .05},
                   {"never", .03, {20, 0}, .05}};
    assert(path.valid());
    const auto interpolated = guantrain::detail::sampleTrajectory(path.view(), .0125);
    assert(interpolated.wheelAcceleration && interpolated.wheelAcceleration->left == 20);

    pros::MotorGroup left{-1,-3}, right{2,4};
    GuanTrainConfig config;
    config.motors.useFeedforward = true;
    config.motors.leftFeedforward = config.motors.rightFeedforward = {0, .1, .05};
    GuanTrain chassis({&left,&right,13,2.75,360},{},{},{nullptr},config);
    chassis.calibrate(false);
    chassis.setPose(0, 0, 90);

    static std::uint32_t started;
    static int launchMillivolts;
    started = fake::clockMs;
    fake::delayHook = [] {
        const auto elapsed = fake::clockMs - started;
        if (elapsed == 10) launchMillivolts = fake::commands[1];
        if (elapsed == 140) lemlib::setPose({.3, 0, 90});
    };
    int raise = 0, close = 0;
    TrajectoryFollowOptions options;
    options.speedScale = .5;
    options.usePlannedWheelAcceleration = true;
    options.onEvent = [&](const motion::TrajectoryEvent& event) {
        const auto elapsed = fake::clockMs - started;
        if (event.name == "raise") {
            assert(elapsed == 50); // Reference time .025s at half speed.
            ++raise;
            return true;
        }
        assert(event.name == "close" && elapsed >= 140);
        return ++close == 2; // Sensor gate opens after the measured pose gate.
    };
    const auto result = chassis.followLtvLqr(path, {}, options);
    fake::delayHook = nullptr;
    assert(raise == 1 && close == 2);
    assert(result.status == motion::FollowStatus::Completed);
    assert(result.events_fired == 2 && result.events_pending == 1);
    assert(launchMillivolts == 500); // 40 in/s² * 0.5² * 0.05 V/(in/s²).
    assert(chassis.followLtvLqr(path).status == motion::FollowStatus::InvalidInput);
}

void testWpilibGainReference() {
    // RobotPy WPIMath 2026.2.2, SI tolerances (0.0625, 0.125, 2), (1, 2).
    // A one-unit error on each robot-frame axis yields its gain directly.
    constexpr double reference[][4] = {
        {-.9, 14.7711183411, -15.5692043673, 5.3825127355},
        {-.013, 14.7711183411, -15.9052088887, 1.1824037174},
        {-.0001, 14.7711183411, 15.6017885036, .9980685182},
        {0, 14.7711183411, 15.9200727394, .9966032618},
        {.0001, 14.7711183411, 15.9199555203, .9980685182},
        {.9, 14.7711183411, 15.5692043673, 5.3825127355},
        {1.3, 14.7711183411, 15.4978241779, 6.2747762561},
    };
    const guantrain::detail::LtvUnicycleController controller(.01, {}, 1.25);
    assert(controller.valid());
    for (const auto& [speed, forward, lateral, heading] : reference) {
        const auto gain = controller.gain(speed);
        assert(std::abs(gain[0][0] - forward) < 2e-5);
        assert(std::abs(gain[1][1] - lateral) < 2e-5);
        assert(std::abs(gain[1][2] - heading) < 2e-5);
    }
    // Also exercise a grid that doesn't contain a sample at exactly zero.
    const motion::LtvConfig config{{1.65, 4.25, 9.5}, {.75 / .0254, 1.6 * 180 / guantrain::math::pi}};
    const guantrain::detail::LtvUnicycleController offsetGrid(.02, config, 1.137);
    assert(std::abs(offsetGrid.gain(-.9)[1][1] + 13.2870721771) < 2e-5);
    assert(std::abs(offsetGrid.gain(0)[1][1] - 5.3841043601) < 2e-5);
    assert(std::abs(offsetGrid.gain(.0001)[1][2] - 8.7692781214) < 2e-5);
}

void testTrajectoryEndpointCorrection() {
    motion::Trajectory path;
    path.samples = {{0, {0, 0, 0}, {0, 0}},
                    {.5, {1.5, 0, 0}, {6, 0}},
                    {1, {3, 0, 0}, {0, 0}}};
    assert(path.valid());

    pros::MotorGroup left{-1,-3}, right{2,4};
    GuanTrain chassis({&left,&right,13,2.75,360},{},{},{nullptr},GuanTrainConfig{});
    chassis.calibrate(false);
    chassis.setPose(1, 0, 90);

    static std::uint32_t started;
    static int correctionStage;
    started = fake::clockMs;
    correctionStage = 0;
    fake::delayHook = [] {
        if (fake::clockMs - started < 1050) return;
        if (correctionStage == 0 && fake::commands[1] > 0 && fake::commands[2] > 0) {
            ++correctionStage;
            lemlib::setPose({3, 0, 60});
        } else if (correctionStage == 1 && fake::commands[1] > 0 && fake::commands[2] < 0) {
            ++correctionStage;
            lemlib::setPose({3, 0, 90});
        }
    };

    TrajectoryFollowOptions options;
    options.endpointCorrectionSeconds = 2.5;
    const auto result = chassis.followLtvLqr(path, {}, options);
    fake::delayHook = nullptr;
    assert(correctionStage == 2 && result.status == motion::FollowStatus::Completed);
    assert(result.elapsed_s > 1 && result.elapsed_s < 3.5);
    assert(std::abs(result.peak_position_error_in - 2) < 1e-9);
    assert(result.position_error_in < 1e-9);
    assert(fake::commands[1] == 0 && fake::commands[2] == 0);
}

void testTrajectoryExitConditions() {
    motion::Trajectory path;
    path.samples = {{0, {0, 0, 0}, {0, 0}},
                    {.5, {5, 0, 0}, {10, 0}},
                    {1, {10, 0, 0}, {0, 0}}};
    assert(path.valid());

    pros::MotorGroup left{-1,-3}, right{2,4};
    GuanTrain chassis({&left,&right,13,2.75,360},{},{},{nullptr},GuanTrainConfig{});
    chassis.calibrate(false);
    chassis.setPose(0, 0, 90);

    static std::uint32_t started;
    started = fake::clockMs;
    fake::delayHook = [] {
        const auto elapsed = fake::clockMs - started;
        if (elapsed == 20) lemlib::setPose({8.5, 2, 90});
        if (elapsed == 30) lemlib::setPose({8.5, 0, 45});
    };
    TrajectoryFollowOptions options;
    options.earlyExitRange = 2;
    const auto early = chassis.followLtvLqr(path, {}, options);
    fake::delayHook = nullptr;
    assert(early.status == motion::FollowStatus::EarlyExit && early.elapsed_s == .03);
    assert(std::abs(early.position_error_in - 1.5) < 1e-9 && early.heading_error_deg > 40);
    assert(!chassis.isInMotion() && fake::commands[1] == 0 && fake::commands[2] == 0);

    motion::FollowOptions legacy;
    legacy.limits = chassis.driveLimits();
    legacy.early_exit_range_in = 2;
    assert(chassis.ltv(path.view(), {}, legacy, {}, true).status == motion::FollowStatus::Running);
    assert(pros::Task::step("GuanTrain motions"));
    assert(chassis.trajectoryResult().status == motion::FollowStatus::EarlyExit);
    assert(!chassis.isInMotion());

    int calls = 0;
    options = {};
    options.exitWhen = [&] { return ++calls == 2; };
    assert(chassis.followLtvLqr(path, {}, options).status == motion::FollowStatus::EarlyExit);

    calls = 0;
    options.timeoutSeconds = .01;
    assert(chassis.followLtvLqr(path, {}, options).status == motion::FollowStatus::TimedOut);
    assert(calls == 1 && fake::commands[1] == 0 && fake::commands[2] == 0);

    options.earlyExitRange = -1;
    assert(chassis.followLtvLqr(path, {}, options).status == motion::FollowStatus::InvalidInput);

    options = {};
    options.settleSeconds = .04;
    options.endpointCorrectionSeconds = .2;
    chassis.setPose(10, 0, 90);
    started = fake::clockMs;
    fake::delayHook = [] {
        const auto elapsed = fake::clockMs - started;
        if (elapsed == 1020) lemlib::setPose({10, 0, 60});
        if (elapsed == 1040) lemlib::setPose({10, 0, 90});
    };
    const auto settled = chassis.followLtvLqr(path, {}, options);
    fake::delayHook = nullptr;
    assert(settled.status == motion::FollowStatus::Completed && settled.elapsed_s == 1.08);
    assert(fake::commands[1] == 0 && fake::commands[2] == 0);
}

void testWaitUntilWithin() {
    pros::MotorGroup left{-1,-3}, right{2,4};
    GuanTrain chassis({&left,&right,13,2.75,360},{},{},{nullptr},GuanTrainConfig{});
    chassis.calibrate(false);
    chassis.setPose(0, 0, 90);
    assert(chassis.waitUntilWithin(0, 0, 0));
    assert(!chassis.waitUntilWithin(0, 0, -1));
    assert(!chassis.waitUntilWithin(5, 0, 1));

    chassis.turnToHeading(90, 100);
    assert(!chassis.waitUntilWithin(5, 0, 1, 20));
    assert(chassis.isInMotion()); // Timing out the wait leaves the motion queued.
    fake::delayHook = [] { pros::Task::step("GuanTrain motions"); };
    assert(!chassis.waitUntilWithin(5, 0, 1));
    assert(!chassis.isInMotion());

    chassis.turnToHeading(90, 100);
    lemlib::duringMotion = [](lemlib::Chassis& native) { native.setPose(5, 0, 90, false); };
    assert(chassis.waitUntilWithin(5, 0, 1));
    lemlib::duringMotion = {};
    fake::delayHook = nullptr;
    lemlib::motionCallCount = 0;
}

void testDriverTrajectoryMode(bool useFeedforward) {
    pros::MotorGroup left{-1,-3}, right{2,4};
    GuanTrainConfig config;
    config.motors.useFeedforward = useFeedforward;
    config.motors.leftFeedforward = config.motors.rightFeedforward = {.56306, .19042, .04247};
    GuanTrain chassis({&left,&right,13,2.75,360},{},{},{nullptr},config);
    chassis.calibrate(false);
    chassis.setPose(0, 0, 270);
    const motion::CubicBezierPath path{{0, 0}, {-8, 0}, {-16, 0}, {-24, 0}};

    fake::autonomous = false;
    TrajectoryFollowOptions options;
    options.runInDriverControl = true;
    const auto started = fake::clockMs;
    options.cancel = [started] {
        if (fake::clockMs - started >= 10) fake::autonomous = true;
        return false;
    };
    fake::taskYieldRequested = [] { return fake::autonomous; };
    const auto queued = chassis.followBezier(path, {}, options, true);
    assert(queued.status == motion::FollowStatus::Running);
    assert(pros::Task::step("GuanTrain motions"));
    const auto cancelled = chassis.trajectoryResult();
    assert(cancelled.status == motion::FollowStatus::Cancelled && cancelled.lqr_updates == 1);
    assert(!chassis.isInMotion() && fake::commands[1] == 0 && fake::commands[2] == 0);
    fake::taskYieldRequested = nullptr;

    options.cancel = {};
    fake::autonomous = false;
    const auto autonomousOnly = chassis.followBezier(path);
    assert(autonomousOnly.status == motion::FollowStatus::Cancelled && autonomousOnly.lqr_updates == 0);
    fake::disabled = true;
    const auto disabled = chassis.followBezier(path, {}, options);
    assert(disabled.status == motion::FollowStatus::Cancelled && disabled.lqr_updates == 0);
    fake::disabled = false;
    fake::autonomous = true;
}

GuanTrain* active = nullptr;
int peakLeft=0, peakRight=0;
motion::FollowStatus pointStatus = motion::FollowStatus::InvalidInput;
bool tick() {
    const int l=fake::commands[1],r=fake::commands[2];
    if (std::abs(l)>std::abs(peakLeft)) peakLeft=l;
    if (std::abs(r)>std::abs(peakRight)) peakRight=r;
    return !active->isInMotion();
}
void testPointStep() {
    const double pi = std::acos(-1.0);
    motion::PointMovePlan plan{0, 0, 0, 20, 20, 0, 1, 0, 1, 12.16,
        false, 0, 0, motion::PointProfile{20, 5, 10, .15}, {}, {0, 0, 1}, {0, 0, .5}, testLateralPid, testAngularPid};
    motion::PointMoveState initial{pi};
    const auto aligning = plan.step(initial, {0, 0, pi / 2}, 10);
    assert(!aligning.state.aligned && aligning.state.profileTime == 0);
    assert(aligning.leftCommand == 1 && aligning.rightCommand == -1);
    const auto reverse = plan.step(initial, {0, 0, pi}, 30);
    assert(reverse.state.aligned && initial.profileTime == 0);
    assert(reverse.leftCommand == -1 && reverse.rightCommand < 0 && reverse.rightCommand > -1);
    assert(!reverse.complete);

    motion::PointMoveState stoppedShort{pi, 19, plan.profile->duration(), true};
    const auto correcting = plan.step(stoppedShort, {0, 19, pi}, 10);
    assert(!correcting.complete && correcting.reference.velocity == 0);
    assert(correcting.state.distanceIntegralVolts == 0); // Saturation prevents windup.
    assert(correcting.leftCommand == -std::min(plan.cap, plan.lateralPid.kP));
    assert(correcting.rightCommand == correcting.leftCommand);
    auto unsaturatedPlan = plan;
    unsaturatedPlan.cap = 3;
    const auto integrating = unsaturatedPlan.step(stoppedShort, {0, 19, pi}, 10);
    assert(integrating.state.distanceIntegralVolts > 0 && integrating.leftCommand < -plan.lateralPid.kP);
    motion::PointMoveState approaching{pi, 19.8, reverse.state.profileTime, true};
    const auto arriving = plan.step(approaching, {0, 19.95, pi}, 10);
    assert(!arriving.complete && arriving.reference.velocity == 0 && arriving.state.settling.settledMs == 0);
    assert(arriving.leftCommand > 0 && arriving.rightCommand > 0); // Damps reverse travel.
    const auto crossed = plan.step(arriving.state, {0.1, 20.8, pi}, 10);
    assert(!crossed.complete && crossed.leftCommand > 0 && crossed.rightCommand > 0);

    motion::PointMoveState stopped{pi, 20, plan.profile->duration(), true};
    stopped.settling.settledMs = plan.tuning.settleTimeMs - 10;
    const auto drifted = plan.step(stopped, {0.6, 20, pi}, 10);
    assert(!drifted.complete && drifted.state.settling.settledMs == 0);
    const auto first = plan.step(drifted.state, {0, 20, pi}, 10);
    assert(!first.complete && first.state.settling.settledMs == 10);
    auto settled = first;
    for (std::uint32_t elapsed = 20; elapsed <= plan.tuning.settleTimeMs; elapsed += 10) {
        settled = plan.step(settled.state, {0, 20, pi}, 10);
        assert(settled.complete == (elapsed == plan.tuning.settleTimeMs));
    }
    assert(settled.leftCommand == 0 && settled.rightCommand == 0);

    plan.earlyExitRange = 2;
    assert(plan.step(approaching, {0, 18.5, pi}, 10).complete);
    assert(!plan.step(approaching, {2, 18.5, pi}, 10).complete);

    plan.earlyExitRange = 0;
    plan.minDriveVolts = .9;
    plan.right = plan.left;
    const auto reverseWithMinSpeed = plan.step(initial, {0, 0, pi}, 10);
    assert(reverseWithMinSpeed.state.aligned);
    assert(reverseWithMinSpeed.leftCommand == -.9 && reverseWithMinSpeed.rightCommand == -.9);
    const auto turningInPlace = plan.step(initial, {0, 0, pi / 2}, 10);
    assert(turningInPlace.leftCommand + turningInPlace.rightCommand == 0);
    assert(plan.step(approaching, {0, 20.2, pi}, 10).complete);
}

void testProfiledTurns() {
    using lemlib::AngularDirection;
    using lemlib::DriveSide;
    using motion::FollowStatus;
    pros::MotorGroup left{-1, -3}, right{2, 4};
    GuanTrainConfig config;
    config.motors.useFeedforward = true;
    config.motors.leftFeedforward = config.motors.rightFeedforward = {.8, .18, .04};
    static FollowStatus status;
    config.publishTelemetry = [](const char* topic, double value, std::uint32_t) {
        if (std::strcmp(topic, "turn.status") == 0) status = static_cast<FollowStatus>(static_cast<int>(value));
    };
    GuanTrain chassis({&left, &right, 13, 2.75, 360}, {}, lemlibSettings({.12, .012, .02, 0}), {nullptr}, config);
    chassis.calibrate(false);
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);

    static GuanTrain* current;
    static int expectedLeft, expectedRight;
    static bool delivered;
    static lemlib::Pose arrival;
    current = &chassis;
    const auto run = [&](int leftSign, int rightSign, lemlib::Pose target) {
        expectedLeft = leftSign;
        expectedRight = rightSign;
        arrival = target;
        delivered = false;
        fake::taskYieldRequested = [] {
            const int leftVolts = fake::commands[1], rightVolts = fake::commands[2];
            if (!delivered && (leftVolts || rightVolts)) {
                const auto sign = [](int value) { return (value > 0) - (value < 0); };
                assert(sign(leftVolts) == expectedLeft && sign(rightVolts) == expectedRight);
                if (!expectedLeft) assert(fake::braking[1] && fake::brakeModes[1] == pros::E_MOTOR_BRAKE_HOLD);
                if (!expectedRight) assert(fake::braking[2] && fake::brakeModes[2] == pros::E_MOTOR_BRAKE_HOLD);
                delivered = true;
                lemlib::setPose(arrival);
            }
            return !current->isInMotion();
        };
        assert(pros::Task::step("GuanTrain motions"));
        assert(delivered && status == FollowStatus::Completed);
        for (int port : {1, 2, 3, 4}) {
            assert(fake::commands[port] == 0 && fake::brakeModes[port] == pros::E_MOTOR_BRAKE_BRAKE);
        }
        fake::taskYieldRequested = nullptr;
    };

    chassis.setPose(0, 0, 350);
    chassis.turnToHeading(10, 500);
    run(1, -1, {0, 0, 10});
    chassis.setPose(0, 0, 0);
    chassis.turnToPoint(10, 0, 500, {.forwards = false});
    run(-1, 1, {0, 0, 270});
    chassis.setPose(0, 0, 0);
    chassis.swingToHeading(45, DriveSide::RIGHT, 500);
    run(1, 0, {0, 0, 45});
    chassis.setPose(0, 0, 0);
    chassis.swingToPoint(10, 0, DriveSide::LEFT, 500);
    run(0, -1, {0, 10, 135}); // Recompute bearing as the chassis pivots.

    chassis.setPose(0, 0, 0);
    chassis.turnToHeading(90, 100, {.direction = AngularDirection::CCW_COUNTERCLOCKWISE,
                                   .maxSpeed = 40, .minSpeed = 20});
    fake::taskYieldRequested = [] {
        if (fake::commands[1] != 0) {
            assert(fake::commands[1] <= -1889 && fake::commands[1] >= -3780);
            assert(fake::commands[2] >= 1889 && fake::commands[2] <= 3780);
        }
        return !current->isInMotion();
    };
    assert(pros::Task::step("GuanTrain motions"));
    assert(status == FollowStatus::TimedOut && fake::commands[1] == 0 && fake::commands[2] == 0);
    fake::taskYieldRequested = nullptr;
}

void testPointOptions(GuanTrain& chassis) {
    chassis.setPose(0, 0, 180);
    fake::taskYieldRequested = tick;
    peakLeft = peakRight = 0;
    chassis.moveToPoint(0, 3, 500, {.earlyExitRange = 4});
    assert(pros::Task::step("GuanTrain motions"));
    assert(pointStatus == motion::FollowStatus::Completed && peakLeft == 0 && peakRight == 0);

    chassis.setPose(0, 0, 0);
    fake::taskYieldRequested = [] {
        if (fake::commands[1] > 0 && fake::commands[2] > 0)
            lemlib::setPose({0, 16.5, 0});
        return !active->isInMotion();
    };
    chassis.moveToPoint(0, 20, 500, {.earlyExitRange = 4});
    assert(pros::Task::step("GuanTrain motions"));
    assert(pointStatus == motion::FollowStatus::Completed && chassis.getPose().y == 16.5);

    chassis.setPose(0, 0, 0);
    fake::taskYieldRequested = tick;
    peakLeft = peakRight = 0;
    lemlib::MoveToPointParams reverse{.maxSpeed = 30, .minSpeed = 80};
    reverse.forwards = false;
    chassis.moveToPoint(0, -20, 100, reverse);
    assert(pros::Task::step("GuanTrain motions"));
    const int reverseCap = std::lround(12000.0 * 30 / 127);
    assert(pointStatus == motion::FollowStatus::TimedOut && peakLeft == -reverseCap && peakRight == -reverseCap);

    peakLeft = peakRight = 0;
    chassis.moveToPoint(20, 0, 100, {.maxSpeed = 4});
    assert(pros::Task::step("GuanTrain motions"));
    const int turnCap = std::lround(12000.0 * 4 / 127);
    assert(pointStatus == motion::FollowStatus::TimedOut && peakLeft == turnCap && peakRight == -turnCap);
    assert(fake::commands[1] == 0 && fake::commands[2] == 0);
}

void testReverseRetreatWaitsForAlignment() {
    const auto length = std::hypot(1.0, 15.0);
    const motion::WheelFeedforward fit{.79384, .18568, .04195};
    const motion::PointMovePlan plan{-49, -15, -48, 0, length, 1 / length, 15 / length,
        std::atan2(1.0, 15.0), 12, 12.16, false, 12.0 * 24 / 127, 1,
        motion::PointProfile{length, 38, 60, .15}, {}, fit, fit, testLateralPid, testAngularPid};

    const double approachingHeading = guantrain::math::degreesToRadians(172);
    const auto align = plan.step({approachingHeading}, {-49, -15, approachingHeading}, 10);
    assert(!align.state.aligned && align.reference.velocity == 0);
    assert(align.leftCommand > 0 && align.rightCommand < 0);

    const double reverseHeading = plan.bearing + guantrain::math::pi;
    const auto crossing = plan.step(align.state, {-49, -15, reverseHeading}, 10);
    assert(!crossing.state.aligned && crossing.reference.velocity == 0);
    auto settled = crossing.state;
    settled.measuredHeadingRate = 0;
    const auto retreat = plan.step(settled, {-49, -15, reverseHeading}, 10);
    assert(retreat.state.aligned && retreat.reference.velocity > 0);
    assert(retreat.leftCommand < 0 && retreat.rightCommand < 0);
    assert(retreat.leftCommand == retreat.rightCommand && retreat.state.headingIntegralVolts == 0);
}

void testPointAlignmentOvercomesStaticFriction() {
    const motion::WheelFeedforward left{.79384, .18568, .04195};
    const motion::WheelFeedforward right{.82368, .18568, .04195};
    const motion::PointMovePlan plan{0, 0, 0, 20, 20, 0, 1, 0, 12, 12.16,
        true, 0, 0, motion::PointProfile{20, 38, 60, .15}, {}, left, right, testLateralPid, testAngularPid};

    for (const double headingError : {-6.0, 6.0}) {
        const double heading = guantrain::math::degreesToRadians(-headingError);
        const auto stopped = plan.step({heading}, {0, 0, heading}, 10);
        assert(!stopped.state.aligned && stopped.reference.velocity == 0);
        const double direction = std::copysign(1.0, headingError);
        assert(direction * stopped.leftCommand > left.kS);
        assert(-direction * stopped.rightCommand > right.kS);

        const double previousHeading = heading - direction * guantrain::math::degreesToRadians(1);
        const auto turning = plan.step({previousHeading}, {0, 0, heading}, 10);
        const double correction = headingError * (plan.angularPid.kP + 0.01 * plan.angularPid.kI);
        assert(std::abs(turning.leftCommand - correction) < 1e-9);
        assert(std::abs(turning.rightCommand + correction) < 1e-9);
    }
}

void testPointRecentersHalfInchOvershoot() {
    const double pi = std::acos(-1.0);
    const motion::WheelFeedforward fit{.79384, .37581, .08045};
    const motion::PointMovePlan plan{0, 0, 0, -24, 24, 0, -1, pi, 12, 12.16,
        true, 0, 0, motion::PointProfile{24, 15.8, 54.7, .15}, {}, fit, fit, testLateralPid, testAngularPid};

    motion::PointMoveState overshot{pi, 24.5, plan.profile->duration(), true};
    const auto correcting = plan.step(overshot, {0, -24.5, pi}, 10);
    assert(!correcting.complete && correcting.state.settling.settledMs == 0);
    assert(correcting.leftCommand < -fit.kS && correcting.rightCommand < -fit.kS);

    overshot.measuredVelocity = 2;
    const auto rolling = plan.step(overshot, {0, -24.5, pi}, 10);
    const double feedback = -.5 * (plan.lateralPid.kP + 0.01 * plan.lateralPid.kI) - 1.5 * plan.lateralPid.kD;
    assert(std::abs(rolling.leftCommand - feedback) < 1e-9);

    motion::PointMoveState nearTarget{pi, 24.08, plan.profile->duration(), true};
    const auto settling = plan.step(nearTarget, {0, -24.08, pi}, 10);
    assert(settling.state.settling.settledMs == 10 && std::abs(settling.leftCommand) < fit.kS);
}

void testQuietEndpointUnderOdometryNoise() {
    const motion::WheelFeedforward fit{.56306, .19042, .04247};
    motion::PointMovePlan plan{0, 0, 0, 24, 24, 0, 1, 0, 12, 12.16,
        true, 0, 0, motion::PointProfile{24, 30, 80, .05}, {}, fit, fit, {2, .1, .15, 0}, testAngularPid};
    plan.tuning.positionToleranceIn = 0.4;
    plan.tuning.settleSpeedIps = 1.5;
    plan.tuning.approachBrake = {200, 0.04};
    motion::PointMoveState state{0, 23.61, plan.profile->duration(), true};
    for (double reading : {23.61, 23.59, 23.61, 23.59, 23.61}) {
        const auto step = plan.step(state, {0, reading, 0}, 10);
        assert(step.state.settling.braking && !step.complete);
        assert(step.leftCommand == 0 && step.rightCommand == 0);
        state = step.state;
    }
    for (int tick = 1; tick <= 3; ++tick) {
        const auto step = plan.step(state, {0, 23.5, 0}, 10);
        assert(step.state.settling.braking == (tick < 3) && !step.complete);
        if (tick == 3) assert(step.leftCommand > 0 && step.rightCommand > 0);
        state = step.state;
    }

    // At 40 in/s the blend begins just below 6.6 in remaining.
    assert(!motion::approachBrake(6.601, 40, 1.5, plan.tuning.approachBrake));
    const auto brake = motion::approachBrake(6.599, 40, 1.5, plan.tuning.approachBrake);
    assert(brake && std::abs(motion::limitApproachVoltage(8, fit, *brake, 1, 1) - 8) < 0.02);
}

void testPointProfileCombinesFeedforwardAndFeedback() {
    const motion::WheelFeedforward fit{.56306, .19042, .04247};
    motion::PointMovePlan plan{0, 0, 0, 24, 24, 0, 1, 0, 12, 12.16,
        true, 0, 0, motion::PointProfile{24, 30, 80, .05}, {}, fit, fit, {1, 0, 0, 0}, {.1, .01, .02, 0}};
    const auto reference = plan.profile->sample(.30);
    const double expectedFeedforward = fit.kS + fit.kV * reference.velocity + fit.kA * reference.acceleration;
    for (double error : {-1.0, 1.0}) {
        const double heading = guantrain::math::degreesToRadians(12);
        const double progress = reference.position - error;
        const auto step = plan.step({0, progress, .29, true}, {1, progress, heading}, 10);
        assert(std::abs(step.driveFeedforwardVolts - expectedFeedforward) < 1e-9);
        assert(std::abs(step.distanceFeedbackVolts - error) < 1e-9);
        assert(std::abs((step.leftCommand + step.rightCommand) / 2 - expectedFeedforward - error) < 1e-9);
        assert(step.leftCommand == step.rightCommand && step.state.distanceIntegralVolts == 0 &&
               step.state.headingIntegralVolts == 0);
    }
}

void testAsymmetricVoltageLimitedProfiles() {
    const motion::WheelFeedforward fit{.56306, .19042, .04247};
    constexpr double budget = 10.8;
    const double inchesPerDegree = guantrain::math::degreesToRadians(1) * 12.16 / 2;
    const auto verify = [&](double distance, motion::ProfileLimits limits, double wheelInchesPerUnit) {
        const auto profile = motion::makeMotionProfile(distance, limits, budget,
            wheelInchesPerUnit, std::array{fit, fit});
        assert(profile);
        constexpr int samples = 4000;
        const double dt = profile->duration() / samples;
        auto previous = profile->sample(0);
        bool accelerating = false;
        bool braking = false;
        for (int i = 1; i <= samples; ++i) {
            const auto sample = profile->sample(i * dt);
            assert(sample.position >= previous.position - 1e-9 && sample.position <= distance + 1e-9);
            assert(sample.velocity >= 0 && sample.velocity <= limits.velocity + 1e-9);
            assert(sample.acceleration <= limits.acceleration + 1e-7);
            assert(sample.acceleration >= -limits.braking - 1e-7);
            const double voltage = motion::pointFeedforward(fit, sample.velocity * wheelInchesPerUnit,
                                                            sample.acceleration * wheelInchesPerUnit, 1);
            assert(std::abs(voltage) <= budget + 1e-9);
            const double positionStep = (previous.velocity + sample.velocity) * dt / 2;
            assert(std::abs(sample.position - previous.position - positionStep) <=
                   std::max(limits.acceleration, limits.braking) * dt * dt);
            accelerating |= sample.acceleration > 0;
            braking |= sample.acceleration < 0;
            previous = sample;
        }
        assert(accelerating && braking);
        const auto end = profile->sample(profile->duration());
        assert(end.position == distance && end.velocity == 0 && end.acceleration == 0);
        return profile->duration();
    };
    assert(verify(24, {60, 1290, 690, .15}, 1) < .76);
    assert(verify(180, {562, 1241, 2736, .15}, inchesPerDegree) < .71);
    verify(.01, {60, 1290, 690, .15}, 1);
    verify(100, {20, 1290, 690, .15}, 1);
}

void testPoseControlOvershootAndSettlingTime() {
    using motion::FollowStatus;
    struct Plant {
        GuanTrain& chassis;
        const motion::WheelFeedforward fit;
        const double wheelInchesPerUnit, target, brakeScale;
        const bool turning;
        std::deque<double> voltageDelay;
        double position = 0, speedIps = 0, overshoot = 0;
        double peakFeedforwardVolts = 0;
        FollowStatus status = FollowStatus::InvalidInput;

        bool tick() {
            if (!chassis.isInMotion()) return true;
            voltageDelay.push_back((fake::commands[1] + (turning ? -1 : 1) * fake::commands[2]) / 2000.0);
            const double voltage = voltageDelay.front();
            voltageDelay.pop_front();
            for (int ms = 0; ms < 10; ++ms) {
                const double friction = fit.kS * std::clamp(speedIps / 0.7, -1.0, 1.0);
                double acceleration = (voltage - friction - fit.kV * speedIps) / fit.kA;
                if (acceleration * speedIps < 0) acceleration *= brakeScale;
                const double next = speedIps + acceleration * 0.001;
                position += (next + speedIps) * 0.0005 / wheelInchesPerUnit;
                speedIps = next;
                overshoot = std::max(overshoot, position - target);
            }
            const float reading = static_cast<float>(position);
            lemlib::setPose(turning ? lemlib::Pose{0, 0, reading} : lemlib::Pose{0, reading, 0});
            return false;
        }
    };
    static Plant* activePlant;
    enum class Controller { OriginalProfile, TunedProfile, ProfilePd, OdometryPid, DriverTurnPd, DriverTurnProfile };
    const auto run = [&](bool turning, Controller controller, int maxSpeed = 127,
                         std::optional<double> brakeScale = std::nullopt, unsigned turnDelayTicks = 0,
                         double turnDegrees = 180) {
        constexpr motion::WheelFeedforward fit{.56306, .19042, .04247};
        constexpr double trackWidth = 12.16;
        pros::MotorGroup left{-1, -3}, right{2, 4};
        GuanTrainConfig config;
        const bool pidOnly = controller == Controller::OdometryPid || controller == Controller::DriverTurnPd;
        config.pointMove.useMotionProfile = !pidOnly;
        config.turnMove.useMotionProfile = !pidOnly;
        config.motors.useFeedforward = !pidOnly;
        if (!pidOnly) config.motors.leftFeedforward = config.motors.rightFeedforward = fit;
        config.motors.wheelTurnsPerMotorTurn = 450.0 / 600;
        config.motors.trackWidthIn = trackWidth;
        config.pointMove.feedbackVoltageReserveFraction = 0.10;
        config.pointMove.positionToleranceIn = 0.4;
        config.pointMove.settleSpeedIps = 1.5;
        config.turnMove.feedbackVoltageReserveFraction = 0.10;
        config.turnMove.positionToleranceDeg = 1.5;
        config.turnMove.settleSpeedDegPerSecond = 8;
        config.turnMove.settleTimeMs = 60;
        auto lateral = testLateralPid;
        motion::VoltagePidGains angular{.12, .012, .02, 0};
        if (pidOnly) {
            lateral = {2, .1, .42, 0};
            angular = {.45, 0, .075, 0};
            config.pointMove.maxDistanceFeedbackVolts = motion::MotorDrive::maxVoltage;
            if (controller == Controller::DriverTurnPd) {
                angular = {.5, 0, .05, 0};
                config.turnMove.rateFilterSeconds = 0.012;
            }
        } else if (controller == Controller::ProfilePd) {
            config.pointMove.maxBrakingIps2 = 150;
            config.pointMove.feedbackVoltageReserveFraction = 0.075;
            lateral = {.35, 0, .8, 0};
            angular = {.2, 0, .066, 0};
            config.pointMove.maxDistanceFeedbackVolts = 5.0;
            config.pointMove.velocityFilterSeconds = 0.008;
        } else if (controller == Controller::DriverTurnProfile) {
            angular = {.2, 0, .066, 0};
            config.turnMove.maxVelocityDegPerSecond = 500;
            config.turnMove.maxAccelerationDegPerSecondSquared = 2250;
            config.turnMove.maxBrakingDegPerSecondSquared = 2100;
            config.turnMove.feedbackVoltageReserveFraction = 0.075;
            config.turnMove.approachBrake = {3600, 0};
            config.turnMove.rateFilterSeconds = 0.004;
        } else if (controller == Controller::TunedProfile) {
            config.pointMove.approachBrake = {200, 0.04};
            lateral.kP = 2.0;
            config.turnMove.approachBrake = {2550, 0.06};
            angular.kP = 0.28;
        } else {
            config.motors.maxWheelSpeedIps = (12 - fit.kS) / fit.kV;
            config.motors.maxWheelAccelerationIps2 = (12 - fit.kS) / fit.kA;
            config.pointMove.maxVelocityIps = 140;
            config.pointMove.maxAccelerationIps2 = 1290;
            config.pointMove.maxBrakingIps2 = 690;
            config.turnMove.maxVelocityDegPerSecond = 562;
            config.turnMove.maxAccelerationDegPerSecondSquared = 1241;
            config.turnMove.maxBrakingDegPerSecondSquared = 2736;
        }
        config.publishTelemetry = [](const char* topic, double value, std::uint32_t) {
            if (std::strcmp(topic, "point.status") == 0 || std::strcmp(topic, "turn.status") == 0)
                activePlant->status = static_cast<FollowStatus>(static_cast<int>(value));
            if (std::strcmp(topic, "point.drive_feedforward_volts") == 0 ||
                std::strcmp(topic, "turn.peak_feedforward_volts") == 0) {
                activePlant->peakFeedforwardVolts = std::max(activePlant->peakFeedforwardVolts, std::abs(value));
            }
        };
        GuanTrain chassis({&left, &right, trackWidth, 2.75, 450}, lemlibSettings(lateral),
                         lemlibSettings(angular), {nullptr}, config);
        const double radius = turning ? guantrain::math::degreesToRadians(1) * trackWidth / 2 : 1;
        Plant plant{chassis, fit, radius, turning ? turnDegrees : 24.0, brakeScale.value_or(turning ? 1.0 : 0.8),
                    turning, std::deque<double>(turning ? turnDelayTicks : 3, 0.0)};
        activePlant = &plant;
        chassis.calibrate(false);
        chassis.setPose(0, 0, 0);
        if (pidOnly) fake::rpm[1] = std::numeric_limits<double>::quiet_NaN();
        const auto started = fake::clockMs;
        if (turning) chassis.turnToHeading(turnDegrees, 1850, {.direction = lemlib::AngularDirection::CW_CLOCKWISE,
                                                               .maxSpeed = maxSpeed});
        else chassis.moveToPoint(0, 24, 1850, {.maxSpeed = static_cast<float>(maxSpeed)});
        fake::taskYieldRequested = [] { return activePlant->tick(); };
        assert(pros::Task::step("GuanTrain motions"));
        fake::taskYieldRequested = nullptr;
        fake::rpm[1] = 0;
        activePlant = nullptr;
        assert(plant.status == FollowStatus::Completed);
        if (controller == Controller::ProfilePd || controller == Controller::DriverTurnProfile) {
            const double commandCap = motion::MotorDrive::maxVoltage * maxSpeed / 127;
            const double reserve = turning ? config.turnMove.feedbackVoltageReserveFraction
                                           : config.pointMove.feedbackVoltageReserveFraction;
            const double feedforwardBudget = commandCap * (1 - reserve);
            assert(plant.peakFeedforwardVolts > 0);
            assert(plant.peakFeedforwardVolts <= feedforwardBudget + 1e-9);
        }
        return std::pair{plant.overshoot, fake::clockMs - started};
    };
    for (bool turning : {false, true}) {
        const auto [before, beforeMs] = run(turning, Controller::OriginalProfile);
        const auto [after, afterMs] = run(turning, Controller::TunedProfile);
        assert(before > (turning ? 6.0 : 4.0));
        assert(after <= (turning ? 1.5 : 0.4));
        assert(afterMs + 250 < beforeMs);
        for (int maxSpeed : {75, 127}) {
            const auto [pidOvershoot, pidMs] = run(turning, Controller::OdometryPid, maxSpeed);
            assert(pidOvershoot <= (turning ? 1.5 : 0.4));
            assert(pidMs < beforeMs);
        }
    }
    for (int maxSpeed : {75, 127}) {
        const auto [overshoot, elapsedMs] = run(false, Controller::ProfilePd, maxSpeed);
        assert(overshoot <= 0.4);
        assert(elapsedMs <= (maxSpeed == 127 ? 900u : 1250u));
    }
    for (double brakeScale : {0.73, 0.87}) {
        const auto [overshoot, elapsedMs] = run(false, Controller::ProfilePd, 127, brakeScale);
        assert(overshoot <= 0.4);
        assert(elapsedMs <= 925);
    }
    const auto [turnPdOvershoot, turnPdMs] = run(true, Controller::DriverTurnPd, 75);
    const auto [turnOvershoot, turnMs] = run(true, Controller::DriverTurnProfile);
    assert(turnPdOvershoot < 1.5 && turnOvershoot < 1.5);
    assert(turnMs <= 760 && turnMs + 250 < turnPdMs);
    for (double brakeScale : {0.88, 1.0, 1.12}) {
        const auto [overshoot, elapsedMs] = run(true, Controller::DriverTurnProfile, 127, brakeScale, 2);
        assert(overshoot <= 1.5 && elapsedMs <= 1100);
    }
    const auto [quarterTurnOvershoot, quarterTurnMs] = run(true, Controller::DriverTurnProfile, 127, 1.0, 0, 90);
    assert(quarterTurnOvershoot <= 1.5 && quarterTurnMs <= 600);
}

int main() {
    testAsymmetricVoltageLimitedProfiles();
    testPointStep();
    testReverseRetreatWaitsForAlignment();
    testPointAlignmentOvercomesStaticFriction();
    testPointRecentersHalfInchOvershoot();
    testQuietEndpointUnderOdometryNoise();
    testPointProfileCombinesFeedforwardAndFeedback();
    std::uint32_t deadline = UINT32_MAX - 6;
    fake::clockMs = deadline + 5;
    guantrain::detail::waitForNextTick(deadline, 10);
    assert(deadline == 3 && fake::clockMs == deadline);
    fake::clockMs += 23;
    guantrain::detail::waitForNextTick(deadline, 10);
    assert(deadline == 33 && fake::clockMs == deadline);
    fake::clockMs = 0;
    testAutonomousWallReset();
    testDistanceAxisSelection();
    testPlannerReferenceTelemetry();
    testTrajectoryVoltageRetiming();
    testPlannedAccelerationAndWaypointEvents();
    testWpilibGainReference();
    testTrajectoryEndpointCorrection();
    testTrajectoryExitConditions();
    testWaitUntilWithin();
    testDriverTrajectoryMode(false);
    testDriverTrajectoryMode(true);
    testProfiledTurns();
    testPoseControlOvershootAndSettlingTime();
    pros::MotorGroup left{-1,-3}, right{2,4};
    GuanTrainConfig c;
    c.motors.useFeedforward=true;
    c.motors.leftFeedforward={.30722,.19053,.03261};
    c.motors.rightFeedforward={.35632,.18578,.02849};
    c.publishTelemetry = [](const char* topic, double value, std::uint32_t) {
        if (std::strcmp(topic, "point.status") == 0)
            pointStatus = static_cast<motion::FollowStatus>(static_cast<int>(value));
    };
    GuanTrain chassis({&left,&right,13,2.75,360},lemlibSettings(testLateralPid),lemlibSettings(testAngularPid),{nullptr},c);
    active=&chassis;
    chassis.calibrate(false);
    testOdometrySnapshot(chassis);
    testPointOptions(chassis);
    fake::taskYieldRequested=tick;
    peakLeft=peakRight=0;
    chassis.setPose(0,0,0);
    chassis.moveToPoint(0,20,500);
    chassis.stopDriver();
    assert(chassis.isInMotion());
    pros::Task::step("GuanTrain motions");
    assert(!chassis.isInMotion());
    assert(lemlib::motionCallCount==0);
    assert(peakLeft>0 && peakRight>0 && peakLeft!=peakRight);
    assert(fake::commands[1]==0 && fake::commands[2]==0);
    assert(pointStatus == motion::FollowStatus::TimedOut);

    // Simulate arriving before the reference finishes and verify the worker settles and brakes.
    const auto arrivalStarted = fake::clockMs;
    fake::taskYieldRequested = [] {
        if (fake::commands[1] > 0 && fake::commands[2] > 0) {
            lemlib::setPose({0, 19.95, 0});
        }
        return !active->isInMotion();
    };
    chassis.moveToPoint(0,20,500);
    pros::Task::step("GuanTrain motions");
    assert(!chassis.isInMotion() && fake::clockMs - arrivalStarted < 500);
    assert(fake::clockMs - arrivalStarted >= c.pointMove.settleTimeMs);
    assert(pointStatus == motion::FollowStatus::Completed);
    for (int port : {1, 2, 3, 4}) {
        assert(fake::braking[port] && fake::brakeModes[port] == pros::E_MOTOR_BRAKE_BRAKE);
    }
    chassis.stopDriver();
    assert(fake::braking[1] && fake::braking[2]);
    chassis.setPose(0,0,0);
    fake::taskYieldRequested = tick;
    peakLeft=peakRight=0;
    lemlib::MoveToPointParams reverse;
    reverse.forwards = false;
    chassis.moveToPoint(0,-20,500,reverse);
    pros::Task::step("GuanTrain motions");
    assert(peakLeft<0 && peakRight<0);
    assert(fake::commands[1]==0 && fake::commands[2]==0);
    peakLeft=peakRight=0;
    chassis.moveToPoint(20,0,500);
    pros::Task::step("GuanTrain motions");
    assert(peakLeft>0 && peakRight<0);
    peakLeft=peakRight=0;
    chassis.moveToPoint(0,20,500);
    chassis.cancelAllMotions();
    pros::Task::step("GuanTrain motions");
    assert(peakLeft==0 && peakRight==0);
    chassis.moveToPoint(0,20,500);
    chassis.tank(12,13);
    assert(fake::commands[1]==12 && fake::commands[2]==13);
    assert(!chassis.isInMotion());
    chassis.stopDriver();
    assert(fake::commands[1]==0 && fake::commands[2]==0);
    assert(chassis.driveVelocity(10,10,.02));
    const int wheelCommand = fake::commands[1];
    chassis.stopDriver();
    assert(chassis.owner() == GuanTrain::Owner::WheelVelocity);
    assert(wheelCommand != 0 && fake::commands[1] == wheelCommand);
    chassis.cancelAllMotions();
    // A raw LemLib motion following a point move still dispatches normally.
    chassis.moveToPoint(0,20,100);
    chassis.moveToPose(0, 20, 90, 100);
    pros::Task::step("GuanTrain motions");
    assert(lemlib::motionCallCount==1);
    assert(lemlib::motionCalls[0].kind==lemlib::MotionKind::MovePose);
    // Hardware failures abort and stop every motor.
    fake::failPort=2;
    chassis.moveToPoint(0,20,500);
    pros::Task::step("GuanTrain motions");
    for (int p : {1,2,3,4}) assert(fake::commands[p]==0);
    assert(pointStatus == motion::FollowStatus::OutputFailed);
    fake::failPort=0;
    // Synchronous requests wait for their own ticket.
    fake::delayHook=[] { pros::Task::step("GuanTrain motions"); };
    chassis.moveToPoint(0,20,100,{},false);
    assert(!chassis.isInMotion());
    fake::delayHook=nullptr;
    fake::taskYieldRequested=nullptr;
}
