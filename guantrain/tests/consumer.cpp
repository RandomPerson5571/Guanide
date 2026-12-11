#include "guantrain/api.hpp"

// Compile and link only. These entry points leave the drivetrain parked.
namespace {
pros::MotorGroup left({1, 2}, pros::MotorGears::blue);
pros::MotorGroup right({-3, -4}, pros::MotorGears::blue);
pros::Imu imu(5);
pros::Rotation forward(6);
lemlib::TrackingWheel trackingWheel(&forward, 2.75, 0);
pros::Distance range(7);

lemlib::Drivetrain drivetrain(&left, &right, 13, 2.75, 360, 2);
lemlib::OdomSensors odometry(&trackingWheel, nullptr, nullptr, nullptr, &imu);
lemlib::ControllerSettings lateral(10, 0, 3, 0, 1, 100, 3, 500, 0);
lemlib::ControllerSettings angular(2, 0, 10, 0, 1, 100, 3, 500, 0);
guantrain::GuanTrain chassis(drivetrain, lateral, angular, odometry, guantrain::GuanTrainConfig{});
volatile bool exerciseMotion = false;
}

extern "C" void initialize() {
    chassis.setBrakeMode(pros::E_MOTOR_BRAKE_BRAKE);
    chassis.calibrate(false);
    chassis.setPose(0, 0, 90);
    chassis.addDistanceSensor(range, {});
}

extern "C" void disabled() { chassis.cancelAllMotions(); }
extern "C" void competition_initialize() {}

extern "C" void autonomous() {
    if (!exerciseMotion) return;
    chassis.moveToPoint(6, 0, 1000);
    chassis.moveToPose(6, 8, 0, 1000);
    chassis.turnToHeading(0, 1000);
    chassis.turnToPoint(0, 0, 1000);
    chassis.swingToHeading(90, lemlib::DriveSide::LEFT, 1000);
    chassis.swingToPoint(0, 0, lemlib::DriveSide::RIGHT, 1000);
    chassis.waitUntilWithin(6, 8, 1, 100);
    chassis.waitUntilDone();

    const guantrain::motion::CubicBezierPath curve{{0, 0}, {10, 0}, {14, 9}, {14, 24}};
    chassis.followBezier(curve);
    chassis.followLtvLqr(guantrain::motion::BezierTrajectoryProvider(curve, {}, 80).generate());
}

extern "C" void opcontrol() {
    if (!exerciseMotion) return;
    chassis.tank(0, 0);
    chassis.arcade(0, 0);
    chassis.curvature(0, 0);
    chassis.driveVelocity(0, 0, 0.01);
    chassis.stopDriver();
}
