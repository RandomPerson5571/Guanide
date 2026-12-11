# GuanTrain

GuanTrain is a PROS V5 differential-drive library based on DriveLab's chassis
implementation. It uses LemLib odometry and driver control, with GuanTrain
point, turn and swing controllers and an LTV-LQR trajectory follower.

## Install

Use PROS V5 kernel 4.2.1 or later in the 4.x series, C++20 or newer, and
[LemLib 0.5.6](https://github.com/LemLib/LemLib/releases/tag/v0.5.6). Register
the LemLib depot once, then apply the templates from your PROS project.

```sh
pros conduct add-depot LemLib https://raw.githubusercontent.com/LemLib/LemLib/depot/stable.json
pros conduct apply LemLib@0.5.6
pros conduct fetch /path/to/guantrain/depot/GuanTrain@0.2.0.zip
pros conduct apply GuanTrain@0.2.0
pros make
```

The GuanTrain template installs sources and headers under `guantrain/`. Include
`guantrain/api.hpp`.

## Configure the chassis

Give each motor group two distinct V5 motor ports. Keep the hardware and
optional LemLib drive curves alive for the lifetime of the chassis. The
LemLib drivetrain's track width, wheel diameter and geared wheel RPM must
match `config.motors`. Use the lateral and angular settings you tuned for
your robot.

```cpp
#include "guantrain/api.hpp"

pros::MotorGroup left({1, 2}, pros::MotorGears::blue);
pros::MotorGroup right({-3, -4}, pros::MotorGears::blue);
pros::Imu imu(5);
pros::Rotation rotation(6);
lemlib::TrackingWheel trackingWheel(&rotation, 2.75, 0);

lemlib::Drivetrain drive(&left, &right, 13, 2.75, 360, 2);
lemlib::OdomSensors sensors(&trackingWheel, nullptr, nullptr, nullptr, &imu);
lemlib::ControllerSettings lateral(10, 0, 3, 0, 1, 100, 3, 500, 0);
lemlib::ControllerSettings angular(2, 0, 10, 0, 1, 100, 3, 500, 0);
guantrain::GuanTrainConfig config;
guantrain::GuanTrain chassis(drive, lateral, angular, sensors, config);

extern "C" void initialize() {
    chassis.calibrate();
    chassis.setPose(0, 0, 0);
}
```

Call `tank`, `arcade` or `curvature` at your usual driver-loop cadence.
`driveVelocity` takes wheel speeds in inches per second and the actual update
interval in seconds. Joystick commands and direct wheel commands can take
over from autonomous motion. Use `cancelAllMotions` to stop the chassis and
clear the queue.

## Autonomous motion

Point, turn and swing commands take LemLib motion parameters and queue by
default. Pass `false` for `async` to block until that command finishes. Point
and turn tuning lives in `config.pointMove` and `config.turnMove`. Set
`config.motors.useFeedforward` and supply measured wheel gains to enable
profiled feedforward. `waitUntil` measures point travel in inches and turn
progress in degrees. `waitUntilWithin(x, y, radius, timeoutMs)` checks measured
pose and returns whether the chassis reached the target radius.

Use `followLtvLqr` for timed samples or `followBezier` to generate and follow a
rest-to-rest cubic Bézier on the robot. Set the starting pose and heading to
match the first point and tangent before following.

```cpp
const guantrain::motion::CubicBezierPath path{
    {0, 0}, {10, 0}, {14, 9}, {14, 24}
};
guantrain::TrajectoryFollowOptions options;
options.endpointCorrectionSeconds = 0.5;
const auto result = chassis.followBezier(path, {}, options);
```

Timed trajectory samples use inches and counterclockwise degrees from field
+X. Chassis poses and waypoint motion arguments default to inches and
clockwise degrees from field +Y. To run a timed or Bézier path asynchronously,
pass `true` as the final argument, then call `waitUntilDone` and read
`trajectoryResult`. Trajectory options also support speed scaling, endpoint
settling, wheel feedback and waypoint event callbacks.

Register a distance sensor with `addDistanceSensor` and field boundaries with
`setWalls`. `resetFromDistance` accepts a registered sensor port and either an
axis or a specific wall. Confirm that the sensor has a clear wall return
before resetting. A successful reset updates one field coordinate and
preserves the other coordinate and heading.

## Upgrade from 0.1.0

Version 0.2.0 adopts DriveLab's chassis API. Configure LemLib in place of the old
native odometry and EKF setup. Use `followLtvLqr` for timed trajectories and
`followBezier` for on-robot path generation. Those calls replace the 0.1.0
RAMSETE and Squiggles paths. The 0.1.0 archive is still available for existing
consumers of the earlier API.

## Build and verify

Run `make template` here to generate the versioned ZIP and depot index.
`make check-template test` verifies the packaged bytes and runs the chassis,
Bézier timing and motor-output regressions on the host. With the PROS CLI,
the V5 ARM toolchain on PATH and the LemLib depot configured, `make integration`
also installs the template from a local HTTP depot into a fresh LemLib
project and links monolithic and hot/cold firmware.
