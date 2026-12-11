#include "guantrain/chassis/drivetrain/motorDrive.hpp"
#include "guantrain/chassis/controllers/pointProfile.hpp"
#include <cassert>
#include <limits>
#include <stdexcept>

namespace motion = guantrain::motion;
bool near(double a, double b) { return std::abs(a-b) < 1e-8; }
void stopped() { for (int p : {1,2,3,4}) assert(fake::commands[p] == 0); }

void checkProfile(double distance, double maxVelocity, double maxAcceleration) {
    constexpr double rampSeconds = .15;
    motion::PointProfile profile(distance, maxVelocity, maxAcceleration, rampSeconds);
    const auto start = profile.sample(0);
    const auto end = profile.sample(profile.duration());
    assert(start.position == 0 && start.velocity == 0 && start.acceleration == 0);
    assert(end.position == distance && end.velocity == 0 && end.acceleration == 0);
    assert(near(profile.sample(profile.duration() / 2).position, distance / 2));

    const double dt = profile.duration() / 1000;
    const double maxJerk = maxAcceleration / rampSeconds;
    auto previous = start;
    for (int i = 1; i <= 1000; ++i) {
        const auto current = profile.sample(i * dt);
        assert(current.position + 1e-8 >= previous.position && current.position <= distance + 1e-8);
        assert(current.velocity >= 0 && current.velocity <= maxVelocity + 1e-8);
        assert(std::abs(current.acceleration) <= maxAcceleration + 1e-8);
        assert(std::abs(current.acceleration - previous.acceleration) <= maxJerk * dt + 1e-8);
        // Position and velocity must integrate the same reference through each transition.
        const double integratedPosition = dt * (current.velocity + previous.velocity) / 2;
        const double integratedVelocity = dt * (current.acceleration + previous.acceleration) / 2;
        assert(std::abs(current.position - previous.position - integratedPosition) <= maxJerk * dt * dt * dt);
        assert(std::abs(current.velocity - previous.velocity - integratedVelocity) <= maxJerk * dt * dt);
        previous = current;
    }
}

void checkVoltageLimitedProfile() {
    constexpr double budget = 12 * .8;
    constexpr double ramp = .15;
    const motion::WheelFeedforward left{.79384, .37581, .08045};
    const motion::WheelFeedforward right{.82368, .18568, .04195};
    const double acceleration = (budget - left.kS) / (2 * left.kA);
    const double oldSpeed = (budget - left.kS - left.kA * acceleration) / left.kV;
    const double speed = std::min(motion::pointProfileVoltageSpeedLimit(left, budget, acceleration, ramp),
                                  motion::pointProfileVoltageSpeedLimit(right, budget, acceleration, ramp));
    const motion::PointProfile previous(24, oldSpeed, acceleration, ramp);
    const motion::PointProfile faster(24, speed, acceleration, ramp);
    assert(faster.duration() < previous.duration());
    checkProfile(24, speed, acceleration);

    // Exercise a peak inside the ramp as well as a peak at its start.
    const motion::WheelFeedforward interiorPeak{.8, .4, .03};
    for (const auto gains : {left, right, interiorPeak}) {
        const double limit = motion::pointProfileVoltageSpeedLimit(gains, budget, acceleration, ramp);
        for (const double distance : {1., 24., 100.}) {
            const motion::PointProfile profile(distance, limit, acceleration, ramp);
            double peakVoltage = 0;
            constexpr int samples = 4000;
            for (int i = 0; i <= samples; ++i) {
                const auto ref = profile.sample(profile.duration() * i / samples);
                const double volts = motion::pointFeedforward(gains, ref.velocity, ref.acceleration, 1);
                peakVoltage = std::max(peakVoltage, std::abs(volts));
            }
            assert(peakVoltage <= budget + 1e-8);
            if (distance == 100) assert(peakVoltage > budget - .005);
        }
    }
}

int main() {
    checkProfile(1, 45, 60);   // Short move that reaches neither limit.
    checkProfile(10, 45, 60);  // Peak acceleration without a cruise phase.
    checkProfile(100, 1, 10);  // Cruise at a speed too low to reach peak acceleration.
    checkVoltageLimitedProfile();
    motion::PointProfile cruise(100, 20, 10, .15);
    assert(near(cruise.duration(), 7.15));
    assert(near(cruise.sample(.075).acceleration, 5));
    assert(near(cruise.sample(3).velocity, 20));
    assert(cruise.sample(3).acceleration == 0);
    motion::WheelFeedforward ff{.35,.188,.031};
    assert(near(motion::pointFeedforward(ff,10,20,1), .35+.188*10+.031*20));
    assert(near(motion::pointFeedforward(ff,-10,-20,1), -(.35+.188*10+.031*20)));
    assert(near(motion::pointFeedforward(ff,.5,0,1), .175+.188*.5));
    assert(motion::pointFeedforward(ff,0,0,1) == 0);
    assert(near(motion::pointFeedforward(ff,0,10,1), .31));
    pros::MotorGroup left{-1,-3}, right{2,4};
    motion::MotorDriveConfig config;
    config.useFeedforward = true;
    config.leftFeedforward = {.30722,.19053,.03261};
    config.rightFeedforward = {.35632,.18578,.02849};
    config.maxWheelSpeedIps = 1.25 / guantrain::math::metersPerInch;
    config.maxWheelAccelerationIps2 = 100;
    const auto si = config.toSI();
    assert(near(si.leftFeedforward.calculate(.254,.508), .30722+.19053*10+.03261*20));
    assert(near(si.leftFeedforward.calculate(-.254,-.508), -(.30722+.19053*10+.03261*20)));
    assert(si.leftFeedforward.calculate(0,0) == 0);
    const auto roundtrip = motion::MotorDriveConfig::fromSI(si);
    assert(roundtrip.useFeedforward && near(roundtrip.rightFeedforward.kA,.02849));
    motion::MotorDrive drive(left,right,config);
    const auto limits = drive.limits();
    assert(near(limits.max_wheel_speed_ips, config.maxWheelSpeedIps));
    assert(near(limits.max_wheel_acceleration_ips2, config.maxWheelAccelerationIps2));
    // 20 in/s request is slewed to 10 in/s over .1 s (100 in/s^2).
    assert(drive.writeVelocity({20,20},.1));
    assert(near(drive.previousTargetsSI().left,.254));
    assert(fake::commands[1] == std::lround((.30722+.19053*10+.03261*100)*1000));
    assert(fake::commands[3] == fake::commands[1]);
    assert(fake::commands[2] == std::lround((.35632+.18578*10+.02849*100)*1000));
    assert(fake::commands[4] == fake::commands[2]);
    assert(fake::velocityWrites == 0);
    // A change in pose feedback adds kV voltage. Only the plan contributes kA.
    const motion::WheelVelocity reference{.254, .254};
    assert(drive.writeTrajectorySI({.2794, .2286}, reference, {1.27, 1.27}, .01));
    assert(fake::commands[1] == std::lround((.30722+.19053*11+.03261*50)*1000));
    assert(fake::commands[2] == std::lround((.35632+.18578*9+.02849*50)*1000));
    assert(drive.writeTrajectorySI({-.0127, .0127}, {}, {}, .01));
    assert(fake::commands[1] == std::lround(-.19053*.5*1000));
    assert(fake::commands[2] == std::lround(.18578*.5*1000));
    assert(drive.writeTrajectorySI(reference, reference, {25.4, 25.4}, .01));
    assert(fake::commands[1] == 12000 && fake::commands[2] < 12000);
    motion::WheelOutputSample output;
    const double speedPerRpm = guantrain::math::wheelSpeedPerRpm(si.wheelDiameterM, si.wheelTurnsPerMotorTurn);
    fake::rpm[1] = .10 / speedPerRpm;
    fake::rpm[3] = .20 / speedPerRpm;
    fake::rpm[2] = fake::rpm[4] = .30 / speedPerRpm;
    using Mode = motion::WheelOutputMode;
    const motion::WheelFeedback feedback{.1, .1, .25};
    assert(drive.writeTrajectorySI(reference, reference, {}, .01, Mode::FeedforwardPlusP, feedback, &output));
    assert(near(output.target.left, .254));
    assert(near(output.measured.left, .15) && near(output.measured.right, .30));
    assert(near(output.leftVolts, .30722 + .19053 * 10 + .25));
    assert(near(output.rightVolts, .35632 + .18578 * 10 - .1 * (.30 - .254) / .0254));
    assert(!output.voltageLimited);
    assert(drive.writeTrajectorySI(reference, reference, {25.4, 25.4}, .01, Mode::FeedforwardVoltage, {}, &output));
    assert(output.voltageLimited);
    const int beforeV5 = fake::velocityWrites;
    fake::appliedVoltage[1] = 11900;
    assert(drive.writeTrajectorySI(reference, reference, {}, .01, Mode::V5Velocity, {}, &output));
    assert(fake::velocityWrites == beforeV5 + 4 && output.voltageLimited);
    assert(near(output.leftVolts, 5.95));
    fake::rpm.fill(0);
    fake::appliedVoltage.fill(0);
    fake::velocityWrites = beforeV5;
    // Profile voltage already contains reference acceleration and feedback.
    assert(drive.writeVoltage(2.5,-1.25));
    assert(fake::commands[1] == 2500 && fake::commands[2] == -1250);
    assert(drive.writeVoltage(99,-99));
    assert(fake::commands[1] == 12000 && fake::commands[2] == -12000);
    assert(!drive.writeVoltage(std::numeric_limits<double>::quiet_NaN(),1)); stopped();
    fake::failPort = 2;
    assert(!drive.writeVoltage(1,1)); stopped();
    fake::failPort = 0;
    assert(drive.writeVelocity({10,10},.1));
    assert(drive.writeVelocity({10,10},.1)); // No kA term at steady speed.
    assert(fake::commands[1] == std::lround((.30722+.19053*10)*1000));
    assert(drive.writeVelocity({0,0},.01)); stopped();
    assert(drive.writeVelocity({-10,-10},.1));
    assert(fake::commands[1] < 0 && fake::commands[2] < 0);
    assert(drive.stop()); stopped();
    // Both sides retain their sign during a spin.
    assert(drive.writeVelocity({10,-10},.1));
    assert(fake::commands[1] > 0 && fake::commands[2] < 0);
    assert(drive.stop());
    assert(!drive.writeVelocity({10,10},0)); stopped();
    assert(!drive.writeVelocity({std::numeric_limits<double>::quiet_NaN(),10},.01)); stopped();
    fake::rpm[2] = std::numeric_limits<double>::quiet_NaN();
    assert(!drive.writeVelocity({10,10},.01)); stopped();
    fake::rpm[2] = 0;
    fake::failPort = 3;
    assert(!drive.writeVelocity({10,10},.01)); stopped();
    fake::failPort = 0;
    config.maxWheelSpeedIps = motion::MotorDriveConfig{}.maxWheelSpeedIps;
    config.maxWheelAccelerationIps2 = motion::MotorDriveConfig{}.maxWheelAccelerationIps2;
    config.wheelTurnsPerMotorTurn = 0.75;
    motion::MotorDrive saturated(left,right,config);
    assert(near(saturated.limits().max_wheel_speed_ips, 2.75 * guantrain::math::pi * 450 / 60));
    assert(saturated.writeVelocity({60,60},.01));
    assert(near(saturated.previousTargetsSI().left, guantrain::math::inchesToMeters(60)));
    assert(saturated.writeVelocity({1000,1000},.001));
    for (int p : {1,2,3,4}) assert(fake::commands[p] == 12000);
    assert(saturated.stop()); stopped();
    config.leftFeedforward.kA = -1;
    bool rejected = false;
    try { motion::MotorDrive invalid(left,right,config); }
    catch (const std::invalid_argument&) { rejected = true; }
    assert(rejected);
    // The opt-out mode still uses the native velocity controller.
    config.useFeedforward = false;
    motion::MotorDrive legacy(left,right,config);
    assert(legacy.writeVelocity({10,10},.1));
    assert(fake::velocityWrites == 4);
}
