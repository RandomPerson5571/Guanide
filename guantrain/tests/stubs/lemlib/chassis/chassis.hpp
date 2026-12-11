#pragma once
#include "lemlib/pose.hpp"
#include "pros/motor_group.hpp"
#include <array>
namespace pros { class Imu; }
struct asset { const unsigned char* buf; unsigned size; };
namespace lemlib {

struct ControllerSettings {
    float kP = 0, kI = 0, kD = 0, windupRange = 0;
};
struct DriveCurve {};
inline DriveCurve defaultDriveCurve;
struct OdomSensors { pros::Imu* imu; };
struct Drivetrain { pros::MotorGroup* leftMotors; pros::MotorGroup* rightMotors;
    float trackWidth; float wheelDiameter; float rpm; };
struct MoveToPointParams { float maxSpeed = 127; bool forwards = true; float minSpeed = 0; float earlyExitRange = 0; };
struct MoveToPoseParams { float maxSpeed = 127; };
enum class AngularDirection { CW_CLOCKWISE, CCW_COUNTERCLOCKWISE, AUTO };
struct TurnToPointParams {
    bool forwards = true;
    AngularDirection direction = AngularDirection::AUTO;
    int maxSpeed = 127, minSpeed = 0;
    float earlyExitRange = 0;
};
struct TurnToHeadingParams {
    AngularDirection direction = AngularDirection::AUTO;
    int maxSpeed = 127, minSpeed = 0;
    float earlyExitRange = 0;
};
struct SwingToPointParams {
    bool forwards = true;
    AngularDirection direction = AngularDirection::AUTO;
    float maxSpeed = 127, minSpeed = 0, earlyExitRange = 0;
};
struct SwingToHeadingParams {
    AngularDirection direction = AngularDirection::AUTO;
    float maxSpeed = 127, minSpeed = 0, earlyExitRange = 0;
};
enum class DriveSide { LEFT, RIGHT };
enum class MotionKind { MovePoint, MovePose, TurnPoint, TurnHeading, SwingPoint, SwingHeading, Follow };
struct MotionCall {
    MotionKind kind;
    float x = 0, y = 0, theta = 0;
    int timeout = 0;
    bool async = false;
    float maxSpeed = 127;
    DriveSide side = DriveSide::LEFT;
    const unsigned char* path = nullptr;
    float lookahead = 0;
    bool forwards = true;
    Pose seed{};
};
inline std::array<MotionCall, 32> motionCalls{};
inline unsigned motionCallCount = 0;
inline Pose odometryPose{};
inline void setPose(Pose pose, bool radians) {
    if (!radians) pose.theta *= 3.14159265358979323846f / 180.0f;
    odometryPose = pose;
}
class Chassis;
inline void (*duringMotion)(Chassis&) = nullptr;
class Chassis {
    Drivetrain drive_;
    void record(MotionCall call) {
        call.seed = odometryPose;
        if (motionCallCount < motionCalls.size()) motionCalls[motionCallCount++] = call;
        if (duringMotion) duringMotion(*this);
    }
public:
    Chassis(Drivetrain d, ControllerSettings, ControllerSettings, OdomSensors, DriveCurve*, DriveCurve*) : drive_(d) {}
    void calibrate(bool) { odometryPose = {}; }
    Pose getPose(bool radians, bool standardPos) {
        auto result = odometryPose;
        if (standardPos) result.theta = 1.5707963267948966f - result.theta;
        if (!radians) result.theta *= 180.0f / 3.14159265358979323846f;
        return result;
    }
    void setPose(float x, float y, float theta, bool radians) {
        lemlib::setPose({x, y, theta}, radians);
    }
    void cancelMotion() {}
    void cancelAllMotions() {}
    void waitUntil(float) {}
    void setBrakeMode(int) {}
    void tank(int left, int right, bool) { drive_.leftMotors->move(left); drive_.rightMotors->move(right); }
    void arcade(int throttle, int turn, bool, float) { tank(throttle + turn, throttle - turn, true); }
    void curvature(int throttle, int turn, bool) { arcade(throttle,turn,true,.5); }
    void moveToPoint(float x,float y,int timeout,MoveToPointParams params,bool async) {
        record({MotionKind::MovePoint,x,y,0,timeout,async,params.maxSpeed});
    }
    void moveToPose(float x,float y,float theta,int timeout,MoveToPoseParams params,bool async) {
        record({MotionKind::MovePose,x,y,theta,timeout,async,params.maxSpeed});
    }
    void turnToPoint(float x,float y,int timeout,TurnToPointParams params,bool async) {
        record({MotionKind::TurnPoint,x,y,0,timeout,async,static_cast<float>(params.maxSpeed)});
    }
    void turnToHeading(float theta,int timeout,TurnToHeadingParams params,bool async) {
        record({MotionKind::TurnHeading,0,0,theta,timeout,async,static_cast<float>(params.maxSpeed)});
    }
    void swingToPoint(float x,float y,DriveSide side,int timeout,SwingToPointParams params,bool async) {
        record({MotionKind::SwingPoint,x,y,0,timeout,async,params.maxSpeed,side});
    }
    void swingToHeading(float theta,DriveSide side,int timeout,SwingToHeadingParams params,bool async) {
        record({MotionKind::SwingHeading,0,0,theta,timeout,async,params.maxSpeed,side});
    }
    void follow(const asset& path,float lookahead,int timeout,bool forwards,bool async) {
        MotionCall call{};
        call.kind = MotionKind::Follow; call.path = path.buf; call.lookahead = lookahead;
        call.timeout = timeout; call.forwards = forwards; call.async = async;
        record(call);
    }
};
}
