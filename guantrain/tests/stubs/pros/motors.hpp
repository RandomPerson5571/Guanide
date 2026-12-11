#pragma once
#include <cstdint>
#include <array>
namespace fake {
inline std::array<int, 22> commands{};
inline std::array<double, 22> rpm{};
inline std::array<int, 22> appliedVoltage{};
inline std::array<int, 22> brakeModes{};
inline std::array<bool, 22> braking{};
inline int failPort = 0;
inline int writes = 0;
inline int velocityWrites = 0;
}
namespace pros {
using motor_brake_mode_e_t = int;
inline constexpr motor_brake_mode_e_t E_MOTOR_BRAKE_BRAKE = 1;
inline constexpr motor_brake_mode_e_t E_MOTOR_BRAKE_HOLD = 2;
inline constexpr motor_brake_mode_e_t E_MOTOR_BRAKE_INVALID = INT32_MAX;
class Motor {
    std::int8_t port_;
public:
    explicit Motor(std::int8_t port) : port_(port) {}
    std::int8_t get_port() const { return port_; }
    double get_actual_velocity() const { return fake::rpm[port_ < 0 ? -port_ : port_]; }
    int get_voltage() const { return fake::appliedVoltage[port_ < 0 ? -port_ : port_]; }
    motor_brake_mode_e_t get_brake_mode() const {
        const int port = port_ < 0 ? -port_ : port_;
        return port == fake::failPort ? E_MOTOR_BRAKE_INVALID : fake::brakeModes[port];
    }
    int move_voltage(int millivolts) const { return move(millivolts); }
    int move_velocity(const int velocity) const {
        ++fake::velocityWrites;
        return move(velocity);
    }
    int set_brake_mode(motor_brake_mode_e_t mode) const {
        const int port = port_ < 0 ? -port_ : port_;
        if (port == fake::failPort) return INT32_MAX;
        fake::brakeModes[port] = mode;
        return 1;
    }
    int brake() const {
        const int result = move(0);
        fake::braking[port_ < 0 ? -port_ : port_] = result == 1;
        return result;
    }
    int move(int power) const {
        const int port = port_ < 0 ? -port_ : port_;
        fake::braking[port] = false;
        fake::commands[port] = power; ++fake::writes;
        return port == fake::failPort ? INT32_MAX : 1;
    }
};
}
