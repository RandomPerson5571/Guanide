#pragma once
#include "pros/motors.hpp"
#include <vector>
#include <initializer_list>
namespace pros {
class MotorGroup {
    std::vector<std::int8_t> ports_;
public:
    explicit MotorGroup(std::initializer_list<std::int8_t> ports) : ports_(ports) {}
    int size() const { return ports_.size(); }
    std::int8_t get_port(int index = 0) const { return ports_[index]; }
    std::vector<double> get_actual_velocity_all() const {
        std::vector<double> result;
        for (auto port : ports_) result.push_back(Motor(port).get_actual_velocity());
        return result;
    }
    int move(int power) const { for (auto port : ports_) Motor(port).move(power); return 1; }
};
}
