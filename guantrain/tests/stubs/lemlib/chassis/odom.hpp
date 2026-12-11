#pragma once

#include "lemlib/chassis/chassis.hpp"

namespace lemlib {
inline void setPose(Pose pose, bool radians = false);
Pose getLocalSpeed(bool radians = false);
}
