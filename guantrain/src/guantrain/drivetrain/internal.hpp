#pragma once

#include "pros/rtos.hpp"
#include "guantrain/chassis/motion.hpp"

// Implementation details shared by GuanTrain's translation units.
namespace guantrain::detail {
inline constexpr std::uint32_t motionPollPeriodMs = 5;

// Stay on the original tick grid and skip deadlines already in the past.
inline void waitForNextTick(std::uint32_t& tick, std::uint32_t periodMs) {
    const std::uint32_t elapsed = pros::millis() - tick;
    if (elapsed > periodMs) tick += ((elapsed - 1) / periodMs) * periodMs;
    pros::Task::delay_until(&tick, periodMs);
}

// Scope-based release also covers early validation returns. When both locks
// are needed, acquire controlMutex_ before localizationMutex_ throughout GuanTrain.
class Lock {
  public:
    explicit Lock(pros::Mutex& mutex) : mutex_(mutex) {
        mutex_.take(TIMEOUT_MAX);
    }
    ~Lock() {
        mutex_.give();
    }
    Lock(const Lock&) = delete;
    Lock& operator=(const Lock&) = delete;

  private:
    pros::Mutex& mutex_;
};
} // namespace guantrain::detail
