#pragma once
#include <cstdint>
#include <algorithm>
#include <cstring>
#include <functional>
#include <vector>
#define TIMEOUT_MAX UINT32_MAX
namespace fake {
inline std::uint32_t clockMs = 0, clockStep = 0;
inline bool steppingTask = false;
inline void (*delayHook)() = nullptr;
inline bool (*taskYieldRequested)() = nullptr;
struct TaskYield {};
}
namespace pros {
inline std::uint32_t millis() { const auto t = fake::clockMs; fake::clockMs += fake::clockStep; return t; }
inline void delay(std::uint32_t ms) {
    fake::clockMs += ms;
    if (fake::steppingTask) {
        if (!fake::taskYieldRequested || fake::taskYieldRequested()) throw fake::TaskYield{};
        return;
    }
    if (fake::delayHook) fake::delayHook();
}
class Mutex { public: bool take(std::uint32_t) { return true; } bool give() { return true; } };
// Tasks stay parked unless explicitly stepped. A step runs until the first
// delay, then unwinds safely; the next step re-enters the task's outer loop.
// This exercises queue flow, but deliberately does not model RTOS interleaving.
class Task {
    std::function<void()> body_;
    const char* name_;
    static std::vector<Task*>& tasks() { static std::vector<Task*> value; return value; }
public:
    template <class F> Task(F body, const char* name) : body_(body), name_(name) { tasks().push_back(this); }
    ~Task() { auto& all = tasks(); all.erase(std::remove(all.begin(), all.end(), this), all.end()); }
    static void delay_until(std::uint32_t* previous, std::uint32_t period) {
        *previous += period;
        const auto remaining = static_cast<std::int32_t>(*previous - fake::clockMs);
        if (remaining > 0) delay(static_cast<std::uint32_t>(remaining));
    }
    void join() {}
    static bool step(const char* name) {
        for (auto* task : tasks()) if (std::strcmp(task->name_, name) == 0) {
            fake::steppingTask = true;
            try { task->body_(); }
            catch (const fake::TaskYield&) { fake::steppingTask = false; return true; }
            fake::steppingTask = false;
            return true;
        }
        return false;
    }
};
}
