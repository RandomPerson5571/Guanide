#pragma once
namespace fake { inline bool disabled = false; inline bool autonomous = true; }
namespace pros::competition {
inline bool is_disabled() { return fake::disabled; }
inline bool is_autonomous() { return fake::autonomous; }
}
