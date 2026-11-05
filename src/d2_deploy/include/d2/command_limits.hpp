#pragma once
#include <array>

namespace d2 {
// D2 training curriculum from iteration 5000 / flat terrain: x, y, yaw.
// Linear components are m/s; yaw is rad/s.
inline constexpr std::array<double,3> COMMAND_VELOCITY_LIMITS{2.0,1.0,2.0};
} // namespace d2
