// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "yde_bms/model.hpp"
#include <sensor_msgs/msg/battery_state.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>

namespace yde_bms {
sensor_msgs::msg::BatteryState battery_message(const Sample& sample, const std::string& frame);
diagnostic_msgs::msg::DiagnosticArray diagnostic_message(const State& state, const Config& config,
                                                        Clock::time_point now);
}  // namespace yde_bms
