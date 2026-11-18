// SPDX-License-Identifier: GPL-3.0-or-later
#include "yde_bms/messages.hpp"
#include "yde_bms/reader.hpp"
#include <rclcpp/rclcpp.hpp>
#include <memory>

class BatteryNode : public rclcpp::Node {
 public:
  BatteryNode() : Node("yde_bms_node") {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.read_only = true;
    descriptor.description = "Restart the node to change this setting";
    config_.port = declare_parameter("port", config_.port, descriptor);
    config_.baud = declare_parameter("baud", config_.baud, descriptor);
    config_.address = declare_parameter("address", config_.address, descriptor);
    config_.function = declare_parameter("read_function", config_.function, descriptor);
    config_.poll_hz = declare_parameter("poll_hz", config_.poll_hz, descriptor);
    config_.extended_period_s = declare_parameter("extended_period_s", config_.extended_period_s, descriptor);
    config_.response_timeout_ms = declare_parameter("response_timeout_ms", config_.response_timeout_ms, descriptor);
    config_.stale_timeout_s = declare_parameter("stale_timeout_s", config_.stale_timeout_s, descriptor);
    frame_ = declare_parameter<std::string>("frame_id", "battery_link", descriptor);
    config_.validate();
    const auto qos = rclcpp::QoS(5).reliable().durability_volatile();
    battery_ = create_publisher<sensor_msgs::msg::BatteryState>("battery/state", qos);
    diagnostics_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("diagnostics", qos);
    reader_ = std::make_unique<yde_bms::Reader>(config_);
    timer_ = create_wall_timer(std::chrono::milliseconds(50), [this] { publish(); });
    RCLCPP_INFO(get_logger(), "Read-only YDE BMS on %s, %d 8N1, slave %d, function 0x%02x, %.2f Hz",
                config_.port.c_str(), config_.baud, config_.address, config_.function, config_.poll_hz);
  }
 private:
  void publish() {
    const auto state = reader_->state();
    const auto steady_now = yde_bms::Clock::now();
    if (state.connected && state.sample && state.sample->sequence != published_sequence_ &&
        std::chrono::duration<double>(steady_now - state.sample->acquired).count() < config_.stale_timeout_s) {
      battery_->publish(yde_bms::battery_message(*state.sample, frame_));
      published_sequence_ = state.sample->sequence;
    }
    auto diagnostic = yde_bms::diagnostic_message(state, config_, steady_now);
    const std::string status = diagnostic.status[0].message + diagnostic.status[1].message + state.last_error;
    if (steady_now >= next_diagnostic_ || status != last_status_) {
      diagnostic.header.stamp = now(); diagnostics_->publish(diagnostic);
      next_diagnostic_ = steady_now + std::chrono::seconds(1);
      if (status != last_status_) {
        if (state.connected) RCLCPP_INFO(get_logger(), "Battery %s", diagnostic.status[1].message.c_str());
        else RCLCPP_WARN(get_logger(), "%s: %s", diagnostic.status[0].message.c_str(), state.last_error.c_str());
        last_status_ = status;
      }
    }
  }
  yde_bms::Config config_;
  std::string frame_, last_status_;
  uint64_t published_sequence_ = 0;
  yde_bms::Clock::time_point next_diagnostic_{};
  std::unique_ptr<yde_bms::Reader> reader_;
  rclcpp::Publisher<sensor_msgs::msg::BatteryState>::SharedPtr battery_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int code = 0;
  try { rclcpp::spin(std::make_shared<BatteryNode>()); }
  catch (const std::exception& e) {
    RCLCPP_FATAL(rclcpp::get_logger("yde_bms_node"), "%s", e.what()); code = 1;
  }
  rclcpp::shutdown();
  return code;
}
