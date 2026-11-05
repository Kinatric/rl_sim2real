#pragma once
#include "d2/core.hpp"
#include "d2/navigation.hpp"
#include "d2/battery_guard.hpp"
#include <memory>
#include <string>
#include <vector>

namespace d2 {
std::vector<std::string> non_ros_arguments(int argc,char** argv);

// Fixed-size snapshots only cross the motor/ROS thread boundary.
struct RosTelemetry {
    Snapshot feedback{};
    BatteryStatus battery{};
    std::array<double,3> requested{},applied{};
    int64_t captured_ns=0;
    bool running=false,ready=false,navigation=false,navigation_timeout=false;
    char state[32]="Starting";
    char fault[512]{};
};

class RosInterface {
    struct Impl;
    std::unique_ptr<Impl> impl_;
    RosTelemetry last_{}; // Producer (main/control thread) only.
public:
    RosInterface(int argc,char** argv,bool simulation,bool rl,bool joystick,const BatterySettings& battery={});
    ~RosInterface();
    RosInterface(const RosInterface&)=delete;
    RosInterface& operator=(const RosInterface&)=delete;
    bool take_velocity(VelocityInput& input) noexcept;
    bool take_battery(BatteryInput& input) noexcept;
    void battery_status(const BatteryStatus& status) noexcept;
    bool healthy() const noexcept;
    void publish(const Snapshot& feedback,const std::string& state,int64_t now,bool ready,
                 const std::array<double,3>& requested={},const std::array<double,3>& applied={},
                 bool navigation=false,bool timeout=false,const std::string& fault={}) noexcept;
    void event(const char* level,const std::string& message) noexcept;
    void stopped(const std::string& fault={}) noexcept;
};
} // namespace d2
