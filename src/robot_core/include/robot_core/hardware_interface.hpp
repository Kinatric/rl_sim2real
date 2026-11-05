#pragma once
// SPDX-License-Identifier: Apache-2.0
#include <array>
#include <cmath>
#include <cstdint>
#include <functional>
#include <set>
#include <stdexcept>
#include <string>
#include <vector>

namespace robot_core {
enum class ActuatorKind { leg_joint, wheel };
enum class CommandMode { position_pd, velocity, passive_damping };
struct ActuatorDescriptor {
    std::string id;
    ActuatorKind kind=ActuatorKind::leg_joint;
    std::vector<CommandMode> modes;
    bool supports(CommandMode mode) const {
        for(auto candidate:modes) if(candidate==mode) return true;
        return false;
    }
};
struct RobotDescriptor { std::string model; std::vector<ActuatorDescriptor> actuators; };
inline void validate_descriptor(const RobotDescriptor& d) {
    if(d.model.empty()||d.actuators.empty()) throw std::invalid_argument("Empty robot descriptor");
    std::set<std::string> ids;
    for(const auto& actuator:d.actuators)
        if(actuator.id.empty()||!ids.insert(actuator.id).second||actuator.modes.empty())
            throw std::invalid_argument("Invalid or duplicate actuator descriptor");
}
struct ActuatorState {
    double position=0,velocity=0,effort=0,temperature=0;
    int64_t stamp_ns=0;
    uint32_t faults=0,driver_mode=0;
    bool valid=false;
};
struct ImuState {
    std::array<double,4> quaternion{1,0,0,0}; // w,x,y,z
    std::array<double,3> angular_velocity{},linear_acceleration{};
    int64_t stamp_ns=0; // host CLOCK_MONOTONIC
    bool orientation_valid=false,angular_velocity_valid=false,acceleration_valid=false;
};
struct RobotState {
    explicit RobotState(std::size_t count):actuators(count) {}
    std::vector<ActuatorState> actuators;
    ImuState imu;
    bool transport_ok=false;
};
// Joint/wheel side radians, rad/s, Nm; gains are on the same side.
struct ActuatorCommand {
    CommandMode mode=CommandMode::position_pd;
    double position=0,velocity=0,effort=0,kp=0,kd=0;
};
using RobotCommand=std::vector<ActuatorCommand>;
struct CommandResult {
    explicit CommandResult(std::size_t count):accepted(count,false) {}
    // True means the kernel accepted the complete frame, not motor execution ACK.
    std::vector<uint8_t> accepted;
};
inline void validate_command(const RobotDescriptor& d,const RobotCommand& command,const CommandResult& result) {
    if(command.size()!=d.actuators.size()||result.accepted.size()!=d.actuators.size())
        throw std::invalid_argument("Command/result actuator count mismatch");
    for(std::size_t i=0;i<command.size();++i) {
        const auto& c=command[i];
        if(!d.actuators[i].supports(c.mode)) throw std::invalid_argument("Unsupported actuator command mode");
        if(!std::isfinite(c.position)||!std::isfinite(c.velocity)||!std::isfinite(c.effort)||
           !std::isfinite(c.kp)||!std::isfinite(c.kd)||c.kp<0||c.kd<0)
            throw std::invalid_argument("Non-finite or negative actuator command");
        if(c.mode==CommandMode::passive_damping&&(c.kp!=0||c.velocity!=0||c.effort!=0))
            throw std::invalid_argument("Passive damping requires zero active drive");
    }
}
class HardwareInterfaceBase {
public:
    virtual ~HardwareInterfaceBase()=default;
    virtual const RobotDescriptor& describe() const=0;
    virtual void prepare(const std::function<bool()>& cancelled={})=0;
    virtual void read_state(RobotState&)=0;
    virtual void write_command(const RobotCommand&,CommandResult&)=0;
    virtual bool stop()=0;
    virtual bool restore()=0;
    virtual std::string statistics() const=0;
};
} // namespace robot_core
