#pragma once
#include "d2/backend.hpp"
#include "d2/stand.hpp"
#include "robot_core/hardware_interface.hpp"

namespace d2 {
// Preserve the original RS06 backend, including STOP confirmation/restoration.
class HardwareAdapter final:public robot_core::HardwareInterfaceBase {
public:
    HardwareAdapter(const Config& config,std::unique_ptr<Backend> backend):config_(config),backend_(std::move(backend)) {
        if(!backend_) throw std::invalid_argument("Missing D2 backend");
        descriptor_.model="d2";
        for(size_t i=0;i<N;++i) {
            if(config_.joints[i].name!=JOINT_NAMES[i]) throw std::invalid_argument("Invalid D2 joint identity");
            descriptor_.actuators.push_back({config_.joints[i].name,robot_core::ActuatorKind::leg_joint,
                {robot_core::CommandMode::position_pd,robot_core::CommandMode::passive_damping}});
        }
        robot_core::validate_descriptor(descriptor_);
    }
    const robot_core::RobotDescriptor& describe() const override {return descriptor_;}
    void prepare(const std::function<bool()>& cancelled={}) override {backend_->prepare(cancelled);}
    void read_state(robot_core::RobotState& state) override {
        if(state.actuators.size()!=N) throw std::invalid_argument("D2 state requires 12 joints");
        const auto snapshot=backend_->snapshot();
        imu_metadata_={snapshot.imu_receipt_ns,snapshot.imu_device_us,snapshot.imu_sequence,snapshot.imu_connected};
        for(size_t i=0;i<N;++i) {
            const auto& s=snapshot.joints[i];
            state.actuators[i]={s.q,s.dq,s.tau,s.temperature,s.stamp,s.flags,s.mode,
                s.stamp>0&&std::isfinite(s.q)&&std::isfinite(s.dq)&&std::isfinite(s.tau)&&std::isfinite(s.temperature)};
        }
        state.imu.quaternion=snapshot.quaternion;state.imu.angular_velocity=snapshot.gyro;
        state.imu.stamp_ns=snapshot.imu_stamp;
        state.imu.orientation_valid=snapshot.imu_connected&&snapshot.imu_stamp>0;
        for(auto value:snapshot.quaternion) state.imu.orientation_valid=state.imu.orientation_valid&&std::isfinite(value);
        state.imu.angular_velocity_valid=snapshot.imu_connected&&snapshot.imu_stamp>0;
        for(auto value:snapshot.gyro) state.imu.angular_velocity_valid=state.imu.angular_velocity_valid&&std::isfinite(value);
        state.imu.acceleration_valid=snapshot.acceleration_valid;state.imu.linear_acceleration=snapshot.acceleration;
        state.transport_ok=snapshot.transport_ok;
    }
    void write_command(const robot_core::RobotCommand& commands,robot_core::CommandResult& result) override {
        robot_core::validate_command(descriptor_,commands,result);
        std::array<robstride::Command,N> motors{};
        for(size_t i=0;i<N;++i) {
            const auto& c=commands[i];const auto& m=config_.joints[i];
            motors[i]=c.mode==robot_core::CommandMode::passive_damping?m.passive_command(c.kd):
                m.to_motor({c.position,c.velocity,c.kp,c.kd,c.effort});
            // Validate the complete batch before any transport write.
            (void)robstride::control(m.id,motors[i]);
        }
        std::fill(result.accepted.begin(),result.accepted.end(),0);
        const auto accepted=backend_->send(motors);
        for(size_t i=0;i<N;++i) result.accepted[i]=(accepted>>i)&1U;
    }
    bool stop() override {return backend_->stop();}
    uint16_t send_damping(const StandCommands& commands,uint16_t mask) {
        std::array<robstride::Command,N> motors{};
        for(size_t i=0;i<N;++i)if(mask&(1U<<i)) {
            const auto& t=commands.joint[i];
            if(!finite_target(t)||t.kp!=0||t.dq!=0||t.tau_ff!=0||t.kd>PASSIVE_KD)
                throw std::runtime_error("Fault exit requires pure damping");
            motors[i]=config_.joints[i].passive_command(t.kd);
            (void)robstride::control(config_.joints[i].id,motors[i]);
        }
        return backend_->send_selected(motors,mask);
    }
    uint16_t request_stop(uint16_t mask) {return backend_->request_stop(mask);}
    bool restore() override {return backend_->restore();}
    std::string statistics() const override {return backend_->statistics();}
    double wire_position(size_t i,double calibrated) const {return backend_->wire_position(i,calibrated);}
    // Metadata belongs to the same read_state snapshot; do not read the backend again.
    void copy_imu_metadata(Snapshot& s) const {
        s.imu_receipt_ns=imu_metadata_.receipt;s.imu_device_us=imu_metadata_.device;
        s.imu_sequence=imu_metadata_.sequence;s.imu_connected=imu_metadata_.connected;
    }
private:
    struct ImuMetadata {int64_t receipt=0;uint64_t device=0,sequence=0;bool connected=false;} imu_metadata_;
    Config config_;std::unique_ptr<Backend> backend_;robot_core::RobotDescriptor descriptor_;
};

// Fixed-size conversion only at the D2 controller boundary, outside robot_core.
class ControlHardware {
public:
    ControlHardware(const Config& config,std::unique_ptr<Backend> backend):adapter_(config,std::move(backend)),
        interface_(adapter_),state_(N),commands_(N),result_(N) {}
    void prepare(const std::function<bool()>& cancelled={}) {interface_.prepare(cancelled);}
    Snapshot snapshot() {
        interface_.read_state(state_);Snapshot s;
        for(size_t i=0;i<N;++i) {
            const auto& a=state_.actuators[i];s.joints[i]={a.position,a.velocity,a.effort,a.temperature,a.stamp_ns,a.faults,a.driver_mode};
        }
        s.quaternion=state_.imu.quaternion;s.gyro=state_.imu.angular_velocity;
        s.acceleration=state_.imu.linear_acceleration;s.acceleration_valid=state_.imu.acceleration_valid;
        s.imu_stamp=state_.imu.stamp_ns;s.transport_ok=state_.transport_ok;
        adapter_.copy_imu_metadata(s);return s;
    }
    uint16_t send(const StandCommands& source,bool passive) {
        for(size_t i=0;i<N;++i) {
            const auto& t=source.joint[i];
            commands_[i]=passive?robot_core::ActuatorCommand{robot_core::CommandMode::passive_damping,0,0,0,0,t.kd}:
                robot_core::ActuatorCommand{robot_core::CommandMode::position_pd,t.q,t.dq,t.tau_ff,t.kp,t.kd};
        }
        interface_.write_command(commands_,result_);uint16_t mask=0;
        for(size_t i=0;i<N;++i) if(result_.accepted[i]) mask|=uint16_t(1U<<i);
        return mask;
    }
    double wire_position(size_t i,double calibrated) const {return adapter_.wire_position(i,calibrated);}
    bool stop() {return interface_.stop();}
    uint16_t send_damping(const StandCommands& commands,uint16_t mask) {return adapter_.send_damping(commands,mask);}
    uint16_t request_stop(uint16_t mask) {return adapter_.request_stop(mask);}
    bool restore() {return interface_.restore();}
    std::string statistics() const {return interface_.statistics();}
private:
    HardwareAdapter adapter_;robot_core::HardwareInterfaceBase& interface_;
    robot_core::RobotState state_;robot_core::RobotCommand commands_;robot_core::CommandResult result_;
};
} // namespace d2
