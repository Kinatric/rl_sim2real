#pragma once

#include "robstride_can/protocol.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <sstream>

namespace d2 {

constexpr std::size_t N = 12;
constexpr int64_t FEEDBACK_TIMEOUT_NS = 20'000'000;
constexpr int64_t DEADLINE_NS = 10'000'000;
inline constexpr double PASSIVE_KD = 3.0;
inline constexpr std::array<const char*,N> JOINT_NAMES{
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};
inline constexpr std::array<double,N> DEFAULT_JOINT_Q{
    .1,.8,-1.5,-.1,.8,-1.5,.1,1.,-1.5,-.1,1.,-1.5};

struct Target {
    double q = 0.0;
    double dq = 0.0;
    double kp = 0.0;
    double kd = 0.0;
    double tau_ff = 0.0;
};

struct Mapping {
    std::string name, bus, firmware;
    uint8_t id = 0;
    double direction = 1.0, offset = 0.0, ratio = 1.0;
    double hard_lower = 0.0, hard_upper = 0.0;
    double soft_lower = 0.0, soft_upper = 0.0, max_velocity = 0.0;
    double feedback_tolerance = 0.0;
    bool check_transition_feedback_limits = true;

    bool accepts_feedback_position(double q) const {
        return std::isfinite(q) && q >= hard_lower-feedback_tolerance &&
               q <= hard_upper+feedback_tolerance;
    }

    double joint_position(double motor_q) const { return direction * (motor_q - offset) / ratio; }
    double motor_position(double q) const { return offset + direction * ratio * q; }
    double joint_velocity(double motor_dq) const { return direction * motor_dq / ratio; }
    double motor_velocity(double dq) const { return direction * ratio * dq; }
    double joint_torque(double motor_tau) const { return direction * ratio * motor_tau; }
    double motor_torque(double tau) const { return direction * tau / ratio; }

    robstride::Command to_motor(const Target& target) const {
        return {
            motor_position(target.q),
            motor_velocity(target.dq),
            target.kp / (ratio * ratio),
            target.kd / (ratio * ratio),
            motor_torque(target.tau_ff),
        };
    }

    robstride::Command passive_command(double joint_kd = 3.0) const {
        // q is irrelevant when kp is zero. Keep it at the calibrated zero so it
        // always remains inside the RS06 wire range.
        return {std::clamp(offset,-robstride::P_MAX,robstride::P_MAX),0.0,0.0,
                joint_kd/(ratio*ratio),0.0};
    }
};

struct Sensor {
    double q = 0.0, dq = 0.0, tau = 0.0, temperature = 0.0;
    int64_t stamp = 0;
    uint32_t flags = 0, mode = 0;
};

struct Snapshot {
    std::array<Sensor, N> joints{};
    std::array<double, 4> quaternion{1.0, 0.0, 0.0, 0.0};
    std::array<double, 3> gyro{}, acceleration{};
    bool acceleration_valid=false;
    int64_t imu_stamp = 0; // estimated sample time, host CLOCK_MONOTONIC
    int64_t imu_receipt_ns = 0;
    uint64_t imu_device_us = 0, imu_sequence = 0;
    bool imu_connected = false;
    bool transport_ok = true;
};

inline bool imu_fresh(const Snapshot& s,int64_t now) {
    return s.imu_connected && s.imu_stamp > 0 && s.imu_stamp <= now &&
           s.imu_receipt_ns > 0 && s.imu_receipt_ns <= now &&
           now-s.imu_stamp <= FEEDBACK_TIMEOUT_NS &&
           now-s.imu_receipt_ns <= FEEDBACK_TIMEOUT_NS;
}

inline bool finite_target(const Target& target) {
    return std::isfinite(target.q) && std::isfinite(target.dq) &&
           std::isfinite(target.kp) && std::isfinite(target.kd) &&
           std::isfinite(target.tau_ff) && target.kp >= 0.0 &&
           target.kp <= robstride::KP_MAX && target.kd >= 0.0 &&
           target.kd <= robstride::KD_MAX;
}

inline void validate_target(const Mapping& mapping, const Target& target,
                            double torque_limit_nm, double lower, double upper) {
    if (!finite_target(target) || target.q < lower || target.q > upper ||
        std::abs(target.dq) > mapping.max_velocity ||
        std::abs(target.tau_ff) > torque_limit_nm) {
        throw std::runtime_error("Unsafe D2 target for " + mapping.name);
    }
    const auto motor = mapping.to_motor(target);
    if (std::abs(motor.position) > robstride::P_MAX ||
        std::abs(motor.velocity) > robstride::V_MAX ||
        motor.kp < 0.0 || motor.kp > robstride::KP_MAX ||
        motor.kd < 0.0 || motor.kd > robstride::KD_MAX ||
        std::abs(motor.torque) > robstride::T_MAX) {
        throw std::runtime_error("D2 target exceeds RS06 wire range for " + mapping.name);
    }
}

inline void validate_target(const Mapping& mapping, const Target& target,
                            double torque_limit_nm) {
    validate_target(mapping,target,torque_limit_nm,mapping.soft_lower,mapping.soft_upper);
}

inline uint32_t joint_health_fault(const Sensor& state, const Mapping& mapping,
                                  int64_t now_ns, double torque_limit_nm,
                                  double temperature_limit_c, bool check_position) {
    if (state.stamp <= 0 || state.stamp > now_ns ||
        now_ns - state.stamp > FEEDBACK_TIMEOUT_NS) return 2;
    if (state.flags != 0 || state.mode != 2) return 3;
    if (!std::isfinite(state.q) || !std::isfinite(state.dq) ||
        !std::isfinite(state.tau) || !std::isfinite(state.temperature) ||
        (check_position && !mapping.accepts_feedback_position(state.q)) ||
        std::abs(state.dq) > mapping.max_velocity ||
        state.temperature >= temperature_limit_c ||
        std::abs(state.tau) > torque_limit_nm + 1.0) return 4;
    return 0;
}

inline uint32_t health_fault(const Snapshot& snapshot,
                             const std::array<Mapping, N>& mappings,
                             int64_t now_ns, double torque_limit_nm,
                             double temperature_limit_c, bool check_calf_feedback_limits = true,
                             bool require_imu = true) {
    if (!snapshot.transport_ok) return 1;
    for (std::size_t i = 0; i < N; ++i) {
        const auto fault = joint_health_fault(snapshot.joints[i], mappings[i], now_ns,
            torque_limit_nm, temperature_limit_c, check_calf_feedback_limits || i % 3 != 2);
        if (fault) return fault;
    }
    if (require_imu && !imu_fresh(snapshot,now_ns)) return 5;
    return 0;
}

inline bool feedback_fresh(const Sensor& a,int64_t now) {
    return a.stamp>0&&a.stamp<=now&&now-a.stamp<=FEEDBACK_TIMEOUT_NS;
}

inline std::string stopped_joint_error(const Sensor& a,const Mapping& m,int64_t now,double temperature_limit) {
    std::string reasons;
    const auto add=[&](const char* reason) {if(!reasons.empty())reasons+=',';reasons+=reason;};
    if(a.stamp<=0)add("missing_feedback");
    else if(a.stamp>now)add("future_feedback");
    else if(now-a.stamp>FEEDBACK_TIMEOUT_NS)add("stale_feedback");
    if(a.mode!=0)add("not_stopped");
    if(a.flags)add("motor_fault");
    if(!std::isfinite(a.q)||(m.check_transition_feedback_limits&&!m.accepts_feedback_position(a.q)))add("position_out_of_bounds");
    if(!std::isfinite(a.dq)||std::abs(a.dq)>.5)add("not_stationary");
    if(!std::isfinite(a.temperature)||a.temperature>=temperature_limit)add("temperature_invalid");
    return reasons;
}

inline std::string stopped_feedback_detail(const Mapping& m,const Sensor& a,int64_t started,int64_t checked) {
    std::ostringstream text;
    text<<m.name<<' '<<m.bus<<'/'<<int(m.id)<<" age_ms=";
    if(a.stamp>0)text<<double(checked-a.stamp)/1e6;else text<<"missing";
    text<<" after_request="<<(a.stamp>0&&a.stamp>=started)
        <<" stamp_ns="<<a.stamp<<" q="<<a.q<<" dq="<<a.dq
        <<" mode="<<a.mode<<" fault=0x"<<std::hex<<a.flags<<std::dec<<" temperature="<<a.temperature;
    return text.str();
}

inline std::string stopped_startup_error(const Snapshot& s,const std::array<Mapping,N>& mappings,
                                         int64_t now,double temperature_limit,double tilt_limit,
                                         bool require_imu = true) {
    for(size_t i=0;i<N;++i) {
        const auto& a=s.joints[i];const auto& m=mappings[i];
        const auto reasons=stopped_joint_error(a,m,now,temperature_limit);
        if(!reasons.empty())
            return "Pre-enable pose/feedback check failed: "+m.name+" reason="+reasons+"; "+
                stopped_feedback_detail(m,a,0,now)+
                "; feedback bounds ["+std::to_string(m.hard_lower-m.feedback_tolerance)+", "+
                std::to_string(m.hard_upper+m.feedback_tolerance)+"] rad, stationary and fault-free (not target soft limits)";
    }
    if(!s.transport_ok)
        return require_imu ? "Pre-enable CAN/IMU freshness check failed" : "Pre-enable CAN transport check failed";
    if(!require_imu) return {};
    if(!imu_fresh(s,now))
        return "Pre-enable CAN/IMU freshness check failed";
    double norm2=0;
    for(double q:s.quaternion) { if(!std::isfinite(q)) return "Pre-enable IMU quaternion invalid"; norm2+=q*q; }
    if(std::abs(std::sqrt(norm2)-1)>.01) return "Pre-enable IMU quaternion not normalized";
    const auto& q=s.quaternion;
    const double tilt=std::acos(std::clamp(2*(q[0]*q[0]+q[3]*q[3])/norm2-1,-1.,1.));
    if(tilt>tilt_limit) return "Pre-enable body tilt exceeds configured limit";
    return {};
}

}  // namespace d2
