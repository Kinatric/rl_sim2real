#pragma once
#include "d2/stand.hpp"

namespace d2 {
// One-way fault exit. Excluded joints never receive another control frame,
// even if their feedback recovers. No position tracking or policy is involved.
class FeedbackDamping {
public:
    static constexpr uint16_t all = 0x0fff;
    uint16_t active() const {return active_;}
    uint16_t stopped() const {return all & ~active_;}
    void exclude(uint16_t mask) {active_ &= ~mask;}
    const std::string& reason() const {return reason_;}
    bool update(const Config& config,const Snapshot& snapshot,int64_t now) {
        // Pure local motor damping does not depend on IMU or ROS. A global
        // transport flag may describe one failed bus; qualify each motor below.
        for(size_t i=0;i<N;++i) {
            if(!(active_&(1U<<i)))continue;
            const auto& state=snapshot.joints[i];
            if(joint_health_fault(state,config.joints[i],now,config.active_torque_limit_nm,
                    config.temperature_limit_c,config.check_calf_feedback_limits||i%3!=2) ||
               std::abs(state.tau)>std::min(config.active_torque_limit_nm,peak_torque_limit(state.dq))+1)
                exclude(uint16_t(1U<<i));
        }
        if(!active_) {reason_="no healthy motors remain for damping";return false;}
        return true;
    }
    StandCommands commands(const Config& config,const Snapshot& snapshot) const {
        StandCommands out;
        for(size_t i=0;i<N;++i) {
            if(!(active_&(1U<<i)))continue;
            const auto& state=snapshot.joints[i];
            const double cap=std::min(config.active_torque_limit_nm,peak_torque_limit(state.dq));
            const double kd=std::abs(state.dq)>1e-9?std::min(PASSIVE_KD,cap/std::abs(state.dq)):PASSIVE_KD;
            out.joint[i]={0,0,0,kd,0};
            out.motor[i]=config.joints[i].passive_command(kd);
        }
        return out;
    }
private:
    uint16_t active_=all;
    std::string reason_;
};
} // namespace d2
