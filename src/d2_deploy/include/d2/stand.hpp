#pragma once
#include "d2/config.hpp"
#include "d2/motor_safety.hpp"
#include "d2_stand_config.hpp"
#include <limits>

namespace d2 {
// Keep low-level standing separate from the legacy policy's training limits.
// These are model bounds, not a claim about measured hardware limits.
inline constexpr std::array<double,N> MODEL_LOWER{
    -1.05,-1.57,-2.72,-1.05,-1.57,-2.72,-1.05,-.52,-2.72,-1.05,-.52,-2.72};
inline constexpr std::array<double,N> MODEL_UPPER{
    1.05,3.49,-.84,1.05,3.49,-.84,1.05,4.54,-.84,1.05,4.54,-.84};

inline void verify_mapping(const Config& hardware,const std::filesystem::path& file) {
    const auto y=YAML::LoadFile(file.string())["joints"];
    if(y.size()!=N) throw std::runtime_error("Mapping reference must contain 12 joints");
    // Accept either the existing 160 wiring or the complete Nano USB binding.
    // Never accept mixed naming, swapped legs, or repeated channels.
    static constexpr const char* legacy[]{"can2","can1","can3","can4"};
    static constexpr const char* rk3576[]{"can1","can0","can2","can3"};
    static constexpr const char* nano[]{"d2_fl","d2_fr","d2_rl","d2_rr"};
    bool legacy_topology=true,nano_topology=true,rk3576_topology=true;
    for(size_t i=0;i<N;++i) {
        const auto& m=hardware.joints[i];
        legacy_topology=legacy_topology && m.bus==legacy[i/3] && m.id==i%3+1;
        rk3576_topology=rk3576_topology && m.bus==rk3576[i/3] && m.id==i%3+1;
        nano_topology=nano_topology && m.bus==nano[i/3] && m.id==i%3+1;
    }
    if(!legacy_topology && !nano_topology && !rk3576_topology)
        throw std::runtime_error("D2 requires complete FL/FR/RL/RR topology: can2/can1/can3/can4 or d2_fl/d2_fr/d2_rl/d2_rr or RK3576 can1/can0/can2/can3; IDs 1/2/3 per leg");
    for(size_t i=0;i<N;++i) {
        const auto& m=hardware.joints[i]; const auto r=y[i];
        if(r["name"].as<std::string>()!=m.name||r["bus"].as<std::string>()!=m.bus||
           r["can_id"].as<int>()!=m.id||r["direction"].as<double>()!=m.direction||
           std::abs(r["offset_rad"].as<double>()-m.offset)>1e-10||
           r["external_ratio"].as<double>()!=m.ratio)
            throw std::runtime_error("Hardware mapping differs from verified viewer mapping: "+m.name);
    }
}

inline void validate_stand_profile(const Config& hardware,const d2_sim::Config& motion) {
    if(hardware.transition_torque_limit_nm!=motion.torque_limit||
       hardware.active_torque_limit_nm<motion.torque_limit)
        throw std::runtime_error("Stand hardware torque limit must match shared motion configuration");
    if(hardware.require_model_qualification)
        throw std::runtime_error("Stand-only does not qualify a policy model");
    // Input requirements are checked by the selected runtime input adapter.
    // Missing physical values are reported by --check-config and block startup.
    if(!hardware.incomplete_fields.empty()) return;
    for(size_t i=0;i<N;++i) {
        const auto& m=hardware.joints[i];
        if(m.hard_lower<MODEL_LOWER[i]-1e-12||m.hard_upper>MODEL_UPPER[i]+1e-12)
            throw std::runtime_error("Hardware limits exceed D2 model bounds: "+m.name);
        for(double q:{motion.rest[i],motion.stand[i]})
            validate_target(m,{q,0,motion.kp,motion.kd,0},motion.torque_limit);
        if(motion.lie.adaptive()) {
            validate_target(m,{motion.lie.pose[i],motion.lie.velocity[i],motion.kp,motion.kd,0},motion.torque_limit);
            if(motion.lie.support_gains.adaptive())validate_target(m,{motion.lie.pose[i],0,
                motion.lie.support_gains.kp_target[i],motion.lie.support_gains.kd_target[i],0},motion.torque_limit);
            if(motion.lie.velocity[i]>m.max_velocity)throw std::runtime_error("Lie velocity exceeds joint limit: "+m.name);
        }
        if(motion.stand_up.adaptive())for(const auto& limits:{motion.stand_up.prepare,motion.stand_up.rise})
            if(limits.velocity[i]>m.max_velocity)throw std::runtime_error("Stand velocity exceeds joint limit: "+m.name);
    }
}

inline void configure_lie_limits(d2_sim::Context& c,const Config& config) {
    for(size_t i=0;i<N;++i){const auto& m=config.joints[i];c.lie_lower[i]=m.soft_lower;c.lie_upper[i]=m.soft_upper;
        c.stand_feedback_lower[i]=m.check_transition_feedback_limits?m.hard_lower-m.feedback_tolerance:-std::numeric_limits<double>::infinity();
        c.stand_feedback_upper[i]=m.check_transition_feedback_limits?m.hard_upper+m.feedback_tolerance:std::numeric_limits<double>::infinity();}
    c.lie_limits_valid=true;
}

struct StandCommands {
    std::array<robstride::Command,N> motor{};
    std::array<Target,N> joint{};
};

inline StandCommands stand_commands(const Config& config,const d2_sim::Context& motion,
                                    const Snapshot& snapshot) {
    StandCommands result;
    const auto state=motion.state();
    const bool passive=state=="Passive";
    const bool transition=state=="Prepare"||state=="GetUp"||state=="GetDown"||motion.rise.active;
    for(size_t i=0;i<N;++i) {
        const auto& m=config.joints[i]; const auto& measured=snapshot.joints[i];
        Target target{passive?measured.q:motion.target[i],motion.target_velocity[i],
            motion.joint_gains?motion.joint_kp[i]:motion.kp,motion.joint_gains?motion.joint_kd[i]:motion.kd,0};
        double lower=m.soft_lower,upper=m.soft_upper;
        // An onsite transition may start just outside the target interval.
        // Admit only the segment from the measured start towards that interval;
        // never ask a joint that has already moved inward to move back out.
        if(config.commissioning_test&&transition) {
            if(!std::isfinite(motion.from[i])||!std::isfinite(measured.q)||
               (m.check_transition_feedback_limits&&(!m.accepts_feedback_position(motion.from[i])||!m.accepts_feedback_position(measured.q))))
                throw std::runtime_error("Stand transition feedback outside bounds: "+m.name);
            const double from=motion.from[i];
            validate_target(m,target,motion.config.torque_limit,
                            std::min(lower,from),std::max(upper,from));
            if(from<lower) {
                lower=std::max(from,std::min(measured.q,lower));
                target.q=std::max(target.q,lower);
            }
            if(from>upper) {
                upper=std::min(from,std::max(measured.q,upper));
                target.q=std::min(target.q,upper);
            }
        }
        if(!passive) validate_target(m,target,motion.config.torque_limit,lower,upper);
        if(motion.rise.active&&std::abs(target.q-motion.target[i])>1e-9)
            throw std::runtime_error("Adaptive stand target unexpectedly clipped: "+m.name);
        const double limit=std::min(motion.config.torque_limit,peak_torque_limit(measured.dq));
        const double requested=target.kp*(target.q-measured.q)+target.kd*(target.dq-measured.dq)+target.tau_ff;
        // Preserve the exact target when no limiting is necessary (including
        // the first transition sample, whose position error must remain zero).
        if(!passive&&((motion.config.lie.adaptive()&&state=="GetDown")||motion.rise.active)&&std::abs(requested)>limit) {
            const double scale=limit/std::abs(requested);target.kp*=scale;target.kd*=scale;
        } else if(passive||std::abs(requested)>limit) target=limit_pd_intent(target,measured,limit);
        if(!passive) validate_target(m,target,limit,lower,upper);
        const double implied=target.kp*(target.q-measured.q)+target.kd*(target.dq-measured.dq)+target.tau_ff;
        if(!std::isfinite(implied)||std::abs(implied)>limit+1e-6)
            throw std::runtime_error("Stand PD intent exceeds envelope: "+m.name);
        result.joint[i]=target;
        result.motor[i]=passive ? m.passive_command(target.kd) : m.to_motor(target);
        // Invoke the actual encoder in the software validation path as well.
        (void)robstride::control(m.id,result.motor[i]);
    }
    return result;
}
} // namespace d2
