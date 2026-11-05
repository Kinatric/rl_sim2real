#pragma once

#include "fsm.hpp"
#include "d2/velocity_control.hpp"
#include "d2/battery_lie_gate.hpp"
#include "d2/lie_trajectory.hpp"
#include "d2/stand_reversal.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <iostream>
#include <string>

// Shared D2 motion. Smooth lie-down is opt-in for compatibility with old profiles.
// This FSM has no policy, CAN or hardware mapping dependency.
namespace d2_sim {
constexpr int N = 12;
using Pose = std::array<double, N>;
inline const std::array<const char*, N> names{
    "FL_hip_joint", "FL_thigh_joint", "FL_calf_joint",
    "FR_hip_joint", "FR_thigh_joint", "FR_calf_joint",
    "RL_hip_joint", "RL_thigh_joint", "RL_calf_joint",
    "RR_hip_joint", "RR_thigh_joint", "RR_calf_joint"};
struct Config {
    d2::VelocitySettings velocity;
    d2::LieSettings lie;
    d2::StandSettings stand_up;
    std::string policy_sha256;
    Pose rest{.3,1.1,-2.7,-.3,1.1,-2.7,.3,1.1,-2.7,-.3,1.1,-2.7};
    Pose stand{0,.8,-1.5,0,.8,-1.5,0,.8,-1.5,0,.8,-1.5};
    double prepare_seconds=1, rise_seconds=2, lie_seconds=1.8;
    bool smooth_lie_down=false;
    double lie_hold_seconds=0, lie_release_seconds=0;
    double kp=60, kd=1.5, passive_kd=3, torque_limit=36, dt=.005;
    double lie_total_seconds() const {
        return lie_seconds+(smooth_lie_down?lie_hold_seconds+lie_release_seconds:0.);
    }
};
inline double quintic(double x) {
    x=std::clamp(x,0.,1.);
    return std::clamp(x*x*x*(10+x*(-15+6*x)),0.,1.);
}
struct Context {
    Config config;
    FSM fsm;
    FSMLogSink log_sink;
    Pose q{}, dq{}, target{}, from{};
    Pose target_velocity{},target_acceleration{},joint_kp{},joint_kd{};
    Pose previous_velocity{},previous_joint_kp{},previous_joint_kd{};
    Pose reference_velocity{},reference_acceleration{},output_reference_velocity{},output_reference_acceleration{};
    Pose previous_reference_velocity{},previous_reference_acceleration{};
    std::array<double,4> imu_quaternion{1,0,0,0};
    std::array<double,3> imu_gyro{},imu_acceleration{};
    bool imu_acceleration_valid=false,feedback_fresh=false;
    Pose output_velocity{},output_kp{},output_kd{},lie_lower{},lie_upper{};
    Pose stand_feedback_lower{},stand_feedback_upper{};
    d2::LieTrajectory lie;
    d2::StandReversal rise;
    bool stand_requested=false,stand_pending=false;
    double stand_requested_at=0,stand_stable_since=-1,stand_zero_since=-1;
    const char* stand_origin="none";
    bool joint_gains=false,lie_limits_valid=false,has_imu=false;
    double gyro_norm=0,tilt=0;
    const char* logged_lie_phase="idle";
    d2::BatteryLieGate battery_lie;
    Pose previous_target{}, output_target{};
    double now=0, began=0, ready_at=1, kp=0, kd=3;
    double previous_kp=0, previous_kd=3;
    bool output_target_valid=false, continuous_transition=false;
    bool lie_after_return=false;
    char key=0;
    std::array<double,3> velocity_command{};
    int unavailable_policy_requests=0;
    std::string state() const { return fsm.current_state_->GetStateName(); }
};
inline void request_stand(Context& c,const char* origin,bool pending=false){
    if(!c.stand_requested){c.stand_requested=true;c.stand_requested_at=c.now;c.stand_zero_since=-1;c.stand_origin=origin;}
    c.stand_pending=pending;
}
inline bool prepare_reached(const Context& c){
    for(int i=0;i<N;++i)if(!std::isfinite(c.q[i])||!std::isfinite(c.dq[i])||
        std::abs(c.previous_target[i]-c.config.rest[i])>c.config.stand_up.prepare_error||
        std::abs(c.q[i]-c.config.rest[i])>c.config.stand_up.prepare_error||
        std::abs(c.dq[i])>c.config.stand_up.prepare_speed)return false;
    return true;
}
inline d2::LieSettings stand_planner_settings(const Context& c){
    auto s=c.config.lie;if(c.config.stand_up.adaptive())s.total_timeout=c.config.stand_up.total_timeout;return s;
}
inline d2::StandMotionLog stand_log(const Context& c){
    d2::StandMotionLog l;l.phase=c.stand_pending?"braking":c.rise.phase;l.origin=c.stand_origin;
    l.requested_at=c.stand_requested_at;l.segment_began=c.rise.segment_began;l.duration=c.rise.duration;
    l.planning_us=c.rise.planning_us;l.gain_scale=c.rise.support.log.scale;l.gain_delta_nm=c.rise.support.log.gain_delta_nm;
    l.binding_joint=c.rise.support.log.binding_joint;l.v=c.reference_velocity;l.a=c.reference_acceleration;return l;
}
inline bool rise_sent_done(const Context& c){
    if(!c.rise.done)return false;
    if(!c.config.stand_up.adaptive())return true;
    for(int i=0;i<N;++i)if(std::abs(c.previous_target[i]-c.rise.goal[i])>1e-8||
        std::abs(c.previous_reference_velocity[i])>1e-8||std::abs(c.previous_reference_acceleration[i])>1e-8)return false;
    return true;
}
inline bool can_reverse_to_stand(const Context& c){
    return c.config.lie.allow_stand_reversal&&(c.state()=="GetDown"||!c.lie.planned)&&c.lie.requested&&
        (c.lie.source_mask&(2U|4U|8U))==0&& // SA, battery and input-timeout exits cannot reverse.
        (c.lie.result==d2::LieResult::running||c.lie.result==d2::LieResult::completed);
}
inline void end_lie(Context& c,d2::LieResult result,const std::string& reason){
    if(c.lie.result!=d2::LieResult::running)return;
    c.lie.terminate(result,reason);
    c.battery_lie.failed=result==d2::LieResult::aborted;
    if(c.log_sink)c.log_sink(result==d2::LieResult::aborted?"ERROR":"INFO",
        std::string("Getting down ")+(result==d2::LieResult::aborted?"aborted: ":"cancelled: ")+reason);
}
class State : public FSMState {
public:
    State(Context& context, const std::string& name):FSMState(name), c(context) {}
    void Exit() override {}
    void Enter() override {
        const auto previous=c.fsm.previous_state_?c.fsm.previous_state_->GetStateName():std::string{};
        const bool interrupt=c.config.lie.v3()&&(previous=="GetUp"||previous=="ReturnStand"||
            (previous=="Prepare"&&c.config.stand_up.adaptive()));
        const bool had_rise=c.rise.active;
        const auto rise_bounds=c.rise.bounds;
        d2::LieHandoffLimits handoff;
        if(state_name_=="GetDown"&&interrupt)
            handoff=had_rise?rise_bounds:
                d2::LieHandoffLimits::quintic(c.from,c.config.stand,previous=="GetUp"?c.config.rise_seconds:2.);
        if (!c.log_sink) std::cout << "[D2 FSM] " << state_name_ << " t=" << c.now << '\n';
        c.began=c.now;
        c.from=c.q;
        c.continuous_transition=false;
        entry_kp=c.config.kp; entry_kd=c.config.kd;
        // A loaded joint needs its tracking error to support gravity. Start from
        // the previous output, not a fresh measured position that removes it.
        // The hardware adapter supplies the last bounded target when available.
        if(c.config.smooth_lie_down && c.fsm.previous_state_) {
            const auto& previous=c.fsm.previous_state_->GetStateName();
            if(((state_name_=="GetDown" || state_name_=="ReturnStand") && previous!="Passive") ||
               (state_name_=="GetUp" && previous=="GetDown")) {
                c.from=c.previous_target;
                entry_kp=c.previous_kp; entry_kd=c.previous_kd;
                c.continuous_transition=true;
            }
        }
        // The planned Prepare -> GetUp boundary has an exact shared endpoint.
        if(state_name_=="GetUp" && c.fsm.previous_state_ &&
           c.fsm.previous_state_->GetStateName()=="Prepare") c.from=c.config.rest;
        if(state_name_=="Passive" || state_name_=="GetDown") c.velocity_command.fill(0);
        if(state_name_=="Passive" || state_name_=="GetDown" || state_name_=="Warmup") c.lie_after_return=false;
        c.rise.active=false;
        const bool adaptive_stand=c.config.stand_up.adaptive()&&
            (state_name_=="Prepare"||state_name_=="GetUp"||state_name_=="ReturnStand");
        if(adaptive_stand){
            if(!c.lie_limits_valid)throw std::runtime_error("Adaptive stand requires joint limits");
            for(int i=0;i<N;++i)if(!std::isfinite(c.q[i])||c.q[i]<c.stand_feedback_lower[i]||c.q[i]>c.stand_feedback_upper[i])
                throw std::runtime_error("Adaptive stand entry feedback outside bounds joint="+std::to_string(i));
            request_stand(c,previous=="Passive"?"passive":previous=="GetDown"?"lie_reversal":"return_stand");
            d2::LieHandoffLimits source;
            if(had_rise)source=rise_bounds;
            else if(previous=="GetDown"){
                source.velocity=c.lie.bounded_handoff?c.lie.interrupt_velocity_bound:c.config.lie.velocity;
                source.acceleration=c.lie.bounded_handoff?c.lie.interrupt_acceleration_bound:c.config.lie.acceleration;
            }
            // Passive and a settled policy have no differentiable moving reference.
            // Their last commanded PD velocity remains separate from the reference.
            const bool preparing=state_name_=="Prepare";
            auto rise_lower=c.lie_lower,rise_upper=c.lie_upper;
            for(int i=0;i<N;++i)if(!std::isfinite(c.stand_feedback_lower[i])) {
                // A disabled feedback gate admits the measured starting pose;
                // the trajectory still heads inward to its bounded target.
                c.from[i]=c.previous_target[i];
                rise_lower[i]=std::min(rise_lower[i],c.previous_target[i]);
                rise_upper[i]=std::max(rise_upper[i],c.previous_target[i]);
            }
            c.rise.start(c.now,stand_planner_settings(c),c.previous_target,c.previous_reference_velocity,c.previous_reference_acceleration,
                c.previous_velocity,c.previous_joint_kp,c.previous_joint_kd,c.config.rest,
                preparing?c.config.rest:c.config.stand,c.config.rise_seconds,rise_lower,rise_upper,source,
                preparing?&c.config.stand_up.prepare:&c.config.stand_up.rise,c.stand_requested_at,
                preparing?"preparing":state_name_=="ReturnStand"?"returning":"rising");
            c.from=c.previous_target;c.continuous_transition=true;logged_rise_phase="idle";
            if(previous=="GetDown"){c.lie.reset(true);c.battery_lie={};}
        }else if(state_name_=="GetUp"&&previous=="GetDown"&&c.config.lie.allow_stand_reversal){
            if(!c.lie_limits_valid)throw std::runtime_error("Stand reversal requires joint limits");
            d2::LieHandoffLimits source;
            source.velocity=c.lie.bounded_handoff?c.lie.interrupt_velocity_bound:c.config.lie.velocity;
            source.acceleration=c.lie.bounded_handoff?c.lie.interrupt_acceleration_bound:c.config.lie.acceleration;
            c.rise.start(c.now,c.config.lie,c.previous_target,c.previous_reference_velocity,c.previous_reference_acceleration,
                c.previous_velocity,c.previous_joint_kp,c.previous_joint_kd,c.config.rest,c.config.stand,
                c.config.rise_seconds,c.lie_lower,c.lie_upper,source);
            c.from=c.previous_target;c.continuous_transition=true;
            c.lie.reset(true);c.battery_lie={};logged_rise_phase="idle";
        }
        if(state_name_=="GetDown"&&c.config.lie.adaptive()) {
            if(!c.lie_limits_valid)throw std::runtime_error("Adaptive lie requires configured joint limits");
            c.lie.start(c.now,c.config.lie,c.previous_target,c.previous_velocity,
                c.previous_joint_kp,c.previous_joint_kd,c.lie_lower,c.lie_upper,&c.q,
                interrupt?&c.previous_reference_velocity:nullptr,
                c.config.lie.v3()?&c.previous_reference_acceleration:nullptr,
                interrupt?&handoff:nullptr);
            c.continuous_transition=true;
            // Completion is shared with Select/battery, including a late request.
            c.battery_lie.enabled=true;c.battery_lie.verified=c.battery_lie.completed=c.battery_lie.failed=false;
        }
        if(state_name_=="Passive"&&c.config.lie.adaptive()&&!c.lie.completed)c.lie.reset(true);
        if(state_name_=="Prepare"&&c.config.lie.adaptive()){c.lie.reset();c.battery_lie={};}
        if(state_name_=="Stand"||state_name_=="Passive"||state_name_=="GetDown")c.stand_requested=c.stand_pending=false;
    }
    void Run() override {
        if(c.rise.active&&(state_name_=="GetUp"||state_name_=="Prepare"||state_name_=="ReturnStand")){
            c.rise.advance(c.now,stand_planner_settings(c),c.q,c.dq,c.previous_joint_kp,c.previous_joint_kd,c.config.kp,c.config.kd);
            c.target=c.rise.q;c.target_velocity=c.rise.pd_v;c.target_acceleration=c.rise.a;
            c.reference_velocity=c.rise.v;c.reference_acceleration=c.rise.a;
            c.joint_gains=true;c.joint_kp=c.rise.support.kp;c.joint_kd=c.rise.support.kd;
            c.kp=c.joint_kp[0];c.kd=c.joint_kd[0];
            if(c.log_sink&&logged_rise_phase!=c.rise.phase){
                c.log_sink("INFO",std::string(c.config.stand_up.adaptive()?"Adaptive stand: ":"Stand reversal: ")+c.rise.phase+
                    " elapsed="+std::to_string(c.now-c.rise.began)+" trajectory="+std::to_string(c.rise.duration));
                logged_rise_phase=c.rise.phase;
            }
            return;
        }
        if(state_name_=="GetDown"&&c.config.lie.adaptive()) {
            // The final output has already been sent. Preserve the outcome and
            // phase until CheckChange moves to Passive on this sample.
            if(c.lie.completed)return;
            c.lie.applied_kp=c.previous_joint_kp;c.lie.applied_kd=c.previous_joint_kd;
            const double release=c.lie.advance(c.now,c.config.lie,c.q,c.dq);
            c.target=c.lie.q;c.target_velocity=c.lie.v;c.target_acceleration=c.lie.a;c.joint_gains=true;
            c.reference_velocity=c.lie.v;c.reference_acceleration=c.lie.a;
            if(c.config.lie.v3())for(int i=0;i<N;++i){
                // Reference derivative and PD velocity are deliberately separate
                // during an interrupted q-only rise. Never erase the PD load.
                c.target_velocity[i]+=c.lie.pd_offset[i];
                if(c.now>c.lie.began+1e-9){
                    const double budget=std::max(0.,c.config.lie.support_gains.gain_torque_rate*.005-c.lie.support.log.gain_delta_nm);
                    // A q-only rise used zero PD velocity. During reversal,
                    // do not add an upward velocity feed-forward just because
                    // the continuous position reference is still braking.
                    const double goal_offset=c.lie.reversing&&c.config.lie.direct_reverse()&&
                        c.lie.v[i]*c.lie.reverse_direction[i]<0?-c.lie.v[i]:0;
                    const double change=goal_offset-c.lie.pd_offset[i];
                    const double delta=std::min(std::abs(change),budget/std::max(.01,c.previous_joint_kd[i]));
                    c.lie.pd_offset[i]+=std::copysign(delta,change);
                }
            }
            c.lie.support.update(c.now,c.config.lie.support_gains,c.target,c.target_velocity,c.q,c.dq,
                c.previous_joint_kp,c.previous_joint_kd,c.lie.release_at>=0,release,c.config.passive_kd);
            c.joint_kp=c.lie.support.kp;c.joint_kd=c.lie.support.kd;
            c.kp=c.joint_kp[0];c.kd=c.joint_kd[0];
            if(c.config.lie.v3()&&c.lie.release_elapsed+1e-9>=c.config.lie.release_seconds&&!c.lie.recovering){
                bool done=true;for(int i=0;i<N;++i)done&=c.joint_kp[i]<=1e-6&&std::abs(c.joint_kd[i]-c.config.passive_kd)<=1e-6;
                if(done){
                    if(c.config.lie.simple())c.lie.completion_pending=true;
                    else {c.lie.completed=true;c.lie.phase="completed";}
                }
            }
            c.battery_lie.verified=c.lie.release_at>=0;c.battery_lie.completed=c.lie.completed;
            return;
        }
        if(state_name_=="Passive") {
            c.target=c.q; c.kp=0; c.kd=c.config.passive_kd;
        } else {
            c.kp=c.config.kp; c.kd=c.config.kd;
            if(c.continuous_transition) {
                // RL and interrupted unloading can have different gains. Ease
                // into motion gains without adding a first-sample torque jump.
                const double gain=quintic((c.now-c.began)/.25);
                c.kp=(1-gain)*entry_kp+gain*c.config.kp;
                c.kd=(1-gain)*entry_kd+gain*c.config.kd;
            }
            if(state_name_=="GetDown" && c.config.smooth_lie_down) {
                c.battery_lie.update(c.now,c.now-c.began,c.config.lie_seconds,c.q,c.dq,c.config.rest);
                const double elapsed=c.battery_lie.enabled?c.battery_lie.effective_elapsed:c.now-c.began;
                const double release=quintic((elapsed-c.config.lie_seconds-
                    c.config.lie_hold_seconds)/c.config.lie_release_seconds);
                c.kp*=1-release;
                c.kd=(1-release)*c.kd+release*c.config.passive_kd;
            }
            if(state_name_=="Stand") { c.target=c.config.stand; return; }
            const double seconds=state_name_=="Prepare" ? c.config.prepare_seconds :
                                 state_name_=="GetUp" ? c.config.rise_seconds : c.config.lie_seconds;
            double a=std::clamp((c.now-c.began)/seconds,0.,1.);
            if(state_name_=="GetUp" || (state_name_=="GetDown" && c.config.smooth_lie_down)) a=quintic(a);
            const auto& goal=state_name_=="GetUp" ? c.config.stand : c.config.rest;
            for(int i=0;i<N;++i) c.target[i]=(1-a)*c.from[i]+a*goal[i];
            if(c.config.lie.v3()&&state_name_=="GetUp"){
                const double x=std::clamp((c.now-c.began)/seconds,0.,1.);
                for(int i=0;i<N;++i){double delta=goal[i]-c.from[i];c.reference_velocity[i]=delta*30*x*x*(1-x)*(1-x)/seconds;c.reference_acceleration[i]=delta*60*x*(1-x)*(1-2*x)/(seconds*seconds);}
            }
        }
    }
    std::string CheckChange() override {
        if(c.key=='1') {
            ++c.unavailable_policy_requests;
            if (c.log_sink) c.log_sink("WARNING", "Policy unavailable; keeping current state.");
            else std::cout << "[D2] The new policy is not configured; the old policy will not be loaded. Keeping the current state.\n";
        }
        if(c.key=='p' || c.key=='P') return "Passive";
        if(state_name_=="GetDown"&&c.config.lie.adaptive())return c.lie.completed?"Passive":"GetDown";
        if(state_name_=="Passive") {
            if(c.key=='0') {
                if(c.now+1e-9>=c.ready_at) return c.config.stand_up.adaptive()&&prepare_reached(c)?"GetUp":"Prepare";
                if (c.log_sink) c.log_sink("NOTE", "Initial settling: wait until t=" + std::to_string(c.ready_at));
                else std::cout << "[D2] Initial settling: wait until t=" << c.ready_at << '\n';
            }
        } else if(state_name_=="Prepare" || state_name_=="GetUp" || state_name_=="Stand") {
            if(c.key=='9') return "GetDown";
            // Repeated 0 never restarts the transition.
            if(state_name_=="Prepare" && (c.rise.active?rise_sent_done(c):c.now-c.began+1e-9>=c.config.prepare_seconds)) return "GetUp";
            if(state_name_=="GetUp" && (c.rise.active?rise_sent_done(c):c.now-c.began+1e-9>=c.config.rise_seconds)) return "Stand";
        } else {
            if(c.key=='0') return "GetUp";
            if(c.battery_lie.enabled) {
                if(c.battery_lie.verified&&!c.battery_lie.failed&&
                   c.battery_lie.effective_elapsed+1e-9>=c.config.lie_total_seconds()) {
                    c.battery_lie.completed=true;return "Passive";
                }
                return state_name_;
            }
            if(c.now-c.began+1e-9>=c.config.lie_total_seconds()) return "Passive";
        }
        return state_name_;
    }
private:
    Context& c;
    double entry_kp=0, entry_kd=0;
    std::string logged_rise_phase="idle";
};
class Factory : public FSMFactory {
public:
    explicit Factory(const std::string&) {}
    std::shared_ptr<FSMState> CreateState(void* context,const std::string& name) override {
        return std::make_shared<State>(*static_cast<Context*>(context),name);
    }
    std::string GetType() const override { return "d2"; }
    std::vector<std::string> GetSupportedStates() const override { return {"Passive","Prepare","GetUp","Stand","GetDown"}; }
    std::string GetInitialState() const override { return "Passive"; }
};
inline void reset(Context& c, double now) {
    c.now=now; c.ready_at=now+1.; c.key=0;
    c.output_target_valid=false; c.continuous_transition=false;
    c.lie.reset();c.lie.estimate={};c.lie.recent_since=-1;c.logged_lie_phase="idle";c.battery_lie={};
    c.rise.reset();
    c.stand_requested=c.stand_pending=false;c.stand_stable_since=c.stand_zero_since=-1;c.stand_origin="none";
    c.target_velocity.fill(0);c.target_acceleration.fill(0);c.joint_gains=false;
    c.lie_after_return=false;
    c.velocity_command.fill(0);
    c.fsm=*FSMManager::GetInstance().CreateFSM("d2",&c,c.log_sink);
    c.fsm.Run();
}
inline void tick(Context& c) {
    if(c.config.stand_up.adaptive()){
        const auto& s=c.config.stand_up;
        bool stable=c.has_imu&&c.feedback_fresh&&std::isfinite(c.gyro_norm)&&std::isfinite(c.tilt)&&
            c.gyro_norm<=s.stable_gyro&&c.tilt<=s.stable_tilt&&c.velocity_command==std::array<double,3>{};
        for(double x:c.dq)stable&=std::isfinite(x)&&std::abs(x)<=s.stable_speed;
        if(stable){if(c.stand_stable_since<0)c.stand_stable_since=c.now;}else c.stand_stable_since=-1;
        if(c.key=='P'||c.key=='p'||c.key=='9'||c.lie.locked())c.stand_requested=c.stand_pending=false;
        if(c.stand_pending){
            if(c.velocity_command==std::array<double,3>{}&&c.stand_zero_since<0)c.stand_zero_since=c.now;
            if(c.stand_stable_since>=0&&c.now-c.stand_stable_since+1e-9>=s.stable_seconds){c.key='0';c.stand_pending=false;}
            else if(c.stand_zero_since>=0&&c.now-c.stand_zero_since>=s.stable_timeout)throw std::runtime_error("Adaptive stand stability timeout");
        }
        if(c.stand_requested&&c.now-c.stand_requested_at>=s.total_timeout)throw std::runtime_error("Adaptive stand request timeout");
    }
    if(c.config.lie.v3()||c.config.lie.v3_settings.observe_only){
        bool stable=c.has_imu&&c.feedback_fresh&&std::isfinite(c.gyro_norm)&&std::isfinite(c.tilt)&&c.gyro_norm<=c.config.lie.stable_gyro&&c.tilt<=c.config.lie.stable_tilt;
        for(double x:c.dq)stable&=std::isfinite(x)&&std::abs(x)<=c.config.lie.stable_speed;
        c.lie.observe_stability(c.now,c.config.lie,stable&&c.velocity_command==std::array<double,3>{});
        c.lie.estimate.update(c.now,c.config.lie.v3_settings,c.q,c.dq,c.imu_quaternion,c.imu_gyro,c.imu_acceleration,c.feedback_fresh&&c.imu_acceleration_valid,stable);
        if(c.config.lie.v3()&&c.state()!="Passive"&&c.key!='P'&&c.key!='p'&&!c.lie.estimate.valid)throw std::runtime_error("v3 invalid IMU/encoder feedback");
    }
    c.previous_reference_velocity=c.output_target_valid?c.output_reference_velocity:c.reference_velocity;
    c.previous_reference_acceleration=c.output_target_valid?c.output_reference_acceleration:c.reference_acceleration;
    c.reference_velocity.fill(0);c.reference_acceleration.fill(0);
    // Capture before FSM::Run advances the old state. That intermediate target
    // has not been sent and must not become the start of an interrupted motion.
    c.previous_target=c.output_target_valid?c.output_target:c.target;
    c.previous_velocity=c.output_target_valid?c.output_velocity:c.target_velocity;
    for(int i=0;i<N;++i) {
        c.previous_joint_kp[i]=c.output_target_valid?c.output_kp[i]:(c.joint_gains?c.joint_kp[i]:c.kp);
        c.previous_joint_kd[i]=c.output_target_valid?c.output_kd[i]:(c.joint_gains?c.joint_kd[i]:c.kd);
    }
    c.previous_kp=c.kp; c.previous_kd=c.kd;
    c.output_target_valid=false;
    c.target_velocity.fill(0);c.target_acceleration.fill(0);c.joint_gains=false;
    const bool damping=c.key=='P'||c.key=='p';
    // Preempt before Run(): a timed-out GetDown must not throw again while the
    // fault handler is trying to enter healthy-motor damping.
    if(damping){
        end_lie(c,d2::LieResult::cancelled,"manual damping");
        c.lie.reset(true);c.fsm.RequestStateChange("Passive");
    }
    const bool stand_reverse=!damping&&c.key=='0'&&c.state()=="GetDown"&&can_reverse_to_stand(c);
    if(!damping&&c.key=='0'&&can_reverse_to_stand(c)&&!c.lie.planned){
        end_lie(c,d2::LieResult::cancelled,"manual stand during lie braking");
        c.lie.reset(true);c.battery_lie={};
    }
    if(stand_reverse){
        // Preempt before the old trajectory advances or unloads another frame.
        // Enter consumes its source bounds before clearing the cancelled request.
        end_lie(c,d2::LieResult::cancelled,"manual stand reversal");
        c.fsm.RequestStateChange("GetUp");
    }
    if(c.config.lie.adaptive()) {
        if(!damping&&!stand_reverse) {
            if(c.key=='9'&&c.state()!="Passive")c.lie.request(c.now);
            if(c.lie.locked()) {
                c.key=0;
                if(c.config.lie.v3()&&(c.state()=="GetUp"||c.state()=="ReturnStand"||
                    (c.state()=="Prepare"&&c.config.stand_up.adaptive())))c.key='9';
                else if(c.state()!="GetDown"&&c.lie.ready(c.now,c.config.lie,c.dq,
                    c.velocity_command==std::array<double,3>{},c.has_imu,c.gyro_norm,c.tilt))c.key='9';
            }
        }
    }
    c.fsm.Run();
    // Apply requested transitions in this control sample, especially P damping.
    if(c.fsm.mode_==FSM::Mode::CHANGE) c.fsm.Run();
    if(c.config.lie.adaptive()&&c.logged_lie_phase!=c.lie.phase) {
        if(c.log_sink)c.log_sink("INFO",std::string("Adaptive lie: ")+c.lie.phase+
            " elapsed="+std::to_string(c.lie.requested?c.now-c.lie.requested_at:0)+" trajectory="+std::to_string(c.lie.duration));
        c.logged_lie_phase=c.lie.phase;
    }
    c.key=0;
}
} // namespace d2_sim
