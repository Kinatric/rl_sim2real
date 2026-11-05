#pragma once
#include "d2/command_limits.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
#include "d2/velocity_trajectory.hpp"

namespace d2 {
struct VelocitySettings {
    std::string mode="linear";
    std::array<double,3> acceleration{1.,1.,2.};
    std::array<double,3> deceleration{6.,3.,6.};
    std::array<double,3> acceleration_jerk{10.,10.,20.},deceleration_jerk{60.,30.,60.};
    std::array<double,3> joystick_expo{};
    double stop_timeout_seconds=.500;
    double deceleration_seconds=.100,reverse_hold_seconds=.020;
    double deadzone=.05,neutral_seconds=.100,pose_hold_seconds=1.;
    void validate() const {
        if(mode!="linear"&&mode!="ruckig")throw std::runtime_error("Velocity mode must be linear or ruckig");
        for(const auto& limits:{acceleration,deceleration,acceleration_jerk,deceleration_jerk})
        for(double a:limits)if(!std::isfinite(a)||a<=0)
            throw std::runtime_error("Velocity acceleration/jerk must be finite and positive");
        for(double t:{deceleration_seconds,reverse_hold_seconds,neutral_seconds,pose_hold_seconds,stop_timeout_seconds})
            if(!std::isfinite(t)||t<=0)throw std::runtime_error("Velocity durations must be finite and positive");
        if(!std::isfinite(deadzone)||deadzone<0||deadzone>=1)
            throw std::runtime_error("Velocity deadzone must be in [0,1)");
        for(double expo:joystick_expo)if(!std::isfinite(expo)||expo<0||expo>1)
            throw std::runtime_error("Joystick expo must be in [0,1]");
    }
};
inline double rescale_axis(int raw,double deadzone=.05) {
    const double v=std::clamp(raw/32767.,-1.,1.);
    return std::abs(v)<=deadzone?0.:std::copysign((std::abs(v)-deadzone)/(1-deadzone),v);
}
inline double shape_joystick_axis(int raw,double deadzone,double expo) {
    const double u=rescale_axis(raw,deadzone);
    return (1-expo)*u+expo*u*u*u;
}
inline bool policy_state(const std::string& state) {
    return state=="Warmup"||state=="Blend"||state=="RL";
}
enum class VelocityPhase { idle,accelerating,decelerating,reverse_brake,reverse_hold };
inline const char* phase_name(VelocityPhase p) {
    switch(p) {
        case VelocityPhase::accelerating:return "accelerating";
        case VelocityPhase::decelerating:return "decelerating";
        case VelocityPhase::reverse_brake:return "reverse_brake";
        case VelocityPhase::reverse_hold:return "reverse_hold";
        default:return "idle";
    }
}

// Control-thread owned; no wall clock, allocations, locks or policy history edits.
// Time arguments use the caller's monotonic control clock (seconds).
struct CommandRamp {
    struct Axis {
        VelocityPhase phase=VelocityPhase::idle;
        double start=0,goal=0,began=0,deadline=0;
        bool zero_stop=false;
    };
    const VelocitySettings settings;
    std::array<double,3> requested{},applied{};
    std::array<Axis,3> axes{};
    std::array<VelocityTrajectory,3> trajectories{};
    std::array<double,3> command_acceleration{};
    char destination=0;
    double zero_since=-1,last=-1;
    explicit CommandRamp(VelocitySettings config={}):settings(config){settings.validate();}
    void clear() {requested.fill(0);applied.fill(0);axes={};trajectories={};command_acceleration.fill(0);destination=0;zero_since=-1;last=-1;}
    bool zero() const {return applied==std::array<double,3>{};}
    char key(char k,const std::string& state) {
        if(k=='P'||k=='p'){clear();return 'P';}
        if((k=='0'||k=='9')&&policy_state(state)) {
            requested.fill(0);destination=k;return 0;
        }
        if(k==' ')requested.fill(0);
        if(policy_state(state)&&state!="Warmup"&&!destination) {
            switch(k) {
                case 'w':case 'W':requested[0]+=.1;break;
                case 's':case 'S':requested[0]-=.1;break;
                case 'a':case 'A':requested[1]+=.1;break;
                case 'd':case 'D':requested[1]-=.1;break;
                case 'q':case 'Q':requested[2]+=.1;break;
                case 'e':case 'E':requested[2]-=.1;break;
            }
        }
        clamp_request();
        return k=='0'||k=='1'||k=='9'?k:0;
    }
    void clamp_request() {
        for(size_t i=0;i<3;++i) {
            if(!std::isfinite(requested[i]))throw std::runtime_error("Non-finite velocity input");
            requested[i]=std::clamp(requested[i],-COMMAND_VELOCITY_LIMITS[i],COMMAND_VELOCITY_LIMITS[i]);
        }
    }
    void joystick(const std::array<double,3>& v,const std::string& state) {
        for(double x:v)if(!std::isfinite(x))throw std::runtime_error("Non-finite velocity input");
        if(state!="RL"||destination){requested.fill(0);return;}
        requested=v;clamp_request();
    }
    void axis_step(size_t i,double now,double dt) {
        auto& a=axes[i];auto& v=applied[i];const double target=requested[i];
        double accel_dt=dt;
        const bool braking=a.phase==VelocityPhase::decelerating||a.phase==VelocityPhase::reverse_brake;
        if(braking) {
            const double alpha=std::clamp((now-a.began)/(a.deadline-a.began),0.,1.);
            v=a.start+(a.goal-a.start)*alpha;accel_dt=0;
            if(now+1e-9>=a.deadline) {
                v=a.goal;
                // A final smaller endpoint arriving on the deadline must not
                // start a new 100 ms segment after the old one completes.
                if(a.phase==VelocityPhase::decelerating&&target*v>=0&&std::abs(target)<std::abs(v))v=target;
                if(target!=0&&(a.phase==VelocityPhase::reverse_brake||
                   (a.goal==0&&target*a.start<0))) {
                    a.phase=VelocityPhase::reverse_hold;
                    a.deadline+=settings.reverse_hold_seconds;
                }else a.phase=VelocityPhase::idle;
            }
        }
        if(a.phase==VelocityPhase::reverse_hold) {
            v=0;
            if(target==0){a.phase=VelocityPhase::idle;return;}
            if(now+1e-9<a.deadline)return;
            accel_dt=std::max(0.,std::min(dt,now-a.deadline));
            a.phase=VelocityPhase::idle;
        }
        if(std::abs(target-v)<1e-12){v=target;a.phase=VelocityPhase::idle;return;}
        const bool reverse=target*v<0;
        if(reverse||std::abs(target)<std::abs(v)) {
            const double goal=reverse?0.:target;
            const auto phase=reverse?VelocityPhase::reverse_brake:VelocityPhase::decelerating;
            const bool active=a.phase==VelocityPhase::decelerating||a.phase==VelocityPhase::reverse_brake;
            // Same demand does not rebase the segment. A decreasing endpoint
            // keeps the original deadline, even if new events arrive every tick.
            if(!active||a.goal!=goal||a.phase!=phase) {
                const bool continuing=active&&std::abs(goal)<=std::abs(a.goal);
                if(!continuing)a.deadline=now+settings.deceleration_seconds;
                a.start=v;a.goal=goal;a.began=now;a.phase=phase;
            }
            return;
        }
        a.phase=VelocityPhase::accelerating;
        v+=std::clamp(target-v,-settings.acceleration[i]*accel_dt,settings.acceleration[i]*accel_dt);
        if(std::abs(v-target)<1e-12){v=target;a.phase=VelocityPhase::idle;}
    }
    void ruckig_step(size_t i,double now) {
        auto& a=axes[i];auto& path=trajectories[i];auto& v=applied[i];
        auto& acceleration=command_acceleration[i];
        const double target=requested[i],old_v=v;
        const bool was_braking=a.phase==VelocityPhase::decelerating||a.phase==VelocityPhase::reverse_brake;
        bool finished=path.sample(now,v,acceleration);
        if(!std::isfinite(v)||!std::isfinite(acceleration)) {
            v=old_v;acceleration=0;
            if(!a.zero_stop)a.deadline=now+settings.stop_timeout_seconds;
            a.zero_stop=true;
            path.fallback(now,v,0,a.deadline-now,"nonfinite_output");
            a.phase=VelocityPhase::decelerating;a.start=v;a.goal=0;path.last_demand=target;
            return;
        }
        // Velocity mode does not enforce max_velocity. Commit the bounded
        // output back to the planner state, discarding an overshooting path.
        const double bounded=std::clamp(v,-COMMAND_VELOCITY_LIMITS[i],COMMAND_VELOCITY_LIMITS[i]);
        if(bounded!=v) {v=bounded;acceleration=0;path.active=false;++path.clamps;}
        // A velocity trajectory can mathematically cross zero when its
        // initial acceleration cannot unwind soon enough. Never issue the
        // opposite sign before the explicit zero-hold phase.
        if(was_braking&&a.goal==0&&v*a.start<0) {
            v=0;acceleration=0;path.active=false;finished=true;++path.clamps;
        }
        // Only a full release/reversal owns a stop deadline. A partial
        // reduction cannot consume the budget of a later full release.
        // A fresh repush may cancel an ordinary stop even on its last tick.
        if(a.zero_stop&&(target==0||target*a.start<0)&&now+1e-9>=a.deadline) {
            const double endpoint=0.;
            if(path.active||v!=endpoint) {
                path.fallback(now,v,endpoint,0,"deadline");
                finished=path.sample(now,v,acceleration);
            }
        }
        if(finished&&was_braking&&v==0&&target*a.start<0) {
            a.zero_stop=false;
            a.phase=VelocityPhase::reverse_hold;
            a.deadline=now+settings.reverse_hold_seconds;
        }
        if(a.phase==VelocityPhase::reverse_hold) {
            v=0;acceleration=0;path.active=false;
            if(target==0)a.phase=VelocityPhase::idle;
            else if(now+1e-9<a.deadline)return;
            else a.phase=VelocityPhase::idle;
        }
        // Preserve a linear safety fallback until it finishes; fresh ordinary
        // stick acceleration may replace it, but locked stops stay latched.
        if(target==path.last_demand&&(path.active||path.error_stop())) {
            if(!path.active)a.phase=VelocityPhase::idle;
            return;
        }
        if(std::abs(v-target)<1e-12&&std::abs(acceleration)<1e-12) {
            v=target;acceleration=0;path.active=false;a.phase=VelocityPhase::idle;
            a.zero_stop=false;
            path.last_demand=target;return;
        }
        const bool reverse=target*v<0;
        const bool braking=reverse||std::abs(target)<std::abs(v);
        const double goal=reverse?0.:target;
        const bool zero_stop=reverse||target==0;
        if(zero_stop&&!a.zero_stop)a.deadline=now+settings.stop_timeout_seconds;
        a.zero_stop=zero_stop;
        a.phase=reverse?VelocityPhase::reverse_brake:braking?VelocityPhase::decelerating:VelocityPhase::accelerating;
        a.start=v;a.goal=goal;a.began=now;path.last_demand=target;
        const double remaining=a.zero_stop?std::max(0.,a.deadline-now):settings.stop_timeout_seconds;
        // Repushing while braking must first unwind the current deceleration
        // with the braking jerk. Using the slow startup jerk here could carry
        // the command through zero before accelerating forward again.
        if(!braking&&v*acceleration<0) {
            const double recovery=v+acceleration*std::abs(acceleration)/(2*settings.deceleration_jerk[i]);
            const double endpoint=recovery*v<0?0.:recovery;
            path.plan(now,v,acceleration,endpoint,std::max(std::abs(acceleration),settings.acceleration[i]),
                      settings.deceleration_jerk[i],settings.stop_timeout_seconds,false);
            if(endpoint==0){a.phase=VelocityPhase::decelerating;a.goal=0;}
            return;
        }
        path.plan(now,v,acceleration,goal,
                  braking?settings.deceleration[i]:settings.acceleration[i],
                  braking?settings.deceleration_jerk[i]:settings.acceleration_jerk[i],
                  remaining,a.zero_stop);
        if(path.linear&&path.goal!=goal) {
            a.phase=VelocityPhase::decelerating;a.goal=path.goal;a.deadline=now+remaining;a.zero_stop=true;
        }
        if(path.duration==0)path.sample(now,v,acceleration);
    }
    char advance(double now,bool adaptive_lie=false,bool adaptive_stand=false) {
        if(!std::isfinite(now)||now<0||(last>=0&&now+1e-9<last))
            throw std::runtime_error("Velocity control clock must be finite and monotonic");
        clamp_request();
        const double dt=last<0?0:std::max(0.,now-last);last=now;
        for(size_t i=0;i<3;++i) {
            if(settings.mode=="ruckig")ruckig_step(i,now);
            else {const double before=applied[i];axis_step(i,now,dt);
                command_acceleration[i]=dt>0?(applied[i]-before)/dt:0.;}
        }
        if(destination) {
            // Adaptive B owns its measured-state gate in the shared motion FSM.
            // Keep the destination latched to exclude new velocity/navigation input.
            if(destination=='9'&&adaptive_lie)return 0;
            if(destination=='0'&&adaptive_stand)return 0;
            if(zero()&&zero_since<0)zero_since=now;
            if(!zero())zero_since=-1;
            if(zero_since>=0&&now-zero_since+1e-9>=settings.pose_hold_seconds) {
                const char result=destination;destination=0;zero_since=-1;return result;
            }
        }
        return 0;
    }
};
} // namespace d2
