#pragma once
#include <ruckig/ruckig.hpp>
#include <chrono>
#include <algorithm>
#include <cmath>
#include <string_view>

namespace d2 {
// One fixed-size velocity trajectory per axis: no synchronization, cloud,
// position targets, heap allocation or second smoothing stage.
struct VelocityTrajectory {
    ruckig::Trajectory<1> trajectory;
    bool active=false,linear=false;
    double began=0,duration=0,start=0,goal=0,last_demand=0;
    double calculation_us=0;
    const char* fallback_reason="none";
    unsigned long plans=0,fallbacks=0,clamps=0;

    bool error_stop() const {return std::string_view(fallback_reason)=="ruckig_error"||std::string_view(fallback_reason)=="nonfinite_output";}
    void fallback(double now,double value,double target,double remaining,const char* reason) {
        active=true;linear=true;began=now;start=value;goal=target;
        duration=std::max(0.,remaining);fallback_reason=reason;++fallbacks;
    }
    void plan(double now,double value,double acceleration,double target,
              double max_acceleration,double max_jerk,double budget,bool braking) {
        ruckig::Ruckig<1> planner;
        ruckig::InputParameter<1> input;
        input.control_interface=ruckig::ControlInterface::Velocity;
        input.synchronization=ruckig::Synchronization::None;
        input.current_position={0};input.current_velocity={value};
        input.current_acceleration={acceleration};
        input.target_velocity={target};input.target_acceleration={0};
        input.max_acceleration={max_acceleration};input.max_jerk={max_jerk};
        const auto begin=std::chrono::steady_clock::now();
        auto result=ruckig::Result::Error;
        try {result=planner.calculate(input,trajectory);}catch(const std::exception&){}
        calculation_us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-begin).count();
        ++plans;
        if(result<0) {
            fallback(now,value,0,budget,"ruckig_error");return;
        }
        const double time=trajectory.get_duration();
        if(!std::isfinite(time)||time<0) {
            fallback(now,value,0,budget,"ruckig_error");return;
        }
        if(braking&&time>budget+1e-9) {
            fallback(now,value,target,budget,"deadline");return;
        }
        active=true;linear=false;began=now;start=value;goal=target;duration=time;
        fallback_reason="none";
    }
    // Returns true only when the actual sampled output has reached its target.
    bool sample(double now,double& velocity,double& acceleration) {
        if(!active)return false;
        const double elapsed=std::max(0.,now-began);
        if(elapsed+1e-9>=duration) {
            velocity=goal;acceleration=0;active=false;return true;
        }
        if(linear) {
            velocity=start+(goal-start)*elapsed/duration;
            acceleration=(goal-start)/duration;
        }else {
            double position;trajectory.at_time(elapsed,position,velocity,acceleration);
        }
        return false;
    }
};
} // namespace d2
