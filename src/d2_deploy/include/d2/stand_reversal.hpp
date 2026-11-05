#pragma once
#include "d2/lie_trajectory.hpp"
#include "d2/stand_settings.hpp"

namespace d2 {
struct StandMotionLog {
    std::string phase="idle",origin="none";
    double requested_at=0,segment_began=0,duration=0,planning_us=0,gain_scale=1,gain_delta_nm=0;
    int binding_joint=-1;
    LiePose v{},a{};
    static void header(std::ostream& f){
        f<<",stand_phase,stand_origin,stand_requested_at,stand_segment_began,stand_duration,stand_plan_us,stand_gain_scale,stand_gain_delta_nm,stand_binding_joint";
        for(int i=0;i<12;++i)f<<",stand_ref_v_"<<i<<",stand_ref_a_"<<i;
    }
    void write(std::ostream& f)const{
        f<<','<<phase<<','<<origin<<','<<requested_at<<','<<segment_began<<','<<duration<<','<<planning_us<<','<<gain_scale<<','<<gain_delta_nm<<','<<binding_joint;
        for(int i=0;i<12;++i)f<<','<<v[i]<<','<<a[i];
    }
};
// Manual GetDown -> GetUp handoff. It owns a position trajectory to Stand;
// derivatives, PD velocity and per-joint gains all start at the sent command.
struct StandReversal {
    ruckig::Ruckig<12> planner{.005};
    ruckig::Trajectory<12> trajectory;
    LiePose q{},v{},a{},pd_v{},offset{},goal{},direction{},lower{},upper{};
    LiePose velocity{},acceleration{},jerk{},entry_kp{},entry_kd{};
    LieHandoffLimits bounds;
    LieSupport support;
    bool active=false,reversing=false,done=false;
    double began=0,segment_began=0,gain_began=0,last=0,duration=0,planning_us=0;
    const char* phase="idle";
    const char* segment="rising";
    void reset(){active=reversing=done=false;began=segment_began=last=duration=planning_us=0;phase="idle";support=LieSupport{};}

    void plan(double now,const LieSettings& s){
        ruckig::InputParameter<12> in;
        in.current_position=q;in.current_velocity=v;in.current_acceleration=a;
        in.target_position=goal;in.target_velocity.fill(0);in.target_acceleration.fill(0);
        in.max_velocity=velocity;in.max_acceleration=acceleration;in.max_jerk=jerk;
        if(reversing)for(size_t i=0;i<12;++i){
            in.max_velocity[i]*=s.handoff_join_speed_scale;
            in.max_acceleration[i]*=s.handoff_acceleration_scale;
            in.max_jerk[i]*=s.handoff_jerk_scale;
        }
        in.synchronization=ruckig::Synchronization::Time;
        in.duration_discretization=ruckig::DurationDiscretization::Discrete;
        if(!planner.validate_input<false>(in,false,true))throw std::runtime_error("Stand reversal invalid input");
        const auto start=std::chrono::steady_clock::now();
        if(planner.calculate(in,trajectory)<0)throw std::runtime_error("Stand reversal Ruckig failed");
        planning_us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-start).count();
        duration=trajectory.get_duration();segment_began=now;
        const auto extrema=trajectory.get_position_extrema();
        for(size_t i=0;i<12;++i)
            if(!std::isfinite(extrema[i].min)||!std::isfinite(extrema[i].max)||
               extrema[i].min<lower[i]-1e-9||extrema[i].max>upper[i]+1e-9)
                throw std::runtime_error("Stand reversal exceeds joint bounds joint="+std::to_string(i));
        if(!std::isfinite(duration)||now-began+duration>=s.total_timeout)
            throw std::runtime_error("Stand reversal exceeds deadline");
    }
    void start(double now,const LieSettings& s,const LiePose& position,const LiePose& ref_v,
               const LiePose& ref_a,const LiePose& pd_velocity,const LiePose& kp,const LiePose& kd,
               const LiePose& rest,const LiePose& stand,double rise_seconds,
               const LiePose& lo,const LiePose& hi,const LieHandoffLimits& upstream,
               const StandMotionLimits* limits=nullptr,double request_time=-1,const char* segment_name="rising"){
        reset();active=true;began=last=gain_began=now;
        if(request_time>=0)began=request_time;
        segment=segment_name;
        q=position;v=ref_v;a=ref_a;pd_v=pd_velocity;goal=stand;lower=lo;upper=hi;
        entry_kp=kp;entry_kd=kd;support.kp=kp;support.kd=kd;
        const auto nominal=LieHandoffLimits::quintic(rest,stand,rise_seconds);
        for(size_t i=0;i<12;++i){
            if(!std::isfinite(q[i])||!std::isfinite(v[i])||!std::isfinite(a[i])||!std::isfinite(pd_v[i])||
               !std::isfinite(kp[i])||!std::isfinite(kd[i])||kp[i]<0||kd[i]<0||
               !std::isfinite(upstream.velocity[i])||!std::isfinite(upstream.acceleration[i])||
               upstream.velocity[i]<0||upstream.acceleration[i]<0||
               std::abs(v[i])>upstream.velocity[i]+1e-8||std::abs(a[i])>upstream.acceleration[i]+1e-8||
               q[i]<lo[i]||q[i]>hi[i]||goal[i]<lo[i]||goal[i]>hi[i])
                throw std::runtime_error("Stand reversal invalid source joint="+std::to_string(i));
            velocity[i]=limits?limits->velocity[i]:std::max(s.velocity[i],nominal.velocity[i]);
            acceleration[i]=limits?limits->acceleration[i]:std::max(s.acceleration[i],nominal.acceleration[i]);
            jerk[i]=limits?limits->jerk[i]:s.jerk[i];
            direction[i]=goal[i]>q[i]?1:goal[i]<q[i]?-1:0;
            reversing|=v[i]*direction[i]<-.01||std::abs(v[i])>velocity[i]||std::abs(a[i])>acceleration[i];
            offset[i]=pd_v[i]-v[i];
        }
        for(size_t i=0;i<12;++i){
            const double js=jerk[i]*(reversing?s.handoff_jerk_scale:1);
            bounds.velocity[i]=std::max(velocity[i],std::abs(v[i])+a[i]*a[i]/(2*js))+1e-8;
            bounds.acceleration[i]=std::max(std::abs(a[i]),acceleration[i]*(reversing?s.handoff_acceleration_scale:1));
        }
        plan(now,s);phase=reversing?"reversing_up":segment;
    }
    void advance(double now,const LieSettings& s,const LiePose& measured,const LiePose& measured_v,
                 const LiePose& previous_kp,const LiePose& previous_kd,double kp_goal,double kd_goal){
        if(now-began>=s.total_timeout)throw std::runtime_error("Stand reversal timeout");
        const double dt=std::clamp(now-last,0.,.005);last=now;
        double elapsed=std::max(0.,now-segment_began);
        trajectory.at_time(std::min(elapsed,duration),q,v,a);
        for(size_t i=0;i<12;++i){
            if(!std::isfinite(measured[i])||!std::isfinite(measured_v[i])||
               std::abs(v[i])>bounds.velocity[i]+1e-8||std::abs(a[i])>bounds.acceleration[i]+1e-8)
                throw std::runtime_error("Stand reversal feedback/reference invalid");
        }
        if(reversing){
            bool joined=true;
            for(size_t i=0;i<12;++i)joined&=v[i]*direction[i]>=-1e-8&&
                std::abs(v[i])<=velocity[i]+1e-8&&std::abs(a[i])<=acceleration[i]+1e-8;
            if(joined){
                reversing=false;bounds.velocity=velocity;bounds.acceleration=acceleration;
                plan(now,s);elapsed=0;phase=segment;
            }
        }
        for(size_t i=0;i<12;++i)pd_v[i]=v[i]+offset[i];
        const double blend=LieSupport::smooth((now-gain_began)/.25);
        for(size_t i=0;i<12;++i){
            support.kp[i]=entry_kp[i]+blend*(kp_goal-entry_kp[i]);
            support.kd[i]=entry_kd[i]+blend*(kd_goal-entry_kd[i]);
        }
        support.limit(s.support_gains,q,pd_v,measured,measured_v,previous_kp,previous_kd,dt);
        bool gains_ready=true,offsets_ready=true;
        for(size_t i=0;i<12;++i){
            gains_ready&=std::abs(support.kp[i]-kp_goal)<1e-8&&std::abs(support.kd[i]-kd_goal)<1e-8&&std::abs(offset[i])<1e-8;
            offsets_ready&=std::abs(offset[i])<1e-8;
            const double budget=std::max(0.,s.support_gains.gain_torque_rate*dt-support.log.gain_delta_nm);
            const double change=std::min(std::abs(offset[i]),budget/std::max(.01,std::max(support.kd[i],previous_kd[i])));
            offset[i]-=std::copysign(change,offset[i]);
        }
        done=!reversing&&elapsed+1e-9>=duration&&(std::string(segment)=="preparing"?offsets_ready:gains_ready);
        if(done)phase="completed";
    }
};
} // namespace d2
