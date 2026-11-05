#pragma once
#include <ruckig/ruckig.hpp>
#include <array>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <stdexcept>
#include <string>
#include "d2/lie_support.hpp"
#include "d2/lie_estimator.hpp"
#include "d2/lie_result.hpp"

namespace d2 {
// Bounds of the upstream quintic reference, not new descent limits. Only a
// GetUp/ReturnStand handoff may supply these for the initial stop or reversal.
struct LieHandoffLimits {
    LiePose velocity{},acceleration{};
    static LieHandoffLimits quintic(const LiePose& from,const LiePose& to,double seconds){
        if(!std::isfinite(seconds)||seconds<=0)throw std::runtime_error("Invalid lie handoff duration");
        LieHandoffLimits out;
        for(size_t i=0;i<12;++i){const double d=std::abs(to[i]-from[i]);
            out.velocity[i]=1.875*d/seconds;
            out.acceleration[i]=(10/std::sqrt(3.))*d/(seconds*seconds);
        }
        return out;
    }
};
struct LieSettings {
    LieSupportSettings support_gains;
    LieV3Settings v3_settings;
    std::string mode="legacy";
    LiePose pose{.5,1.1,-2.6,-.5,1.1,-2.6,.5,1.1,-2.6,-.5,1.1,-2.6};
    LiePose velocity{.6,.8,.9,.6,.8,.9,.6,.8,.9,.6,.8,.9};
    LiePose acceleration{1.2,1.6,1.8,1.2,1.6,1.8,1.2,1.6,1.8,1.2,1.6,1.8};
    LiePose jerk{6,8,9,6,8,9,6,8,9,6,8,9};
    double stable_speed=.5,stable_gyro=.25,stable_tilt=.2617993877991494;
    double stable_seconds=.1,stable_timeout=2,total_timeout=12;
    double joint_error=.15,joint_speed=.5,settle_seconds=.2,settle_timeout=2,release_seconds=.8;
    double descent_recovery_timeout=2;
    std::string handoff_mode="stop_then_descend";
    double handoff_acceleration_scale=3,handoff_jerk_scale=6;
    double handoff_join_speed_scale=.2;
    bool allow_stand_reversal=false;
    bool direct_reverse()const{return handoff_mode=="direct_reverse";}
    bool simple() const {return mode=="adaptive_ruckig_simple";}
    bool v3() const {return mode=="adaptive_ruckig_v3"||simple();}
    bool requires_support_confidence() const {return v3()&&!simple()&&v3_settings.estimator;}
    bool adaptive() const {return mode=="adaptive_ruckig"||v3();}
    void validate() const {
        support_gains.validate();v3_settings.validate();
        if(handoff_mode!="stop_then_descend"&&!direct_reverse())throw std::runtime_error("Unknown lie handoff mode");
        if(direct_reverse()&&!simple())throw std::runtime_error("Direct reverse requires simple lie mode");
        if(allow_stand_reversal&&!direct_reverse())throw std::runtime_error("Stand reversal requires direct reverse handoff");
        if(!std::isfinite(handoff_acceleration_scale)||handoff_acceleration_scale<1||handoff_acceleration_scale>8||
           !std::isfinite(handoff_jerk_scale)||handoff_jerk_scale<1||handoff_jerk_scale>20||
           !std::isfinite(handoff_join_speed_scale)||handoff_join_speed_scale<=0||handoff_join_speed_scale>1)throw std::runtime_error("Invalid handoff limits");
        if(v3_settings.continuous.binned)for(double d:v3_settings.continuous.distances)
            if(d>v3_settings.brake_distance)throw std::runtime_error("Braking fallback smaller than calibrated cell");
        if(v3()&&!simple()&&v3_settings.monitor&&!v3_settings.estimator)throw std::runtime_error("v3 landing monitor requires estimator");
        if(mode!="legacy"&&!adaptive())throw std::runtime_error("Unknown lie_down mode");
        for(double x:pose)if(!std::isfinite(x))throw std::runtime_error("Non-finite lie pose");
        for(const auto& values:{velocity,acceleration,jerk})for(double x:values)
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid lie trajectory limit");
        for(double x:{stable_speed,stable_gyro,stable_tilt,stable_seconds,stable_timeout,total_timeout,
                       joint_error,descent_recovery_timeout,release_seconds})
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid lie duration/tolerance");
        if(!simple())for(double x:{joint_speed,settle_seconds,settle_timeout})
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid lie settling setting");
        if(stable_tilt>std::acos(-1.)/4||total_timeout>12||stable_timeout<stable_seconds||(!simple()&&settle_timeout<settle_seconds)||
           total_timeout<=stable_timeout+(simple()?descent_recovery_timeout:settle_timeout)+release_seconds)
            throw std::runtime_error("Inconsistent lie_down timeouts or tilt");
    }
};

struct LiePhaseLog {
    unsigned replans=0,source_mask=0;bool approached=false;int trigger_leg=-1;
    double trigger_distance=0,waiting_spent=0,release_elapsed=0;const char* hold_reason="none";
    std::array<double,4> command{},measured{};
    double speed_scale=1;unsigned soft_replans=0,stops=0;int brake_cell=-1;
    // Bit mask: 1 joint error, 2 joint speed, 4 stability history,
    // 8 estimate confidence, 16 near-ground geometry, 32 vertical speed.
    unsigned landing_blockers=0;
    LieResult result=LieResult::idle;
    static void header(std::ostream&f){f<<",lie_replans,lie_approached,lie_trigger_leg,lie_trigger_distance,lie_wait_spent,lie_release_elapsed,lie_source_mask,lie_hold_reason";for(int l=0;l<4;++l)f<<",lie_pose_cmd_"<<l<<",lie_pose_meas_"<<l;f<<",lie_speed_scale,lie_soft_replans,lie_stops,lie_brake_cell,lie_landing_blockers,lie_result";}
    void write(std::ostream&f)const{f<<','<<replans<<','<<approached<<','<<trigger_leg<<','<<trigger_distance<<','<<waiting_spent<<','<<release_elapsed<<','<<source_mask<<','<<hold_reason;for(int l=0;l<4;++l)f<<','<<command[l]<<','<<measured[l];f<<','<<speed_scale<<','<<soft_replans<<','<<stops<<','<<brake_cell<<','<<landing_blockers<<','<<lie_result_name(result);}
};

// Control-thread owned, fixed-size, local-only Ruckig position trajectory.
// Measured state gates entry/settling; commanded state preserves load-bearing PD error.
struct LieTrajectory {
    ruckig::Ruckig<12> planner{.005};
    ruckig::Trajectory<12> trajectory;
    LiePose q{},v{},a{},entry_kp{},entry_kd{};
    LieSupport support;
    LieApproach approach;LiePose applied_kp{},applied_kd{};
    bool requested=false,planned=false,completed=false;
    bool completion_pending=false;
    LieResult result=LieResult::idle;
    std::string result_reason;
    void terminate(LieResult reason,const std::string& detail){
        if(result!=LieResult::running)return;
        result=reason;result_reason=detail;completed=completion_pending=false;
    }
    void acknowledge_output(const LiePose& kp,const LiePose& kd,double passive_kd){
        if(result!=LieResult::running)return;
        if(completion_pending){
            for(size_t i=0;i<12;++i)if(kp[i]>1e-6||std::abs(kd[i]-passive_kd)>1e-6)return;
            completed=true;phase="completed";
        }
        if(completed)result=LieResult::completed;
    }
    double requested_at=0,stable_since=-1,zero_since=-1,began=0,duration=0;
    double settled_since=-1,release_at=-1,planning_us=0;
    const char* phase="idle";
    LieEstimate estimate;
    LiePose lower{},upper{},pd_offset{};
    LiePose interrupt_velocity_bound{},interrupt_acceleration_bound{};
    bool bounded_handoff=false;
    bool reversing=false;
    LiePose reverse_direction{};
    double recent_since=-1,segment_began=0,last_step=0,waiting_spent=0,release_elapsed=0,hold_since=-1;
    bool approached=false,holding=false,interrupted=false,recovering=false,probe=false;
    unsigned source_mask=0,replans=0;
    double trigger_distance=0;int trigger_leg=-1;
    std::array<double,4> leg_command{},leg_measured{},leg_peak{};
    double retreat_since=-1;const char* hold_reason="none";
    unsigned landing_blockers=0;
    std::string landing_diagnostic()const{
        std::string text=" pending=";
        const char* names[]{"joint_error","joint_speed","stable_history","estimate_confidence","near_ground","vertical_speed"};
        for(unsigned i=0;i<6;++i)if(landing_blockers&(1U<<i)){if(text.back()!='=')text+='|';text+=names[i];}
        if(!landing_blockers)text+="settle_duration_or_restore";
        return text+" body_gap_m="+std::to_string(estimate.body_clearance)+" vz_m_s="+std::to_string(estimate.velocity);
    }
    void observe_stability(double now,const LieSettings&s,bool stable){
        if(!stable)recent_since=-1;else if(recent_since<0)recent_since=now;
        (void)s;
    }
    void intent(double now,unsigned source){if(!locked()&&!completed)request(now);source_mask|=source;}
    bool stable_recent(double now,const LieSettings&s)const{return recent_since>=0&&now-recent_since+1e-9>=s.stable_seconds;}
    void replan(double now,const LieSettings&s,bool stop,double scale=1){
        ruckig::InputParameter<12> in;
        in.current_position=q;in.current_velocity=v;in.current_acceleration=a;
        in.target_position=s.pose;in.target_velocity.fill(0);in.target_acceleration.fill(0);
        in.max_velocity=s.velocity;in.max_acceleration=s.acceleration;in.max_jerk=s.jerk;
        for(size_t i=0;i<12;++i){
            const bool entry_bound=bounded_handoff&&(reversing||(stop&&interrupted));
            const double vl=entry_bound?interrupt_velocity_bound[i]:s.velocity[i];
            const double al=entry_bound?interrupt_acceleration_bound[i]:s.acceleration[i];
            if(!std::isfinite(q[i])||!std::isfinite(v[i])||!std::isfinite(a[i])||std::abs(v[i])>vl+1e-8||std::abs(a[i])>al+1e-8)
                throw std::runtime_error("v3 reference limit joint="+std::to_string(i)+" v="+std::to_string(v[i])+" vmax="+std::to_string(vl)+" a="+std::to_string(a[i])+" amax="+std::to_string(al));
        }
        for(auto& x:in.max_velocity)x*=reversing?std::min(scale,s.handoff_join_speed_scale):scale;
        if(reversing){for(auto&x:in.max_acceleration)x*=s.handoff_acceleration_scale;for(auto&x:in.max_jerk)x*=s.handoff_jerk_scale;}
        if(stop)in.control_interface=ruckig::ControlInterface::Velocity;
        in.synchronization=ruckig::Synchronization::Time;
        in.duration_discretization=ruckig::DurationDiscretization::Discrete;
        if(!planner.validate_input<false>(in,false,true))throw std::runtime_error("v3 invalid replan input");
        const auto clock=std::chrono::steady_clock::now();
        const auto result=planner.calculate(in,trajectory);
        planning_us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-clock).count();
        if(result<0)throw std::runtime_error("v3 Ruckig replan failed");
        duration=trajectory.get_duration();segment_began=now;++replans;
        auto profiles=trajectory.get_profiles();
        for(size_t i=0;i<12;++i){
            // The 0.15.3 velocity interface does not set pf. Its extrema
            // helper nevertheless includes pf; use the integrated endpoint
            // on this COPY so a fresh/stale position goal cannot pollute it.
            auto profile=profiles[0][i];if(stop)profile.pf=profile.p.back();
            auto ext=profile.get_position_extrema();
            // Include a possible zero-velocity point in constant-a phases.
            for(size_t k=0;k<7;++k)if(profile.j[k]==0&&profile.a[k]!=0){
                const double t=-profile.v[k]/profile.a[k];
                if(t>0&&t<profile.t[k]){const double p=profile.p[k]+t*profile.v[k]+.5*t*t*profile.a[k];ext.min=std::min(ext.min,p);ext.max=std::max(ext.max,p);}
            }
            if(!std::isfinite(ext.min)||!std::isfinite(ext.max)||ext.min<lower[i]-1e-9||ext.max>upper[i]+1e-9)throw std::runtime_error("v3 braking/approach exceeds joint bounds joint="+std::to_string(i)+" min="+std::to_string(ext.min)+" max="+std::to_string(ext.max));
        }
        if(s.v3_settings.continuous.continuous&&!stop){
            // Let the requested speed transition reach its cruise state and
            // the command delay expire before lowering it again. This follows
            // the actual Ruckig phases, not a fixed 300 ms transition timer.
            double transition=0;
            for(const auto&p:profiles[0])transition=std::max(transition,p.brake.duration+p.t_sum[2]);
            approach.recovery_until=now+transition+s.v3_settings.latency;
        }
        if(!std::isfinite(duration)||now-requested_at+duration+s.release_seconds>=s.total_timeout)throw std::runtime_error("v3 replan exceeds remaining deadline");
    }
    double advance_v3(double now,const LieSettings&s,const LiePose&measured,const LiePose&measured_v){
        check_timeout(now,s);const double dt=std::clamp(now-last_step,0.,.005);last_step=now;
        const double elapsed=std::max(0.,now-segment_began);
        trajectory.at_time(std::min(elapsed,duration),q,v,a);
        if((interrupted||reversing)&&bounded_handoff)for(size_t i=0;i<12;++i){
            if(!std::isfinite(v[i])||!std::isfinite(a[i])||std::abs(v[i])>interrupt_velocity_bound[i]+1e-8||std::abs(a[i])>interrupt_acceleration_bound[i]+1e-8)
                throw std::runtime_error("v3 handoff braking exceeded bounded entry joint="+std::to_string(i));
        }
        const auto& cfg=s.v3_settings;
        if(!estimate.valid&&cfg.estimator)throw std::runtime_error("v3 invalid IMU/encoder feedback");
        // Simple descent uses measured stability and bounded joint trajectories.
        // A drifting height estimate must neither block it nor supply geometry.
        const bool use_geometry=!s.simple()||estimate.confident;
        // This branch is entered only after a goal-position trajectory ends.
        // During release, estimator confidence/geometry/stability cannot gate it.
        if(s.simple()&&release_at>=0){
            q=s.pose;v.fill(0);a.fill(0);pd_offset.fill(0);phase="unloading";
            release_elapsed+=dt;return LieSupport::smooth(release_elapsed/s.release_seconds);
        }
        bool retreat=false,closing_risk=false,near=false;double closing=0;
        for(int l=0;l<4;++l){
            leg_command[l]=LieSupport::project_leg(l,q,support.command_start,s.pose);
            leg_measured[l]=LieSupport::project_leg(l,measured,support.measured_start,s.pose);
            leg_peak[l]=std::max(leg_peak[l],leg_measured[l]);
            retreat|=leg_peak[l]-leg_measured[l]>.05;
            const bool close=use_geometry&&estimate.clearance[l]<cfg.margin+3*estimate.sigma+estimate.closing[l]*cfg.latency;
            const bool soft_close=use_geometry&&estimate.clearance[l]<cfg.margin+3*estimate.sigma+estimate.closing[l]*cfg.latency+cfg.continuous.soft_margin;
            near|=soft_close;if(soft_close)closing=std::max(closing,estimate.closing[l]);
            closing_risk|=estimate.closing[l]>(cfg.continuous.continuous?cfg.continuous.hard_speed:cfg.landing_speed)&&close;
        }
        if(!retreat)retreat_since=-1;else if(retreat_since<0)retreat_since=now;
        landing_blockers=0;
        for(size_t i=0;i<12;++i){
            if(!std::isfinite(measured[i])||std::abs(measured[i]-s.pose[i])>s.joint_error)landing_blockers|=1;
            if(!std::isfinite(measured_v[i])||std::abs(measured_v[i])>s.joint_speed)landing_blockers|=2;
        }
        if(!stable_recent(now,s))landing_blockers|=4;
        if(cfg.monitor){
            if(!estimate.confident)landing_blockers|=8;
            if(!estimate.near_ground)landing_blockers|=16;
            if(!std::isfinite(estimate.velocity)||std::abs(estimate.velocity)>cfg.landing_speed)landing_blockers|=32;
        }
        const bool settled=landing_blockers==0;
        if(reversing){
            // This is already a position trajectory to the lie goal, not a
            // stop waypoint. Switch to ordinary descent limits as soon as
            // all reversing references fit them, without a stability wait.
            bool joined=true;
            for(size_t i=0;i<12;++i)joined=joined&&v[i]*reverse_direction[i]>=-1e-8&&
                std::abs(v[i])<=s.velocity[i]+1e-8&&std::abs(a[i])<=s.acceleration[i]+1e-8;
            if((s.requires_support_confidence()&&!estimate.confident)||(cfg.approach&&closing_risk)){
                hold_reason=closing_risk?"reversal_closing_risk":"uncertain_support";
                ++approach.stops;holding=interrupted=true;replan(now,s,true);
                reversing=false;phase="support_braking";return 0;
            }
            if(joined){
                reversing=bounded_handoff=false;leg_peak=leg_measured;retreat_since=-1;
                replan(now,s,false,approach.scale);phase="approaching";
            }else phase="reversing";
            return 0;
        }
        if(holding||interrupted){
            phase=probe?"brake_probe":interrupted?"interrupt_braking":"support_hold";
            if(elapsed+1e-9>=duration){
                waiting_spent+=dt;
                if(!probe&&stable_recent(now,s)&&(!cfg.estimator||
                   (s.simple()?!closing_risk:(estimate.confident&&std::abs(estimate.velocity)<=cfg.landing_speed&&!closing_risk)))){
                    leg_peak=leg_measured;retreat_since=-1;
                    holding=interrupted=bounded_handoff=false;approached=true;approach.scale=std::min(approach.scale,cfg.speed_scale);replan(now,s,false,cfg.continuous.continuous?approach.scale:cfg.speed_scale);phase="approaching";
                }
            }
            if(waiting_spent+1e-9>=(s.simple()?s.descent_recovery_timeout:s.settle_timeout))throw std::runtime_error(probe?"v3 brake probe complete":"v3 support recovery timeout");
            return 0;
        }
        if(elapsed+1e-9<duration){
            bool risk=false;
            if(cfg.probe_progress>=0&&LieSupport::project(q,support.command_start,s.pose)>=cfg.probe_progress){probe=true;risk=true;hold_reason="calibration_probe";}
            if(s.requires_support_confidence()&&!estimate.confident){risk=true;hold_reason="uncertain_support";}
            if(cfg.approach&&cfg.probe_progress<0){
                if(approached&&closing_risk){risk=true;hold_reason="closing_risk_increased";}
                if(retreat_since>=0&&now-retreat_since>=.025){risk=true;hold_reason="measured_pose_retreat";}
            }
            if(risk){++approach.stops;holding=true;hold_since=now;replan(now,s,true);phase=probe?"brake_probe":"support_braking";return 0;}
            if(cfg.approach&&use_geometry&&!approached){
                const double kp=*std::min_element(applied_kp.begin(),applied_kp.end()),kd=*std::min_element(applied_kd.begin(),applied_kd.end());
                const double speed=*std::max_element(estimate.closing.begin(),estimate.closing.end());
                const double braking=cfg.continuous.distance(cfg.brake_distance,estimate.height,estimate.sigma,speed,kp,kd,estimate.confident,approach.brake_cell);
                for(int l=0;l<4;++l){const double distance=cfg.margin+3*estimate.sigma+estimate.closing[l]*cfg.latency+braking;
                    if(estimate.clearance[l]<=distance){trigger_leg=l;trigger_distance=distance;approached=true;approach.scale=std::min(approach.scale,cfg.speed_scale);replan(now,s,false,approach.scale);break;}}
            }
            if(use_geometry&&cfg.continuous.continuous&&approached&&approach.soften(now,cfg.continuous,closing,near))replan(now,s,false,approach.scale);
            phase=approached?"approaching":"descending";return 0;
        }
        q=s.pose;v.fill(0);a.fill(0);
        if(s.simple()){
            // holding/interrupted above consumes velocity-control brake segments.
            // Reaching here means at_time() has sampled the lie-position endpoint.
            release_at=now;release_elapsed=0;pd_offset.fill(0);landing_blockers=0;phase="unloading";
            return 0;
        }
        if(release_at<0||recovering){
            phase=recovering?"support_restore":"settling";waiting_spent+=dt;
            if(!settled)settled_since=-1;else if(settled_since<0)settled_since=now;
            bool restored=true;
            if(recovering)for(size_t i=0;i<12;++i)restored&=std::abs(support.kp[i]-support.release_kp[i])<1e-6&&std::abs(support.kd[i]-support.release_kd[i])<1e-6;
            if(settled_since>=0&&now-settled_since+1e-9>=s.settle_seconds&&restored){
                if(release_at<0)release_at=now;recovering=false;release_elapsed=0;phase="unloading";
            }
            if(waiting_spent+1e-9>=s.settle_timeout)throw std::runtime_error("v3 landing/recovery wait timeout:"+landing_diagnostic());
            return 0;
        }
        if(!settled){recovering=true;settled_since=-1;release_elapsed=0;phase="support_restore";return 0;}
        phase="unloading";release_elapsed+=dt;
        return LieSupport::smooth(release_elapsed/s.release_seconds);
    }
    LiePhaseLog phase_log()const{return {replans,source_mask,approached,trigger_leg,trigger_distance,waiting_spent,release_elapsed,hold_reason,leg_command,leg_measured,approach.scale,approach.soft_replans,approach.stops,approach.brake_cell,landing_blockers,result};}
    void v3_header(std::ostream&f)const{LieEstimate::header(f);LiePhaseLog::header(f);}
    void v3_write(std::ostream&f)const{estimate.write(f);phase_log().write(f);}

    void reset(bool keep_result=false){if(!keep_result){result=LieResult::idle;result_reason.clear();}completion_pending=false;requested=planned=completed=false;stable_since=zero_since=settled_since=release_at=-1;requested_at=began=duration=planning_us=0;phase="idle";support=LieSupport{};approach=LieApproach{};
        approached=holding=interrupted=recovering=probe=bounded_handoff=reversing=false;waiting_spent=release_elapsed=0;source_mask=replans=landing_blockers=0;pd_offset.fill(0);reverse_direction.fill(0);hold_since=retreat_since=-1;trigger_leg=-1;trigger_distance=0;hold_reason="none";leg_command.fill(0);leg_measured.fill(0);leg_peak.fill(0);}
    void request(double now){if(locked()||completed)return;reset();result=LieResult::running;requested=true;requested_at=now;phase="braking";source_mask=1;}
    bool locked() const {return requested&&!completed;}
    void check_timeout(double now,const LieSettings& s) const {
        if(locked()&&now-requested_at+1e-9>=s.total_timeout)
            throw std::runtime_error("Adaptive lie overall timeout");
    }
    bool ready(double now,const LieSettings& s,const LiePose& dq,bool command_zero,
               bool has_imu,double gyro,double tilt) {
        if(!locked()||planned)return false;
        check_timeout(now,s);
        if(s.v3()&&command_zero&&stable_recent(now,s)&&(!s.requires_support_confidence()||estimate.confident))return true;
        if(!command_zero){phase="braking";stable_since=zero_since=-1;return false;}
        if(zero_since<0)zero_since=now;
        phase="stabilizing";
        bool stable=!has_imu||(std::isfinite(gyro)&&std::isfinite(tilt)&&gyro<=s.stable_gyro&&tilt<=s.stable_tilt);
        for(double x:dq)stable=stable&&std::isfinite(x)&&std::abs(x)<=s.stable_speed;
        if(!stable)stable_since=-1;
        else if(stable_since<0)stable_since=now;
        if(stable_since>=0&&now-stable_since+1e-9>=s.stable_seconds&&(!s.requires_support_confidence()||estimate.confident))return true;
        if(now-zero_since+1e-9>=s.stable_timeout)throw std::runtime_error("Adaptive lie stabilization timeout");
        return false;
    }
    void start(double now,const LieSettings& s,const LiePose& position,const LiePose& velocity,
               const LiePose& kp,const LiePose& kd,const LiePose& lower,const LiePose& upper,
               const LiePose* measured=nullptr,const LiePose* reference_v=nullptr,const LiePose* reference_a=nullptr,
               const LieHandoffLimits* handoff=nullptr) {
        if(!requested)request(now);
        if(s.support_gains.adaptive()&&!measured)throw std::runtime_error("Adaptive support requires measured entry pose");
        if(s.v3()){
            this->lower=lower;this->upper=upper;q=position;v=reference_v?*reference_v:velocity;a=reference_a?*reference_a:LiePose{};
            entry_kp=applied_kp=kp;entry_kd=applied_kd=kd;began=last_step=now;planned=true;interrupted=reference_v!=nullptr;
            for(size_t i=0;i<12;++i){
                if(!std::isfinite(kp[i])||kp[i]<0||(kp[i]==0&&!(s.allow_stand_reversal&&handoff))||!std::isfinite(kd[i])||kd[i]<0||position[i]<lower[i]||position[i]>upper[i]||s.pose[i]<lower[i]||s.pose[i]>upper[i])throw std::runtime_error("v3 invalid bounded entry/goal");
                pd_offset[i]=velocity[i]-v[i];
            }
            bounded_handoff=s.simple()&&interrupted&&handoff;
            if(s.direct_reverse()&&interrupted&&!handoff)throw std::runtime_error("Direct reversal requires upstream bounds");
            if(bounded_handoff&&s.direct_reverse())for(size_t i=0;i<12;++i){
                reverse_direction[i]=s.pose[i]>q[i]?1:s.pose[i]<q[i]?-1:0;
                reversing|=v[i]*reverse_direction[i]<-.01||std::abs(v[i])>s.velocity[i]||std::abs(a[i])>s.acceleration[i];
            }
            if(bounded_handoff)for(size_t i=0;i<12;++i){
                const double sv=handoff->velocity[i],sa=handoff->acceleration[i];
                if(!std::isfinite(sv)||!std::isfinite(sa)||sv<0||sa<0||!std::isfinite(v[i])||!std::isfinite(a[i])||
                    std::abs(v[i])>sv+1e-8||std::abs(a[i])>sa+1e-8)
                    throw std::runtime_error("v3 invalid upstream handoff reference joint="+std::to_string(i));
                // Existing positive acceleration cannot disappear instantly.
                // Reserve only its jerk-limited overshoot. Direct reversal is
                // already a position trajectory, with a low downward speed;
                // revoke its larger a/j allowance when joining normal descent.
                const double js=s.jerk[i]*(reversing?s.handoff_jerk_scale:1);
                interrupt_velocity_bound[i]=std::max(reversing?s.velocity[i]:0.,std::abs(v[i])+a[i]*a[i]/(2*js))+1e-8;
                interrupt_acceleration_bound[i]=std::max(std::abs(a[i]),s.acceleration[i]*(reversing?s.handoff_acceleration_scale:1));
            }
            support.start(now,s.support_gains,position,measured?*measured:position,s.pose,kp,kd,s.joint_error);
            support.release_limited=true;support.one_way_release=s.simple();
            if(s.v3_settings.continuous.continuous&&estimate.confident&&
               LieApproachSettings::support_class(*std::min_element(kp.begin(),kp.end()),*std::min_element(kd.begin(),kd.end()))==0&&
               *std::min_element(estimate.clearance.begin(),estimate.clearance.end())<s.v3_settings.continuous.low_entry_gap)
                approach.scale=std::min(approach.scale,s.v3_settings.continuous.low_entry_scale);
            if(bounded_handoff&&s.direct_reverse()){
                interrupted=false;approached=true;approach.scale=std::min(approach.scale,s.v3_settings.speed_scale);
                if(!reversing)bounded_handoff=false;
                replan(now,s,false,approach.scale);phase=reversing?"reversing":"approaching";
            }else {replan(now,s,interrupted,approach.scale);phase=interrupted?"interrupt_braking":"descending";}
            return;
        }
        ruckig::InputParameter<12> in;
        in.current_position=position;in.current_velocity=velocity;in.current_acceleration.fill(0);
        in.target_position=s.pose;in.target_velocity.fill(0);in.target_acceleration.fill(0);
        in.max_velocity=s.velocity;in.max_acceleration=s.acceleration;in.max_jerk=s.jerk;
        in.synchronization=ruckig::Synchronization::Phase;
        in.duration_discretization=ruckig::DurationDiscretization::Discrete;
        for(size_t i=0;i<12;++i)
            if(!std::isfinite(kp[i])||!std::isfinite(kd[i])||kp[i]<=0||kd[i]<0||
               position[i]<lower[i]||position[i]>upper[i]||s.pose[i]<lower[i]||s.pose[i]>upper[i])
                throw std::runtime_error("Adaptive lie invalid bounded entry/goal/gains");
        if(!planner.validate_input<false>(in,true,true))throw std::runtime_error("Adaptive lie invalid Ruckig input");
        const auto clock=std::chrono::steady_clock::now();
        const auto result=planner.calculate(in,trajectory);
        planning_us=std::chrono::duration<double,std::micro>(std::chrono::steady_clock::now()-clock).count();
        if(result<0)throw std::runtime_error("Adaptive lie Ruckig error "+std::to_string(int(result)));
        duration=trajectory.get_duration();
        if(!std::isfinite(duration)||now-requested_at+duration+s.settle_timeout+s.release_seconds>=s.total_timeout)
            throw std::runtime_error("Adaptive lie trajectory exceeds remaining time budget");
        const auto extrema=trajectory.get_position_extrema();
        for(size_t i=0;i<12;++i)
            if(extrema[i].min<lower[i]-1e-9||extrema[i].max>upper[i]+1e-9)
                throw std::runtime_error("Adaptive lie trajectory exceeds joint limits");
        q=position;v=velocity;a.fill(0);entry_kp=kp;entry_kd=kd;
        support.start(now,s.support_gains,position,measured?*measured:position,s.pose,kp,kd,s.joint_error);
        planned=true;began=now;phase="descending";
    }
    double advance(double now,const LieSettings& s,const LiePose& measured,const LiePose& measured_v) {
        if(s.v3())return advance_v3(now,s,measured,measured_v);
        check_timeout(now,s);
        const double elapsed=std::max(0.,now-began);
        trajectory.at_time(std::min(elapsed,duration),q,v,a);
        if(elapsed+1e-9<duration)return 0;
        q=s.pose;v.fill(0);a.fill(0);
        if(release_at<0) {
            phase="settling";bool settled=true;
            for(size_t i=0;i<12;++i)settled=settled&&std::isfinite(measured[i])&&std::isfinite(measured_v[i])&&
                std::abs(measured[i]-s.pose[i])<=s.joint_error&&std::abs(measured_v[i])<=s.joint_speed;
            if(!settled)settled_since=-1;
            else if(settled_since<0)settled_since=now;
            if(settled_since>=0&&now-settled_since+1e-9>=s.settle_seconds)release_at=now;
            else if(elapsed-duration+1e-9>=s.settle_timeout)throw std::runtime_error("Adaptive lie joint settling timeout");
        }
        if(release_at<0)return 0;
        phase="unloading";
        const double x=std::clamp((now-release_at)/s.release_seconds,0.,1.);
        if(now-release_at+1e-9>=s.release_seconds){completed=true;phase="completed";}
        return std::clamp(x*x*x*(10+x*(-15+6*x)),0.,1.);
    }
};
} // namespace d2
