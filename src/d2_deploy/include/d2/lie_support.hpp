#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <ostream>
#include <stdexcept>
#include <string>

namespace d2 {
using LiePose=std::array<double,12>;

struct LieSupportSettings {
    std::string mode="entry_hold";
    LiePose kp_target{40,40,40,40,40,40,40,40,40,40,40,40};
    LiePose kd_target{3,3,3,3,3,3,3,3,3,3,3,3};
    double kp_begin=.02,kp_end=.25,kd_end=.025;
    double kp_rate=60,kd_rate=12,gain_torque_rate=50;
    bool per_leg()const{return mode=="per_leg_adaptive";}
    bool adaptive() const {return mode=="pose_adaptive"||per_leg();}
    void validate() const {
        if(mode!="entry_hold"&&!adaptive())throw std::runtime_error("Unknown lie support_gains mode");
        for(const auto& values:{kp_target,kd_target})for(double x:values)
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid lie support gain");
        for(double x:{kp_begin,kp_end,kd_end,kp_rate,kd_rate,gain_torque_rate})
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid lie support setting");
        if(kp_begin>=kp_end||kp_end>1||kd_end>1)
            throw std::runtime_error("Invalid lie support progress window");
    }
};

struct LieSupportLog {
    const char* reason="idle";
    double command_progress=0,measured_progress=0,progress=0,scale=1,gain_delta_nm=0;
    LiePose desired_kp{},desired_kd{};
    std::array<double,4> leg_command{},leg_measured{},leg_progress{};int binding_joint=-1;
    static void header(std::ostream& out) {
        out<<",lie_binding_joint";for(int l=0;l<4;++l)out<<",lie_leg_cmd_"<<l<<",lie_leg_meas_"<<l<<",lie_leg_progress_"<<l;
        out<<",lie_support_reason,lie_command_progress,lie_measured_progress,lie_support_progress,lie_gain_scale,lie_gain_delta_nm";
        for(size_t i=0;i<12;++i)out<<",lie_desired_kp_"<<i<<",lie_desired_kd_"<<i;
    }
    void write(std::ostream& out) const {
        out<<','<<binding_joint;for(int l=0;l<4;++l)out<<','<<leg_command[l]<<','<<leg_measured[l]<<','<<leg_progress[l];
        out<<','<<reason<<','<<command_progress<<','<<measured_progress<<','<<progress<<','<<scale<<','<<gain_delta_nm;
        for(size_t i=0;i<12;++i)out<<','<<desired_kp[i]<<','<<desired_kd[i];
    }
};

// Joint-pose progress is a scheduling proxy, not a ground/contact measurement.
// The caller supplies the previous bounded gains: saturation never accumulates
// hidden gain increments that could be released on the next control sample.
struct LieSupport {
    LiePose command_start{},measured_start{},goal{},entry_kp{},entry_kd{};
    LiePose kp{},kd{},release_kp{},release_kd{};
    LieSupportLog log;
    double last=0;
    bool active=false,release_latched=false,release_limited=false,one_way_release=false;
    std::array<double,4> established_p{},established_d{};
    static double smooth(double x) {
        x=std::clamp(x,0.,1.);return std::clamp(x*x*x*(10+x*(-15+6*x)),0.,1.);
    }
    static double project(const LiePose& q,const LiePose& start,const LiePose& end) {
        double numerator=0,denominator=0;
        for(size_t i=0;i<12;++i)if(i%3) {
            const double delta=end[i]-start[i];
            numerator+=(q[i]-start[i])*delta;denominator+=delta*delta;
        }
        return denominator>1e-6?std::clamp(numerator/denominator,0.,1.):1.;
    }
    static double project_leg(int leg,const LiePose& q,const LiePose& start,const LiePose& end){
        double n=0,d=0;for(int j=1;j<3;++j){int i=3*leg+j;double x=end[i]-start[i];n+=(q[i]-start[i])*x;d+=x*x;}
        return d>1e-6?std::clamp(n/d,0.,1.):1.;
    }
    void start(double now,const LieSupportSettings& s,const LiePose& commanded,
               const LiePose& measured,const LiePose& end,const LiePose& p,
               const LiePose& d,double goal_error) {
        *this=LieSupport{};last=now;command_start=commanded;measured_start=measured;
        goal=end;entry_kp=kp=p;entry_kd=kd=d;log.desired_kp=p;log.desired_kd=d;
        bool high=true,near=true;
        for(size_t i=0;i<12;++i) {
            if(!std::isfinite(measured[i]))throw std::runtime_error("Non-finite lie support entry feedback");
            high=high&&p[i]>=40&&d[i]>=1.5;
            near=near&&std::abs(commanded[i]-end[i])<=goal_error&&std::abs(measured[i]-end[i])<=goal_error;
        }
        active=s.adaptive()&&!high&&!near;
        log.reason=!s.adaptive()?"entry_hold":high?"high_support":near?"near_goal":"pose_adaptive";
    }
    void limit(const LieSupportSettings&s,const LiePose&q,const LiePose&v,const LiePose&m,const LiePose&mv,const LiePose&pk,const LiePose&dk,double dt){
        double scale=1;LiePose budget{};
        for(size_t i=0;i<12;++i){double dp=kp[i]-pk[i],dd=kd[i]-dk[i],old=scale;
            budget[i]=std::abs((q[i]-m[i])*dp)+std::abs((v[i]-mv[i])*dd);
            if(budget[i]>0)scale=std::min(scale,s.gain_torque_rate*dt/budget[i]);
            if(dp!=0)scale=std::min(scale,s.kp_rate*dt/std::abs(dp));if(dd!=0)scale=std::min(scale,s.kd_rate*dt/std::abs(dd));
            if(scale<old)log.binding_joint=int(i);
        }
        log.scale=scale;log.gain_delta_nm=0;
        for(size_t i=0;i<12;++i){kp[i]=pk[i]+scale*(kp[i]-pk[i]);kd[i]=dk[i]+scale*(kd[i]-dk[i]);log.gain_delta_nm=std::max(log.gain_delta_nm,scale*budget[i]);}
    }
    void update(double now,const LieSupportSettings& s,const LiePose& q,const LiePose& v,
                const LiePose& measured,const LiePose& measured_v,const LiePose& previous_kp,
                const LiePose& previous_kd,bool unloading,double release,double passive_kd) {
        // A late cycle cannot spend more than one 200 Hz cycle's gain budget.
        const double dt=std::clamp(now-last,0.,.005);last=now;
        log.scale=1;log.gain_delta_nm=0;log.binding_joint=-1;
        for(size_t i=0;i<12;++i)
            if(!std::isfinite(measured[i])||!std::isfinite(measured_v[i]))
                throw std::runtime_error("Non-finite lie support feedback");
        if(unloading) {
            if(!release_latched) {
                // entry_hold is an exact rollback of the original gain path.
                release_kp=(s.adaptive()||release_limited)?previous_kp:entry_kp;
                release_kd=(s.adaptive()||release_limited)?previous_kd:entry_kd;
                release_latched=true;
            }
            log.reason="unloading";
            for(size_t i=0;i<12;++i) {
                kp[i]=(1-release)*release_kp[i];kd[i]=(1-release)*release_kd[i]+release*passive_kd;
                if(one_way_release){
                    // Motor envelope clipping must not lead to an upward Kp
                    // correction on the next cycle when the envelope widens.
                    kp[i]=std::min(kp[i],previous_kp[i]);
                    kd[i]=std::clamp(kd[i],std::min(previous_kd[i],passive_kd),std::max(previous_kd[i],passive_kd));
                }
            }
            log.desired_kp=kp;log.desired_kd=kd;
            if(release_limited)limit(s,q,v,measured,measured_v,previous_kp,previous_kd,dt);
            return;
        }
        if(!active){kp=entry_kp;kd=entry_kd;if(release_limited)limit(s,q,v,measured,measured_v,previous_kp,previous_kd,dt);return;}
        log.command_progress=project(q,command_start,goal);
        log.measured_progress=project(measured,measured_start,goal);
        log.progress=std::max(log.progress,std::min(log.command_progress,log.measured_progress));
        const double p=smooth((log.progress-s.kp_begin)/(s.kp_end-s.kp_begin));
        const double d=smooth(log.progress/s.kd_end);
        if(s.per_leg())for(int l=0;l<4;++l){
            auto projection=[&](const LiePose& pose,const LiePose& start){double n=0,dn=0;for(int j=1;j<3;++j){int i=3*l+j;double x=goal[i]-start[i];n+=(pose[i]-start[i])*x;dn+=x*x;}return dn>1e-6?std::clamp(n/dn,0.,1.):1.;};
            log.leg_command[l]=projection(q,command_start);log.leg_measured[l]=projection(measured,measured_start);
            double desired=std::min(log.leg_command[l],log.leg_measured[l]);
            log.leg_progress[l]+=dt/(.03+dt)*(desired-log.leg_progress[l]);
            established_p[l]=std::max(established_p[l],smooth((log.leg_progress[l]-s.kp_begin)/(s.kp_end-s.kp_begin)));
            established_d[l]=std::max(established_d[l],smooth(log.leg_progress[l]/s.kd_end));
        }
        LiePose dp{},dd{},budget{};
        for(size_t i=0;i<12;++i) {
            log.desired_kp[i]=entry_kp[i]+(s.per_leg()?established_p[i/3]:p)*(std::max(entry_kp[i],s.kp_target[i])-entry_kp[i]);
            log.desired_kd[i]=entry_kd[i]+(s.per_leg()?established_d[i/3]:d)*(std::max(entry_kd[i],s.kd_target[i])-entry_kd[i]);
            dp[i]=log.desired_kp[i]-previous_kp[i];dd[i]=log.desired_kd[i]-previous_kd[i];
            budget[i]=std::abs((q[i]-measured[i])*dp[i])+std::abs((v[i]-measured_v[i])*dd[i]);
            const double old_scale=log.scale;
            if(budget[i]>0)log.scale=std::min(log.scale,s.gain_torque_rate*dt/budget[i]);
            if(std::abs(dp[i])>0)log.scale=std::min(log.scale,s.kp_rate*dt/std::abs(dp[i]));
            if(std::abs(dd[i])>0)log.scale=std::min(log.scale,s.kd_rate*dt/std::abs(dd[i]));
            if(log.scale<old_scale)log.binding_joint=int(i);
        }
        for(size_t i=0;i<12;++i) {
            kp[i]=previous_kp[i]+log.scale*dp[i];kd[i]=previous_kd[i]+log.scale*dd[i];
            log.gain_delta_nm=std::max(log.gain_delta_nm,log.scale*budget[i]);
        }
    }
};
} // namespace d2
