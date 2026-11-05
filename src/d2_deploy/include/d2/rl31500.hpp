#pragma once
#include "d2/velocity_inputs.hpp"
#include "d2/stand.hpp"
#include "d2_sim_policy.hpp"

namespace d2 {
inline std::string feedback_error(const Snapshot& s,const Config& cfg,int64_t now) {
    auto code=health_fault(s,cfg.joints,now,36,cfg.temperature_limit_c,cfg.check_calf_feedback_limits);
    if(!code)return {};
    std::string error="feedback safety code "+std::to_string(code);
    if(code==2)for(size_t i=0;i<N;++i) {
        const auto& j=s.joints[i];const auto& m=cfg.joints[i];
        if(j.stamp<=0||j.stamp>now||now-j.stamp>FEEDBACK_TIMEOUT_NS)
            error+="; "+m.name+" "+m.bus+"/"+std::to_string(m.id)+
                " age_ms="+std::to_string(double(now-j.stamp)/1e6);
    }
    if(code==4)for(size_t i=0;i<N;++i){auto& j=s.joints[i];auto& m=cfg.joints[i];
        if(!std::isfinite(j.q)||!std::isfinite(j.dq)||!std::isfinite(j.tau)||!std::isfinite(j.temperature)||
           ((cfg.check_calf_feedback_limits||i%3!=2)&&!m.accepts_feedback_position(j.q))||std::abs(j.dq)>m.max_velocity||j.temperature>=cfg.temperature_limit_c||std::abs(j.tau)>37)
            return error+" "+m.name+" q="+std::to_string(j.q)+" dq="+std::to_string(j.dq)+" tau="+std::to_string(j.tau)+" temperature="+std::to_string(j.temperature)+
               (std::isfinite(j.temperature)&&j.temperature>=cfg.temperature_limit_c
                ? "; motor overtemperature: temperature >= "+std::to_string(cfg.temperature_limit_c)+" C" : "");
    }
    return error;
}
inline std::array<double,3> body_gravity(const Snapshot& s) {
    const auto& q=s.quaternion;double n=0;
    for(double x:q){if(!std::isfinite(x))throw std::runtime_error("Invalid IMU quaternion");n+=x*x;}
    if(std::abs(std::sqrt(n)-1)>.01)throw std::runtime_error("IMU quaternion not normalized");
    for(double x:s.gyro)if(!std::isfinite(x))throw std::runtime_error("Invalid IMU gyro");
    return {2*(q[0]*q[2]-q[1]*q[3])/n,-2*(q[0]*q[1]+q[2]*q[3])/n,1-2*(q[0]*q[0]+q[3]*q[3])/n};
}
inline Target bounded_target(const Mapping& m,const Sensor& s,Target t,double cap) {
    if(!finite_target(t))throw std::runtime_error("Non-finite RL command");
    t.q=std::clamp(t.q,m.soft_lower,m.soft_upper);
    const double limit=std::min(cap,peak_torque_limit(s.dq));
    const double pd=t.kp*(t.q-s.q)+t.kd*(t.dq-s.dq);
    if(t.tau_ff!=0)throw std::runtime_error("31500 expects zero feedforward torque");
    if(std::abs(pd)>limit){const double scale=limit/std::abs(pd);t.kp*=scale;t.kd*=scale;}
    validate_target(m,t,limit);
    return t;
}
// Shared input processor, policy FSM and target protection for hardware and MuJoCo.
struct RL31500 {
    const Config config;
    d2_sim::Context& c;d2_sim::Policy& p;
    CommandRamp ramp;
    VelocityInputs input;
    StandCommands sent;
    double tilt_since=-1,last=-1;
    std::string fault;
    RL31500(const Config& cfg,d2_sim::Context& context,d2_sim::Policy& policy):config(cfg),c(context),p(policy),ramp(context.config.velocity),input(ramp) {
        validate_stand_profile(config,c.config);
        configure_lie_limits(c,config);
        for(const auto& m:config.joints)
            if(!std::isfinite(m.max_velocity)||m.max_velocity<=0||
               !std::isfinite(m.ratio)||m.ratio<=0||m.max_velocity*m.ratio>robstride::V_MAX)
                throw std::runtime_error("31500 feedback speed must be positive and within the CAN velocity range: "+m.name);
        if(config.tilt_limit_rad!=.7853981633974483||config.tilt_duration_ms!=100||config.action_timeout_ms!=60)
            throw std::runtime_error("31500 requires 45deg/100ms tilt and 60ms action watchdog");
        if (c.log_sink) c.log_sink("INFO",std::string("runtime stops: calf feedback boundary=")+
            (config.check_calf_feedback_limits?"ON":"OFF")+", body tilt="+(config.check_body_tilt?"ON":"OFF")+
            "; target limits, torque, speed, temperature and communication checks remain ON");
        else std::cout<<"[D2] runtime stops: calf feedback boundary="<<(config.check_calf_feedback_limits?"ON":"OFF")
                 <<", body tilt="<<(config.check_body_tilt?"ON":"OFF")
                 <<"; target limits, torque, speed, temperature and communication checks remain ON\n";
    }
    void reset(){ramp.clear();input.reset();tilt_since=last=-1;fault.clear();}
    void key(char k,int64_t now=0,bool navigation_available=true){
        if((c.key=='P'||c.key=='p')&&k!='P'&&k!='p')return;
        if(c.config.lie.adaptive()) {
            if(c.lie.locked()&&k!='P'&&k!='p'&&!(k=='0'&&d2_sim::can_reverse_to_stand(c))&&!(c.config.lie.v3()&&k=='9'&&!c.lie.planned&&ramp.destination!='9'))return;
            if(k=='0'&&d2_sim::can_reverse_to_stand(c)&&!c.lie.planned){
                d2_sim::end_lie(c,LieResult::cancelled,"manual stand during lie braking");
                c.lie.reset(true);c.battery_lie={};
            }
            if(k=='9'&&c.state()!="Passive")c.lie.request(c.now);
        }
        char value=input.key(k,c.state(),now?now:int64_t(std::llround(c.now*1e9))+1,navigation_available);
        if(value)c.key=value;
    }
    void update(const Snapshot& s,int64_t now) {
        fault=feedback_error(s,config,now);
        if(!fault.empty())throw std::runtime_error(fault);
        const auto gravity=body_gravity(s);
        const double tilt=std::acos(std::clamp(-gravity[2],-1.,1.));
        if(config.check_body_tilt&&c.state()!="Passive"&&tilt>config.tilt_limit_rad){
            if(tilt_since<0)tilt_since=c.now;
            if(c.now-tilt_since+1e-9>=config.tilt_duration_ms*.001){fault="tilt 45deg/100ms";throw std::runtime_error(fault);}
        }else tilt_since=-1;
        if(c.now+1e-9<last)reset();
        if(std::abs(c.now-last)<1e-9)return;
        last=c.now;
        if(char k=ramp.advance(c.now,c.config.lie.adaptive(),c.config.stand_up.adaptive());k&&c.key!='P'&&c.key!='p')c.key=k;
        if(c.config.stand_up.adaptive()&&ramp.destination=='0')d2_sim::request_stand(c,"policy",true);
        c.velocity_command=ramp.applied;
        for(size_t i=0;i<N;++i){c.q[i]=s.joints[i].q;c.dq[i]=s.joints[i].dq;}
        c.has_imu=true;c.tilt=tilt;c.gyro_norm=std::sqrt(s.gyro[0]*s.gyro[0]+s.gyro[1]*s.gyro[1]+s.gyro[2]*s.gyro[2]);
        c.imu_quaternion=s.quaternion;c.imu_gyro=s.gyro;c.imu_acceleration=s.acceleration;
        c.imu_acceleration_valid=s.acceleration_valid;c.feedback_fresh=imu_fresh(s,now);
        p.observation=d2_sim::make_observation(s.gyro,gravity,c.velocity_command,c.q,c.dq,p.action,p.spec());
        const auto before=c.state();d2_sim::tick(c);
        if(c.state()!=before)input.sync_state(c.state(),now);
        c.velocity_command=ramp.applied;
        for(size_t i=0;i<N;++i){
            Target t{c.target[i],c.target_velocity[i],c.joint_gains?c.joint_kp[i]:c.kp,c.joint_gains?c.joint_kd[i]:c.kd,0};
            sent.joint[i]=bounded_target(config.joints[i],s.joints[i],t,c.config.torque_limit);
            if(((c.state()=="GetDown"&&c.config.lie.adaptive())||c.rise.active)&&std::abs(sent.joint[i].q-t.q)>1e-9)
                throw std::runtime_error("Adaptive lie target unexpectedly clipped");
            if(!c.config.lie.v3()){c.output_target[i]=sent.joint[i].q;
            c.output_velocity[i]=sent.joint[i].dq;c.output_kp[i]=sent.joint[i].kp;c.output_kd[i]=sent.joint[i].kd;}
            sent.motor[i]=c.state()=="Passive"?config.joints[i].passive_command(sent.joint[i].kd):config.joints[i].to_motor(sent.joint[i]);
        }
        c.output_target_valid=!c.config.lie.v3();
    }
    void commit_sent(){
        for(size_t i=0;i<N;++i){const auto&t=sent.joint[i];c.output_target[i]=t.q;c.output_velocity[i]=t.dq;c.output_kp[i]=t.kp;c.output_kd[i]=t.kd;}
        c.output_reference_velocity=c.reference_velocity;c.output_reference_acceleration=c.reference_acceleration;c.output_target_valid=true;
        c.lie.acknowledge_output(c.output_kp,c.output_kd,c.config.passive_kd);
        if(c.lie.completed)c.battery_lie.completed=true;
    }
};
} // namespace d2
