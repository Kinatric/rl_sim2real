#pragma once
#include "d2_sim_fsm.hpp"
#include <filesystem>
#include <yaml-cpp/yaml.h>

// One motion configuration for the MuJoCo and no-policy RS06 entry points.
namespace d2_sim {
inline Config load_config(const std::filesystem::path& file) {
    auto require=[](bool ok,const std::string& message) { if(!ok) throw std::runtime_error(message); };
    auto y=YAML::LoadFile(file.string()); Config c;
    require(!y["policy_enabled"].as<bool>(),"D2 new policy is not configured");
    require(y["joint_names"].size()==N,"Expected 12 joint_names");
    for(int i=0;i<N;++i) require(y["joint_names"][i].as<std::string>()==names[i],"Joint order must be FL FR RL RR / hip thigh calf");
    auto pose=[&](const char* name,Pose& dst){
        require(y[name].size()==N,std::string(name)+": expected 12 angles");
        for(int i=0;i<N;++i) { dst[i]=y[name][i].as<double>(); require(std::isfinite(dst[i]),"Non-finite pose"); }
    };
    pose("rest_pose_rad",c.rest); pose("stand_pose_rad",c.stand);
    c.prepare_seconds=y["prepare_seconds"].as<double>();
    c.rise_seconds=y["rise_seconds"].as<double>();
    c.lie_seconds=y["lie_seconds"].as<double>(); c.kp=y["stand_kp"].as<double>();
    c.smooth_lie_down=y["smooth_lie_down"] ? y["smooth_lie_down"].as<bool>() : false;
    if(c.smooth_lie_down) {
        c.lie_hold_seconds=y["lie_hold_seconds"].as<double>();
        c.lie_release_seconds=y["lie_release_seconds"].as<double>();
        require(std::isfinite(c.lie_hold_seconds)&&c.lie_hold_seconds>=0,"Invalid lie_hold_seconds");
        require(std::isfinite(c.lie_release_seconds)&&c.lie_release_seconds>0,"Invalid lie_release_seconds");
        require(c.lie_seconds>=.25,"Smooth lie-down must allow the 0.25 s gain transition");
    }
    c.kd=y["stand_kd"].as<double>(); c.passive_kd=y["passive_kd"].as<double>();
    c.torque_limit=y["torque_limit_nm"].as<double>(); c.dt=y["physics_dt"].as<double>();
    for(double v:{c.prepare_seconds,c.rise_seconds,c.lie_seconds,c.kp,c.kd,c.passive_kd,c.torque_limit,c.dt}) require(std::isfinite(v)&&v>0,"Invalid positive parameter");
    require(c.torque_limit<=36,"D2 simulation torque limit must be in (0, 36] Nm");
    require(std::abs(c.dt-.005)<1e-10,"Shared host control must use 5 ms cycles");
    if(const auto v=y["velocity_control"]) {
        require(v["acceleration"].IsSequence()&&v["acceleration"].size()==3,"Expected three velocity accelerations");
        for(int i=0;i<3;++i)c.velocity.acceleration[i]=v["acceleration"][i].as<double>();
        if(v["mode"])c.velocity.mode=v["mode"].as<std::string>();
        auto limits=[&](const char* name,std::array<double,3>& values) {
            if(!v[name])return;
            require(v[name].IsSequence()&&v[name].size()==3,std::string(name)+": expected three values");
            for(int i=0;i<3;++i)values[i]=v[name][i].as<double>();
        };
        limits("deceleration",c.velocity.deceleration);
        limits("acceleration_jerk",c.velocity.acceleration_jerk);
        limits("deceleration_jerk",c.velocity.deceleration_jerk);
        limits("joystick_expo",c.velocity.joystick_expo);
        if(v["stop_timeout_seconds"])c.velocity.stop_timeout_seconds=v["stop_timeout_seconds"].as<double>();
        c.velocity.deceleration_seconds=v["deceleration_seconds"].as<double>();
        c.velocity.reverse_hold_seconds=v["reverse_hold_seconds"].as<double>();
        c.velocity.deadzone=v["deadzone"].as<double>();
        c.velocity.neutral_seconds=v["neutral_seconds"].as<double>();
        c.velocity.pose_hold_seconds=v["pose_hold_seconds"].as<double>();
    }
    c.velocity.validate();
    if(const auto l=y["lie_down"]) {
        c.lie.mode=l["mode"].as<std::string>();
        auto vector=[&](const char* key,Pose& dst) {
            require(l[key].IsSequence()&&l[key].size()==N,std::string("lie_down.")+key+": expected 12 values");
            for(int i=0;i<N;++i)dst[i]=l[key][i].as<double>();
        };
        vector("lie_pose_rad",c.lie.pose);vector("max_velocity",c.lie.velocity);
        vector("max_acceleration",c.lie.acceleration);vector("max_jerk",c.lie.jerk);
        auto number=[&](const char* key,double& dst){if(l[key])dst=l[key].as<double>();};
        number("stable_joint_speed",c.lie.stable_speed);number("stable_gyro",c.lie.stable_gyro);
        number("stable_tilt_rad",c.lie.stable_tilt);number("stable_seconds",c.lie.stable_seconds);
        number("stable_timeout_seconds",c.lie.stable_timeout);number("total_timeout_seconds",c.lie.total_timeout);
        number("joint_error_rad",c.lie.joint_error);number("joint_speed_rad_s",c.lie.joint_speed);
        number("settle_seconds",c.lie.settle_seconds);number("settle_timeout_seconds",c.lie.settle_timeout);
        number("release_seconds",c.lie.release_seconds);
        number("descent_recovery_timeout_seconds",c.lie.descent_recovery_timeout);
        if(const auto h=l["handoff"]){
            if(h["mode"])c.lie.handoff_mode=h["mode"].as<std::string>();
            if(h["acceleration_scale"])c.lie.handoff_acceleration_scale=h["acceleration_scale"].as<double>();
            if(h["jerk_scale"])c.lie.handoff_jerk_scale=h["jerk_scale"].as<double>();
            if(h["join_speed_scale"])c.lie.handoff_join_speed_scale=h["join_speed_scale"].as<double>();
            if(h["allow_stand_reversal"])c.lie.allow_stand_reversal=h["allow_stand_reversal"].as<bool>();
        }
        if(const auto v=l["v3"]) {
            auto& s=c.lie.v3_settings;
            auto boolean=[&](const char*k,bool&x){if(v[k])x=v[k].as<bool>();};
            auto value=[&](const char*k,double&x){if(v[k])x=v[k].as<double>();};
            boolean("estimator",s.estimator);boolean("approach",s.approach);boolean("monitor",s.monitor);boolean("observe_only",s.observe_only);boolean("brake_calibrated",s.brake_calibrated);boolean("simulation_qualified",s.simulation_qualified);
            value("speed_scale",s.speed_scale);value("margin_m",s.margin);value("effective_latency_s",s.latency);value("brake_distance_m",s.brake_distance);
            value("height_noise_m",s.height_noise);value("velocity_noise_m_s",s.velocity_noise);value("accel_noise_m_s2",s.accel_noise);
            value("height_gate_m",s.height_gate);value("velocity_gate_m_s",s.velocity_gate);value("max_sigma_m",s.max_sigma);value("coast_seconds",s.coast_seconds);
            if(const auto a=v["continuous_approach"]) {
                auto& g=s.continuous;
                if(a["enabled"])g.continuous=a["enabled"].as<bool>();
                if(a["binned_braking"])g.binned=a["binned_braking"].as<bool>();
                auto n=[&](const char*k,double&x){if(a[k])x=a[k].as<double>();};
                n("soft_speed_m_s",g.soft_speed);n("soft_off_m_s",g.soft_off);n("hard_speed_m_s",g.hard_speed);n("min_speed_scale",g.min_scale);n("soft_margin_m",g.soft_margin);n("low_entry_scale",g.low_entry_scale);n("low_entry_gap_m",g.low_entry_gap);
                if(a["brake_distances_m"]){require(a["brake_distances_m"].size()==24,"Expected 24 braking distances");for(int i=0;i<24;++i)g.distances[i]=a["brake_distances_m"][i].as<double>();}
                if(a["brake_samples"]){require(a["brake_samples"].size()==24,"Expected 24 braking counts");for(int i=0;i<24;++i)g.samples[i]=a["brake_samples"][i].as<unsigned>();}
            }
            value("landing_gap_m",s.landing_gap);value("landing_speed_m_s",s.landing_speed);value("probe_progress",s.probe_progress);
        }
        if(const auto g=l["support_gains"]) {
            auto& s=c.lie.support_gains;
            if(g["mode"])s.mode=g["mode"].as<std::string>();
            auto gains=[&](const char* key,Pose& values) {
                if(!g[key])return;
                require(g[key].IsSequence()&&g[key].size()==N,std::string("lie_down.support_gains.")+key+": expected 12 values");
                for(int i=0;i<N;++i)values[i]=g[key][i].as<double>();
            };
            gains("kp_target",s.kp_target);gains("kd_target",s.kd_target);
            auto value=[&](const char* key,double& v){if(g[key])v=g[key].as<double>();};
            value("kp_progress_begin",s.kp_begin);value("kp_progress_end",s.kp_end);value("kd_progress_end",s.kd_end);
            value("kp_rate_per_s",s.kp_rate);value("kd_rate_per_s",s.kd_rate);value("gain_torque_rate_nm_s",s.gain_torque_rate);
        }
    }
    c.lie.validate();
    if(const auto s=y["stand_up"]){
        auto& u=c.stand_up;u.mode=s["mode"].as<std::string>();
        auto limits=[&](const char* key,d2::StandMotionLimits& dst){
            const auto g=s[key];require(g.IsMap(),std::string("stand_up.")+key+": expected limits");
            auto values=[&](const char* name,Pose& out){
                require(g[name].IsSequence()&&g[name].size()==N,std::string("stand_up.")+key+"."+name+": expected 12 values");
                for(int i=0;i<N;++i)out[i]=g[name][i].as<double>();
            };
            values("max_velocity",dst.velocity);values("max_acceleration",dst.acceleration);values("max_jerk",dst.jerk);
        };
        if(u.adaptive()){limits("prepare",u.prepare);limits("rise",u.rise);}
        auto n=[&](const char* k,double& v){if(s[k])v=s[k].as<double>();};
        n("prepare_error_rad",u.prepare_error);n("prepare_speed_rad_s",u.prepare_speed);
        n("stable_joint_speed",u.stable_speed);n("stable_gyro",u.stable_gyro);n("stable_tilt_rad",u.stable_tilt);
        n("stable_seconds",u.stable_seconds);n("stable_timeout_seconds",u.stable_timeout);n("total_timeout_seconds",u.total_timeout);
    }
    c.stand_up.validate();
    require(!c.stand_up.adaptive()||(c.lie.simple()&&c.lie.allow_stand_reversal),"Adaptive stand requires bidirectional simple lie mode");
    require(!c.lie.adaptive()||c.smooth_lie_down,"Adaptive lie requires smooth_lie_down");
    if(y["policy_sha256"]) {
        c.policy_sha256=y["policy_sha256"].as<std::string>();
        require(c.policy_sha256.size()==64&&c.policy_sha256.find_first_not_of("0123456789abcdef")==std::string::npos,
                "policy_sha256 must be 64 lowercase hexadecimal characters");
    }
    return c;
}
} // namespace d2_sim
