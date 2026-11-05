#pragma once
#include "d2/lie_support.hpp"

namespace d2 {
struct StandMotionLimits {
    LiePose velocity{.6,.68,1.03125,.6,.68,1.03125,.6,.68,1.03125,.6,.68,1.03125};
    LiePose acceleration{1.2,1.6,1.8,1.2,1.6,1.8,1.2,1.6,1.8,1.2,1.6,1.8};
    LiePose jerk{6,8,9,6,8,9,6,8,9,6,8,9};
    void validate()const {
        for(const auto& values:{velocity,acceleration,jerk})for(double x:values)
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid stand_up trajectory limit");
    }
};
struct StandSettings {
    std::string mode="legacy";
    StandMotionLimits prepare,rise;
    double prepare_error=.05,prepare_speed=.1;
    double stable_speed=.5,stable_gyro=.25,stable_tilt=.2617993877991494;
    double stable_seconds=.1,stable_timeout=2,total_timeout=12;
    StandSettings(){for(size_t i=2;i<12;i+=3)prepare.velocity[i]=.765;}
    bool adaptive()const{return mode=="adaptive_ruckig";}
    void validate()const {
        if(mode!="legacy"&&!adaptive())throw std::runtime_error("Unknown stand_up mode");
        prepare.validate();rise.validate();
        for(double x:{prepare_error,prepare_speed,stable_speed,stable_gyro,stable_tilt,stable_seconds,stable_timeout,total_timeout})
            if(!std::isfinite(x)||x<=0)throw std::runtime_error("Invalid stand_up duration/tolerance");
        if(stable_timeout<stable_seconds||total_timeout<=stable_timeout||total_timeout>12||stable_tilt>std::acos(-1.)/4)
            throw std::runtime_error("Inconsistent stand_up timeouts or tilt");
    }
};
} // namespace d2
