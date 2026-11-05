#pragma once

#include "d2/core.hpp"


#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace d2 {

inline double peak_torque_limit(double velocity_rad_s) {
    static constexpr std::array<double,7> velocity{
        0.0,29.321531,33.510322,40.840704,44.610616,45.029495,50.265482};
    static constexpr std::array<double,7> torque{36.0,36.0,30.0,20.0,11.0,5.0,0.0};
    const double speed=std::abs(velocity_rad_s);
    if(!std::isfinite(speed)||speed>=velocity.back()) return 0.0;
    const auto upper=std::upper_bound(velocity.begin(),velocity.end(),speed);
    const auto hi=static_cast<std::size_t>(upper-velocity.begin());
    if(hi==0) return torque.front();
    const auto lo=hi-1;
    const auto fraction=(speed-velocity[lo])/(velocity[hi]-velocity[lo]);
    return torque[lo]+fraction*(torque[hi]-torque[lo]);
}

inline double continuous_torque_limit(double velocity_rad_s) {
    static constexpr double switch_speed=10.4719755; // 100 rpm
    static constexpr std::array<double,6> velocity{
        10.4719755,16.7551608,23.0383461,29.3215314,35.6047167,41.8879020};
    static constexpr std::array<double,6> torque{11.0,11.0,10.5,9.87,9.4,9.3};
    const double speed=std::abs(velocity_rad_s);
    if(speed<switch_speed) return 8.0;
    if(speed>=velocity.back()) return std::min(torque.back(),peak_torque_limit(speed));
    const auto upper=std::upper_bound(velocity.begin(),velocity.end(),speed);
    const auto hi=static_cast<std::size_t>(upper-velocity.begin());
    const auto lo=hi-1;
    const auto fraction=(speed-velocity[lo])/(velocity[hi]-velocity[lo]);
    return std::min(torque[lo]+fraction*(torque[hi]-torque[lo]),peak_torque_limit(speed));
}

inline Target limit_pd_intent(Target target,const Sensor& sensor,double limit_nm) {
    if(!std::isfinite(limit_nm)||limit_nm<0.0) throw std::runtime_error("Invalid D2 torque envelope");
    const double velocity_error=target.dq-sensor.dq;
    if(target.kp>0.0) {
        const double bias=target.kd*velocity_error+target.tau_ff;
        const double requested=target.kp*(target.q-sensor.q)+bias;
        const double limited=std::clamp(requested,-limit_nm,limit_nm);
        target.q=sensor.q+(limited-bias)/target.kp;
    } else {
        target.tau_ff=std::clamp(target.tau_ff,-limit_nm,limit_nm);
        const double remaining=std::max(0.0,limit_nm-std::abs(target.tau_ff));
        if(std::abs(velocity_error)>1e-9)
            target.kd=std::min(target.kd,remaining/std::abs(velocity_error));
    }
    return target;
}

} // namespace d2
