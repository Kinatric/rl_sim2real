#pragma once
// Training contract shared by simulation and hardware; no MuJoCo/CAN dependency.
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include "d2/policy_spec.hpp"
namespace d2_sim {
using Observation=std::array<float,45>;
inline constexpr std::array<double,12> policy_reference{.1,.8,-1.5,-.1,.8,-1.5,.1,1.,-1.5,-.1,1.,-1.5};
struct History {
    std::array<float,450> values{};
    void clear(){values.fill(0);}
    void push(const Observation& obs) {
        int h=0,s=0;
        for(int dim:{3,3,3,12,12,12}) {
            for(int i=0;i<9*dim;++i)values[h+i]=values[h+dim+i];
            std::copy_n(obs.begin()+s,dim,values.begin()+h+9*dim);
            h+=10*dim;s+=dim;
        }
    }
};
inline Observation make_observation(const std::array<double,3>& gyro,const std::array<double,3>& gravity,
    const std::array<double,3>& command,const std::array<double,12>& q,
    const std::array<double,12>& dq,const std::array<double,12>& previous_action) {
    Observation o{};
    auto clip=[](double x){if(!std::isfinite(x))throw std::runtime_error("Non-finite policy observation");return std::clamp(x,-100.,100.);};
    for(int i=0;i<3;++i){o[i]=clip(gyro[i])*.25;o[3+i]=clip(gravity[i]);o[6+i]=clip(command[i]);}
    for(int i=0;i<12;++i){o[9+i]=clip(q[i]-policy_reference[i]);o[21+i]=clip(dq[i])*.05;o[33+i]=clip(previous_action[i]);}
    return o;
}
inline std::array<double,12> action_target(const std::array<double,12>& a) {
    std::array<double,12> q{};
    for(int i=0;i<12;++i){if(!std::isfinite(a[i]))throw std::runtime_error("Non-finite policy action");q[i]=std::clamp(policy_reference[i]+.25*a[i],-100.,100.);}
    return q;
}
// Keep the legacy overloads and their exact clipping/rounding order.
inline Observation make_observation(const std::array<double,3>& gyro,const std::array<double,3>& gravity,
    const std::array<double,3>& command,const std::array<double,12>& q,
    const std::array<double,12>& dq,const std::array<double,12>& previous,const d2::PolicySpec& spec) {
    if(!spec.recurrent())return make_observation(gyro,gravity,command,q,dq,previous);
    Observation out{};
    for(int i=0;i<3;++i){out[i]=float(gyro[i]*.25);out[3+i]=float(gravity[i]);out[6+i]=float(command[i]);}
    for(int i=0;i<12;++i){out[9+i]=float(q[i]-spec.reference[i]);out[21+i]=float(dq[i]*.05);out[33+i]=float(previous[i]);}
    for(float v:out)if(!std::isfinite(v))throw std::runtime_error("Non-finite policy observation");
    return out;
}
inline std::array<double,12> action_target(const std::array<double,12>& a,const d2::PolicySpec& spec) {
    if(!spec.recurrent())return action_target(a);
    std::array<double,12> q{};
    for(int i=0;i<12;++i){
        if(!std::isfinite(a[i])||a[i]<spec.lower[i]-1e-5||a[i]>spec.upper[i]+1e-5)
            throw std::runtime_error("LSTM action outside declared bounds");
        q[i]=spec.reference[i]+spec.action_scale*std::clamp(a[i],spec.lower[i],spec.upper[i]);
    }
    return q;
}
} // namespace d2_sim
