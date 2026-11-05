#pragma once

#include <array>
#include <cmath>
#include <stdexcept>

namespace d2 {

inline std::array<float,3> projected_gravity(const std::array<double,4>& quaternion) {
    double norm=0.0;
    for(const auto value:quaternion) {
        if(!std::isfinite(value)) throw std::runtime_error("Non-finite IMU quaternion");
        norm+=value*value;
    }
    norm=std::sqrt(norm);
    if(std::abs(norm-1.0)>.01) throw std::runtime_error("IMU quaternion is not normalized");
    const double w=quaternion[0]/norm, x=quaternion[1]/norm;
    const double y=quaternion[2]/norm, z=quaternion[3]/norm;
    return {float(2.0*(w*y-x*z)),float(-2.0*(y*z+w*x)),
            float(1.0-2.0*(w*w+z*z))};
}

}  // namespace d2
