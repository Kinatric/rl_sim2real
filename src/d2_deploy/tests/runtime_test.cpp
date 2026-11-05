#include "d2/runtime.hpp"
#include "d2/integrity.hpp"
#include "d2/motor_safety.hpp"
#include "d2_policy_common.hpp"

#include <cmath>
#include <iostream>
#include <limits>

namespace {
int checks=0;
void require(bool value,const char* message) {
    ++checks;
    if(!value) throw std::runtime_error(message);
}

}

int main() {
    try {
        d2_sim::History history;
        d2_sim::Observation first{},second{};
        for(std::size_t i=0;i<45;++i) { first[i]=float(i); second[i]=float(100+i); }
        history.push(first);
        history.push(second);
        const auto& flat=history.values;
        require(flat[0]==0&&flat[24]==0&&flat[27]==100,"gyro term is oldest-first");
        require(flat[30]==0&&flat[54]==3&&flat[57]==103,"gravity term is contiguous after gyro history");
        require(flat[90]==0&&flat[186]==9&&flat[198]==109&&flat[209]==120,
                "joint position term is term-major");
        require(flat[449]==144,"last action newest sample is final element");
        history.clear();
        require(std::all_of(flat.begin(),flat.end(),[](float value){return value==0.0F;}),
                "clearing production history removes previous session samples");

        const auto upright=d2::projected_gravity({1.0,0.0,0.0,0.0});
        require(upright==std::array<float,3>{0.0F,0.0F,-1.0F},"upright gravity points down");
        const double half_turn=std::sqrt(.5);
        const auto roll=d2::projected_gravity({half_turn,half_turn,0.0,0.0});
        require(std::abs(roll[0])<1e-6F&&std::abs(roll[1]+1.0F)<1e-6F&&std::abs(roll[2])<1e-6F,
                "roll rotation preserves gravity convention");
        for(const auto& quaternion:std::array<std::array<double,4>,3>{{
                {0.0,0.0,0.0,0.0},{2.0,0.0,0.0,0.0},
                {std::numeric_limits<double>::quiet_NaN(),0.0,0.0,0.0}}}) {
            bool rejected=false;
            try { (void)d2::projected_gravity(quaternion); }
            catch(const std::runtime_error&) { rejected=true; }
            require(rejected,"invalid quaternion rejected by gravity projection");
        }

        require(d2::peak_torque_limit(0.0)==36.0,"RS06 peak torque at stall");
        require(d2::peak_torque_limit(50.265482)==0.0,"RS06 peak torque reaches zero at max speed");
        constexpr std::array<double,7> curve_velocity{
            0.0,29.321531,33.510322,40.840704,44.610616,45.029495,50.265482};
        constexpr std::array<double,7> curve_torque{36.0,36.0,30.0,20.0,11.0,5.0,0.0};
        for(std::size_t i=0;i<curve_velocity.size();++i)
            require(std::abs(d2::peak_torque_limit(curve_velocity[i])-curve_torque[i])<1e-9,
                    "RS06 speed/torque knot preserved");
        d2::Sensor measured; measured.q=0.0; measured.dq=0.0;
        d2::Target requested{2.0,0.0,25.0,.5,0.0};
        const auto limited=d2::limit_pd_intent(requested,measured,8.0);
        require(std::abs(limited.q-.32)<1e-12,"host limits PD intent by shrinking position error");
        d2::Sha256 sha;
        const std::array<uint8_t,3> abc{'a','b','c'};
        sha.update(abc.data(),abc.size());
        require(sha.finish()=="ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad",
                "qualification SHA-256 implementation matches known vector");

        std::cout<<checks<<" D2 runtime checks passed\n";
        return 0;
    } catch(const std::exception& error) {
        std::cerr<<error.what()<<'\n';
        return 1;
    }
}
