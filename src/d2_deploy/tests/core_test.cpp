#include "d2/core.hpp"

#include <cmath>
#include <iostream>
#include <limits>

namespace {
int checks=0;
void require(bool value,const char* message) {
    ++checks;
    if(!value) throw std::runtime_error(message);
}

std::array<d2::Mapping,d2::N> mappings() {
    std::array<d2::Mapping,d2::N> result{};
    for(std::size_t i=0;i<d2::N;++i) {
        result[i].name=std::to_string(i);
        result[i].ratio=1.0;
        result[i].direction=1.0;
        result[i].hard_lower=-3.0;
        result[i].hard_upper=3.0;
        result[i].soft_lower=-2.8;
        result[i].soft_upper=2.8;
        result[i].max_velocity=15.0;
    }
    return result;
}

d2::Snapshot sensors(int64_t now) {
    d2::Snapshot result;
    result.imu_stamp=now;result.imu_receipt_ns=now;result.imu_connected=true;result.imu_sequence=1;
    for(auto& joint:result.joints) {
        joint.stamp=now; joint.mode=2; joint.temperature=30.0;
    }
    return result;
}
}

int main() {
    try {
        auto map=mappings();
        map[0].ratio=1.7; map[0].direction=-1.0; map[0].offset=.33;
        require(std::abs(map[0].joint_position(map[0].motor_position(.5))-.5)<1e-12,"position inverse");
        require(std::abs(map[0].joint_velocity(map[0].motor_velocity(.7))-.7)<1e-12,"velocity inverse");
        require(std::abs(map[0].joint_torque(map[0].motor_torque(3.2))-3.2)<1e-12,"torque inverse");

        const d2::Target target{.5,.7,25.0,.5,0.0};
        const auto motor=map[0].to_motor(target);
        require(std::abs(motor.position-map[0].motor_position(.5))<1e-12,"target position reaches motor");
        require(std::abs(motor.kp*1.7*1.7-25.0)<1e-6,"motor kp survives ratio conversion");
        require(std::abs(motor.kd*1.7*1.7-.5)<1e-6,"motor kd survives ratio conversion");
        require(motor.torque==0.0,"active feed-forward torque stays zero");
        const auto passive=map[0].passive_command(3.0);
        require(passive.kp==0.0&&std::abs(passive.kd*1.7*1.7-3.0)<1e-12,
                "Passive is RS06-side damping");

        d2::validate_target(map[0],target,8.0);
        bool threw=false;
        try { auto invalid=target; invalid.tau_ff=9.0; d2::validate_target(map[0],invalid,8.0); }
        catch(...) { threw=true; }
        require(threw,"feed-forward torque limit enforced");
        threw=false;
        try { auto invalid=target; invalid.kp=std::numeric_limits<double>::infinity(); d2::validate_target(map[0],invalid,8.0); }
        catch(...) { threw=true; }
        require(threw,"non-finite target rejected");

        const auto parameter=robstride::write_parameter(3,0,0x7028,2000);
        require(parameter.data[4]==0xd0&&parameter.data[5]==7,"watchdog encoding");
        const auto wire=robstride::control(3,{12.57,50,5000,100,36});
        require(((wire.id>>8)&65535)==65535,"torque maximum");
        for(const auto byte:wire.data) require(byte==255,"full scale MIT fields");

        constexpr int64_t now=1'000'000'000;
        auto snapshot=sensors(now);
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==0,"healthy snapshot");
        snapshot.imu_stamp=now-d2::FEEDBACK_TIMEOUT_NS-1;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==5,"stale IMU rejected");
        snapshot=sensors(now);snapshot.imu_receipt_ns=now-d2::FEEDBACK_TIMEOUT_NS-1;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==5,"stale receipt rejected with fresh sample timestamp");
        snapshot=sensors(now);snapshot.imu_receipt_ns=now+1;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==5,"future receipt rejected");
        snapshot=sensors(now);snapshot.imu_stamp=now+1;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==5,"future sample rejected");
        snapshot=sensors(now);snapshot.imu_connected=false;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==5,"hard disconnect is immediate even with fresh timestamps");
        snapshot=sensors(now);snapshot.imu_stamp=now-d2::FEEDBACK_TIMEOUT_NS;snapshot.imu_receipt_ns=snapshot.imu_stamp;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==0,"20ms threshold remains inclusive");
        snapshot=sensors(now); snapshot.joints[2].temperature=50.0;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==4,"temperature limit enforced");
        snapshot=sensors(now); snapshot.joints[4].flags=1;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==3,"motor fault rejected");
        snapshot=sensors(now); snapshot.joints[0].q=3.01;
        require(d2::health_fault(snapshot,mappings(),now,36.0,50.0)==4,"hard limit enforced");

        std::cout<<checks<<" D2 core checks passed\n";
        return 0;
    } catch(const std::exception& error) {
        std::cerr<<error.what()<<'\n';
        return 1;
    }
}
