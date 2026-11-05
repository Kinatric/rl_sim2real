#include "d2/motor_diagnostics.hpp"
#include <iostream>
#include <stdexcept>

void check(bool okay,const char* message) {
    if(!okay) throw std::runtime_error(message);
}
int main() {
    d2::MotorDiagnostics sources;
    sources.observe_feedback(2,123);
    sources.observe_feedback(0,124);
    check(sources.last_type2_fault==2&&sources.type2_fault_stamp==123&&sources.fault_flags()==0,
          "Type2 diagnostic history changed protection behavior or lost transient fault");
    robstride::Message driver;driver.kind=robstride::Kind::fault;driver.bits=2;
    sources.observe(driver,130);
    check(sources.latched_fault==2&&sources.type21_fault_stamp==130&&sources.last_type2_fault==2,
          "Different Type2/Type21 meanings or timestamps were merged in diagnostic history");
    d2::MotorDiagnostics state;
    robstride::Frame frame;
    frame.id=0x15000100; // Type21, motor 1, host 0.
    state.observe(robstride::decode(frame));
    check(state.fault_flags()==0&&state.latched_warning==0,"all-zero Type21 invented a fault");
    frame.data[4]=1;
    state.observe(robstride::decode(frame));
    check(state.fault_flags()==0&&state.latched_warning==1,"warning-only Type21 became a fault");
    frame.data={0,0,1,0,0,0,0,0}; // Real Type21 bit16: A-phase current sampling fault.
    state.observe(robstride::decode(frame));
    check(state.fault_flags()==(1u<<16)&&state.latched_warning==1,"real fault or prior warning lost");
    frame.data={};
    state.observe(robstride::decode(frame));
    check(state.fault_flags()==(1u<<16),"later normal diagnostic cleared a real fault");
    frame.data[4]=1;
    state.observe(robstride::decode(frame));
    check(state.fault_flags(4)==((1u<<16)|4u),"Type2 and latched Type21 fault flags were not retained");
    frame.id=0x11000100;frame.data={5,0x70,0,0,255,255,255,255};
    state.observe(robstride::decode(frame));
    check(state.fault_flags()==(1u<<16)&&state.latched_warning==1,"parameter event changed diagnostic latches");
    constexpr int64_t start=1'000'000'000;
    d2::Mapping motor;motor.name="FR_calf_joint";motor.bus="can0";motor.id=3;
    d2::Sensor sensor;
    check(!d2::enable_feedback_confirmed(sensor,start),"missing feedback acknowledged enable");
    check(d2::enable_feedback_detail(motor,sensor,start,start).find("age_ms=missing")!=std::string::npos,
          "missing feedback was reported as a real sample");
    sensor.mode=2;sensor.stamp=start-1;
    check(!d2::enable_feedback_confirmed(sensor,start),"old mode-2 feedback acknowledged new enable");
    sensor.stamp=start;
    check(d2::enable_feedback_confirmed(sensor,start),"valid enable feedback rejected");
    sensor.mode=1;
    check(!d2::enable_feedback_confirmed(sensor,start),"calibration mode acknowledged enable");
    sensor.mode=0;
    check(!d2::enable_feedback_confirmed(sensor,start),"stopped mode acknowledged enable");
    sensor.mode=2;sensor.flags=1u<<16;
    check(!d2::enable_feedback_confirmed(sensor,start),"faulting motor acknowledged enable");
    const auto detail=d2::enable_feedback_detail(motor,sensor,start,start+5'000'000);
    check(detail.find("FR_calf_joint can0/3 confirmed=0 mode=2 flags=0x10000 after_enable=1 age_ms=5")!=std::string::npos,
          "enable fault log lost motor identity, fault bits or feedback timing");
    std::cout<<"PASS: Type21 zero/warning-only stays nonfault, nonzero fault remains latched, warnings stay separate\n";
}
