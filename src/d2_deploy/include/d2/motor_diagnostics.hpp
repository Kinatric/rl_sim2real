#pragma once
#include "d2/core.hpp"
#include <sstream>

namespace d2 {
// RS06 Type21 has separate fault and warning words; fault=0 means normal.
// Preserve real faults for this run, without promoting warning-only events.
struct MotorDiagnostics {
    uint32_t latched_fault = 0, latched_warning = 0;
    uint32_t last_type2_fault = 0;
    int64_t type2_fault_stamp = 0, type21_fault_stamp = 0;
    void observe_feedback(uint32_t flags,int64_t stamp) {
        if(flags) {last_type2_fault=flags;type2_fault_stamp=stamp;}
    }
    void observe(const robstride::Message& event,int64_t stamp=0) {
        if(event.kind != robstride::Kind::fault) return;
        if(event.bits)type21_fault_stamp=stamp;
        latched_fault |= event.bits;
        latched_warning |= event.warning;
    }
    uint32_t fault_flags(uint32_t feedback_flags = 0) const {
        return feedback_flags | latched_fault;
    }
};

// Keep the existing enable criteria. A mode-2 reply from before this attempt
// or a reply carrying any latched fault must not acknowledge a new enable.
inline bool enable_feedback_confirmed(const Sensor& sensor,int64_t started) {
    return sensor.mode==2&&sensor.stamp>=started&&sensor.flags==0;
}
inline std::string enable_feedback_detail(const Mapping& motor,const Sensor& sensor,
                                         int64_t started,int64_t checked) {
    std::ostringstream text;
    text<<motor.name<<' '<<motor.bus<<'/'<<int(motor.id)
        <<" confirmed="<<enable_feedback_confirmed(sensor,started)
        <<" mode="<<sensor.mode<<" flags=0x"<<std::hex<<sensor.flags<<std::dec
        <<" after_enable="<<(sensor.stamp>=started)<<" age_ms=";
    if(sensor.stamp>0)text<<double(checked-sensor.stamp)/1e6;
    else text<<"missing";
    text<<" q="<<sensor.q<<" dq="<<sensor.dq<<" temperature="<<sensor.temperature;
    return text.str();
}
} // namespace d2
