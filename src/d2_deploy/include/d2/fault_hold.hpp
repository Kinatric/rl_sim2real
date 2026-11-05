#pragma once
#include "d2/feedback_damping.hpp"
#include "d2/hardware_adapter.hpp"
#include "d2/transport_timing.hpp"
#include <sstream>
#include <thread>

namespace d2 {
// Shared RL/stand fault hold. No timer cuts healthy motors off. Cancel is an
// explicit user signal (or a bounded software-test duration). Bad motors remain
// excluded permanently; inability to maintain transport/deadline ends the hold.
template<class Cancel,class Sink,class Record,class Sleep>
std::string hold_healthy_motors(const Config& config,ControlHardware& backend,
    uint16_t excluded,const Snapshot& initial,int64_t checked,Cancel cancelled,
    Sink sink,Record record,Sleep sleep) {
    FeedbackDamping damping;damping.exclude(excluded);
    if(checked>0)damping.update(config,initial,checked);
    sink("ERROR","Passive fault hold: healthy motors only, Kp=0, Kd<=3, no time limit; Ctrl+C to STOP and exit; no automatic restart");
    auto tick=now_ns();int64_t last_stop_request=0;uint16_t last_stopped=0;uint64_t skipped=0;
    while(!cancelled()) {
        auto now=now_ns();
        if(now-tick>DEADLINE_NS)return "damping loop missed 10 ms deadline";
        auto measured=backend.snapshot();now=now_ns();
        if(!damping.update(config,measured,now))return damping.reason();
        const auto stopped=damping.stopped();
        if(stopped!=last_stopped) {
            std::ostringstream text;text<<"Passive fault hold excluded:";
            for(size_t i=0;i<N;++i)if((stopped&~last_stopped)&(1U<<i))
                text<<' '<<config.joints[i].name<<'('<<config.joints[i].bus<<'/'<<int(config.joints[i].id)
                    <<", age_ms="<<double(now-measured.joints[i].stamp)/1e6
                    <<", flags="<<measured.joints[i].flags<<", mode="<<measured.joints[i].mode
                    <<", temperature="<<measured.joints[i].temperature<<')';
            sink("WARNING",text.str());
        }
        if(stopped&&(stopped!=last_stopped||now-last_stop_request>=20'000'000)) {
            (void)backend.request_stop(stopped);last_stop_request=now;
        }
        last_stopped=stopped;
        const auto commands=damping.commands(config,measured);
        const auto send_now=now_ns();
        if(send_now-tick>DEADLINE_NS)return "damping execution missed 10 ms deadline";
        if(!damping.update(config,measured,send_now))return damping.reason();
        if(damping.stopped()!=last_stopped)(void)backend.request_stop(damping.stopped());
        const auto selected=damping.active();
        const auto accepted=backend.send_damping(commands,selected);
        const uint16_t rejected=selected&~accepted;
        if(rejected) {
            damping.exclude(rejected);(void)backend.request_stop(rejected);
            sink("WARNING","Passive fault hold send failed; affected motors excluded mask="+std::to_string(rejected));
        }
        record(measured,commands,send_now,std::max<int64_t>(0,now-tick),accepted,selected);
        if(!damping.active())return "no healthy motors remain for damping";
        tick=next_motor_deadline(tick,now_ns(),config.motor_period_ns(),skipped);sleep(tick);
    }
    return "manual stop or requested runtime duration";
}
} // namespace d2
