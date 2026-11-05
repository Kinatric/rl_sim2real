#pragma once
#include "d2/motor_diagnostics.hpp"
#include "d2/stop_confirmation.hpp"
namespace d2 {
inline constexpr int64_t ENABLE_WAIT_NS=100'000'000,ENABLE_RETRY_NS=25'000'000;
inline constexpr unsigned ENABLE_MAX_ATTEMPTS=3;
struct EnableConfirmation {
    bool success=false;Snapshot snapshot{};
    int64_t started=0,checked=0;unsigned checks=0;uint16_t confirmed=0;
    std::array<unsigned,N> attempts{};std::array<int64_t,N> first_sent{},last_sent{};
    std::string error;
};
// All I/O and the clock are injected. A successful socket write is not an ACK.
// Confirmed motors are never re-enabled; a lost confirmation aborts startup.
template<class Read,class Enable,class Heartbeat,class Validate,class Clock,class Sleep,class Cancel,class Log>
EnableConfirmation confirm_enable(Read read,Enable enable,Heartbeat heartbeat,Validate validate,
        Clock clock,Sleep sleep,Cancel cancel,Log log){
    EnableConfirmation r;r.started=clock();const auto deadline=r.started+ENABLE_WAIT_NS;
    const auto send_one=[&](size_t i){
        if(cancel()){r.error="D2 startup cancelled";return false;}
        const auto now=clock();if(now>=deadline){r.error="Enable confirmation deadline expired";return false;}
        if(!r.attempts[i])r.first_sent[i]=now;
        r.last_sent[i]=now;++r.attempts[i];
        if(!enable(i)){r.error="Enable transmission failed";return false;}
        if(r.attempts[i]>1)log(i,r.attempts[i],r.confirmed);
        return true;
    };
    for(size_t i=0;i<N;++i)if(!send_one(i))return r;
    for(;;){
        if(cancel()){r.error="D2 startup cancelled";return r;}
        if(clock()>=deadline){r.error="Enable confirmation deadline expired";return r;}
        if(heartbeat()!=ALL_JOINTS){r.error="Enable damping heartbeat send failed";return r;}
        r.snapshot=read();r.checked=clock();++r.checks;
        if(cancel()){r.error="D2 startup cancelled";return r;}
        if(r.checked>=deadline){r.error="Enable confirmation deadline expired";return r;}
        r.error=validate(r.snapshot,r.checked);if(!r.error.empty())return r;
        const auto previous=r.confirmed;
        for(size_t i=0;i<N;++i){const auto& a=r.snapshot.joints[i];const auto bit=uint16_t(1U<<i);
            const bool ack=feedback_fresh(a,r.checked)&&enable_feedback_confirmed(a,r.first_sent[i]);
            if((r.confirmed&bit)&&!ack){r.error="Motor lost enable confirmation";return r;}
            if(ack)r.confirmed|=bit;
        }
        if(r.confirmed!=previous)log(N,0,r.confirmed);
        if(r.confirmed==ALL_JOINTS){r.success=true;return r;}
        for(size_t i=0;i<N;++i){const auto&a=r.snapshot.joints[i];
            if(!(r.confirmed&(1U<<i))&&r.attempts[i]<ENABLE_MAX_ATTEMPTS&&
               r.checked-r.last_sent[i]>=ENABLE_RETRY_NS&&feedback_fresh(a,r.checked)&&
               a.stamp>=r.first_sent[i]&&a.flags==0&&a.mode==0)
                if(!send_one(i))return r;
        }
        const auto now=clock();if(now<deadline)sleep(std::min<int64_t>(5'000'000,deadline-now));
    }
}
}
