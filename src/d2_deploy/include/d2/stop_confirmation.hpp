#pragma once
#include "d2/core.hpp"

namespace d2 {
inline constexpr uint16_t ALL_JOINTS=0x0fff;
inline constexpr int64_t STOP_CONFIRM_WAIT_NS=180'000'000;
inline constexpr int64_t STOP_REPLY_WAIT_NS=5'000'000;
inline constexpr int64_t STOP_RETRY_GAP_NS=1'000'000;

inline bool stop_feedback_confirmed(const Sensor& a,int64_t started) {
    return a.mode==0&&a.stamp>=started;
}

struct StopConfirmation {
    bool confirmed=false;
    std::array<Sensor,N> feedback{};
    int64_t started=0,checked=0;
    unsigned checks=0,retries=0;
    uint16_t pending=ALL_JOINTS,accepted=0,send_failed=0;
    uint16_t last_requested=0,last_sent=0;
};

// The first request stops every motor immediately. Only the unconfirmed
// motors are retried, one at a time, with a bounded reply slot and round-robin
// fairness. A missing motor cannot block confirmation of the other motors.
// Unlike pre-enable pose validation, STOP does not require simultaneous
// 20 ms freshness: every reply must belong to this operation and say mode=0.
template<class Read,class SendStop,class Clock,class Sleep>
StopConfirmation confirm_stop(Read read,SendStop send_stop,Clock clock,Sleep sleep) {
    StopConfirmation result;
    result.started=clock();
    const auto deadline=result.started+STOP_CONFIRM_WAIT_NS;
    const auto request=[&](uint16_t mask) {
        result.last_requested=mask;
        result.last_sent=send_stop(mask)&mask;
        result.accepted|=result.last_sent;
        result.send_failed|=uint16_t(mask&~result.last_sent);
    };
    request(ALL_JOINTS);
    auto next_send=clock()+STOP_REPLY_WAIT_NS;
    auto reply_deadline=next_send;
    uint16_t waiting=0;
    size_t cursor=0;
    for(;;) {
        result.feedback=read();result.checked=clock();++result.checks;
        result.pending=uint16_t(ALL_JOINTS&~result.accepted);
        for(size_t i=0;i<N;++i)
            if(!stop_feedback_confirmed(result.feedback[i],result.started)||
                    result.feedback[i].stamp>result.checked)
                result.pending|=uint16_t(1U<<i);
        // A scheduling delay must never extend the total operation deadline.
        if(result.checked>=deadline)return result;
        if(!result.pending) {result.confirmed=true;return result;}
        if(result.checked>=next_send&&
                (!(result.pending&waiting)||result.checked>=reply_deadline)) {
            for(size_t offset=0;offset<N;++offset) {
                const size_t i=(cursor+offset)%N;
                const auto bit=uint16_t(1U<<i);
                if(!(result.pending&bit))continue;
                request(bit);++result.retries;
                waiting=bit;cursor=(i+1)%N;
                const auto sent_at=clock();
                next_send=sent_at+STOP_RETRY_GAP_NS;
                reply_deadline=sent_at+STOP_REPLY_WAIT_NS;
                break;
            }
        }
        const auto now=clock();
        if(now<deadline)sleep(std::min(STOP_RETRY_GAP_NS,deadline-now));
    }
}
} // namespace d2
