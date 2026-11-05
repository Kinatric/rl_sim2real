#pragma once
#include "d2/stop_confirmation.hpp"

namespace d2 {
// Startup-only polling. Shutdown STOP acknowledgement does not require a
// simultaneous fresh pose and deliberately keeps its separate retry policy.
inline constexpr int64_t STARTUP_FEEDBACK_WAIT_NS=180'000'000;
inline constexpr int64_t STARTUP_FEEDBACK_REFRESH_NS=5'000'000;
inline uint16_t startup_feedback_pending(const Snapshot& s,int64_t started,int64_t checked) {
    uint16_t pending=0;
    for(size_t i=0;i<N;++i)
        if(!stop_feedback_confirmed(s.joints[i],started)||!feedback_fresh(s.joints[i],checked))
            pending|=uint16_t(1U<<i);
    return pending;
}
inline std::string startup_handoff_error(const Snapshot& s,const std::array<Mapping,N>& mappings,
        int64_t started,int64_t checked,double temperature_limit,double tilt_limit,bool require_imu) {
    const auto error=stopped_startup_error(s,mappings,checked,temperature_limit,tilt_limit,require_imu);
    if(!error.empty())return error;
    if(startup_feedback_pending(s,started,checked))return "Pre-enable feedback predates STOP refresh request";
    if(checked-started>=STARTUP_FEEDBACK_WAIT_NS)return "Pre-enable feedback refresh deadline expired before ENABLE";
    return {};
}
enum class StartupFeedbackStatus {ready,timeout,cancelled,send_failed,invalid};
struct StartupFeedbackResult {
    StartupFeedbackStatus status=StartupFeedbackStatus::timeout;
    Snapshot snapshot{},first_pending_snapshot{};
    int64_t started=0,checked=0,first_pending_checked=0;
    unsigned rounds=0,checks=0;
    uint16_t sent=0;
    std::string error;
};

// Injected I/O and clock keep the production wait loop testable without CAN,
// threads or wall-clock sleeps. No ENABLE or parameter write occurs here.
template<class Read,class SendStop,class Clock,class Sleep,class Cancelled>
StartupFeedbackResult collect_startup_feedback(const std::array<Mapping,N>& mappings,
        double temperature_limit,double tilt_limit,bool require_imu,
        Read read,SendStop send_stop,Clock clock,Sleep sleep,Cancelled cancelled) {
    StartupFeedbackResult result;
    result.started=clock();
    auto next_request=result.started;
    const auto deadline=result.started+STARTUP_FEEDBACK_WAIT_NS;
    const auto refresh=[&] {
        result.sent=send_stop();++result.rounds;
        // Do not catch up missed slots by flooding STOP frames.
        next_request=clock()+STARTUP_FEEDBACK_REFRESH_NS;
        if(result.sent==ALL_JOINTS)return true;
        result.snapshot=read();result.checked=clock();
        result.status=StartupFeedbackStatus::send_failed;
        result.error="Pre-enable STOP refresh transmission failed";return false;
    };
    for(;;) {
        if(cancelled()) {result.status=StartupFeedbackStatus::cancelled;return result;}
        auto now=clock();
        if(now>=deadline) {
            result.snapshot=read();result.checked=clock();
            result.error="Pre-enable feedback refresh timed out";return result;
        }
        if(!result.rounds&&!refresh())return result;
        result.snapshot=read();result.checked=clock();++result.checks;
        if(result.checked>=deadline) {
            result.error="Pre-enable feedback refresh timed out";return result;
        }
        if(!result.snapshot.transport_ok) {
            result.status=StartupFeedbackStatus::invalid;
            result.error="Pre-enable CAN transport check failed";return result;
        }
        if(startup_feedback_pending(result.snapshot,result.started,result.checked)==0) {
            result.error=stopped_startup_error(result.snapshot,mappings,result.checked,
                temperature_limit,tilt_limit,require_imu);
            result.status=result.error.empty()?StartupFeedbackStatus::ready:StartupFeedbackStatus::invalid;
            return result;
        }
        if(!result.first_pending_checked) {
            result.first_pending_snapshot=result.snapshot;
            result.first_pending_checked=result.checked;
        }
        // Inspect arriving replies before a scheduled refresh. Once ready,
        // do not queue a gratuitous STOP batch immediately ahead of ENABLE.
        if(result.checked>=next_request) {
            if(cancelled()) {result.status=StartupFeedbackStatus::cancelled;return result;}
            if(!refresh())return result;
        }
        sleep();
    }
}
} // namespace d2
