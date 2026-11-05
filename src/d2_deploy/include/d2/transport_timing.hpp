#pragma once
#include "d2/core.hpp"
#include <linux/can.h>
#include <linux/can/error.h>
#include <cstdint>
#include <cstdlib>

namespace d2 {
// SO_TIMESTAMPNS is CLOCK_REALTIME at kernel reception, not MCU/CAN wire time.
// Convert by the current clock offset only while that offset is continuous.
class KernelTimestampMapper {
    bool initialized_=false;
    int64_t offset_=0, quarantine_until_=0;
public:
    bool map(int64_t kernel_real,int64_t real_now,int64_t mono_now,int64_t& stamp) {
        const int64_t offset=real_now-mono_now;
        if(initialized_&&std::llabs(offset-offset_)>1'000'000)
            quarantine_until_=mono_now+FEEDBACK_TIMEOUT_NS;
        initialized_=true;offset_=offset;
        if(mono_now<quarantine_until_||kernel_real<=0||kernel_real>real_now) return false;
        const int64_t age=real_now-kernel_real;
        if(age>FEEDBACK_TIMEOUT_NS||age>mono_now) return false;
        stamp=mono_now-age;
        return true;
    }
};

inline bool fatal_can_error(canid_t id) {
    return (id&CAN_ERR_FLAG)&&(id&(CAN_ERR_BUSOFF|CAN_ERR_TX_TIMEOUT));
}

// Preserve phase, but never replay missed slots in a tight transmit burst.
inline int64_t next_motor_deadline(int64_t previous,int64_t now,int64_t period,uint64_t& skipped) {
    int64_t next=previous+period;
    if(next<=now) {
        const auto missed=uint64_t((now-next)/period)+1;
        skipped+=missed;next+=int64_t(missed)*period;
    }
    return next;
}

inline int64_t maximum_feedback_age(const Snapshot& s,int64_t now) {
    int64_t oldest=std::min(s.imu_stamp,s.imu_receipt_ns);
    for(const auto& joint:s.joints)oldest=std::min(oldest,joint.stamp);
    return now-oldest;
}
} // namespace d2
