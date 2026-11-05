#pragma once
#include <algorithm>
#include <cmath>

namespace d2 {
// Verified GetDown for battery and Select exits. Manual B retains its original timing.
struct BatteryLieGate {
    bool enabled=false,verified=false,completed=false,failed=false;
    double joint_error=.15,joint_speed=.5,settle_seconds=.2,timeout_seconds=2;
    double freeze_at=0,settled_since=-1,release_at=-1,effective_elapsed=0;
    template<class Settings> void configure_and_arm(const Settings& s,double descent,double hold,double elapsed) {
        if(enabled)return; // Battery, SA and input timeout share one trajectory.
        joint_error=s.joint_error_rad;joint_speed=s.joint_speed_rad_s;
        settle_seconds=s.settle_seconds;timeout_seconds=s.settle_timeout_seconds;
        arm(descent,hold,elapsed);
    }
    void arm(double descent,double hold,double existing_elapsed=0) {
        enabled=true;verified=completed=failed=false;settled_since=release_at=-1;
        // If B was already unloading, pause at its current gain; never increase
        // gains or restart the trajectory when the battery latch arrives.
        freeze_at=std::max(descent+hold,existing_elapsed);
    }
    template<class Pose> void update(double now,double elapsed,double descent,
                                    const Pose& q,const Pose& dq,const Pose& goal) {
        if(!enabled||failed)return;
        effective_elapsed=std::min(elapsed,freeze_at);
        if(verified){effective_elapsed=freeze_at+now-release_at;return;}
        if(elapsed<descent)return;
        bool settled=true;
        for(size_t i=0;i<q.size();++i)
            settled=settled&&std::isfinite(q[i])&&std::isfinite(dq[i])&&
                std::abs(q[i]-goal[i])<=joint_error&&std::abs(dq[i])<=joint_speed;
        if(!settled)settled_since=-1;
        else if(settled_since<0)settled_since=now;
        if(settled_since>=0&&now-settled_since+1e-9>=settle_seconds) {
            verified=true;release_at=now;
        } else if(elapsed-descent+1e-9>=timeout_seconds)failed=true;
    }
};
} // namespace d2
