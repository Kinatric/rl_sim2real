#pragma once
#include "d2/navigation.hpp"
#include "d2/velocity_control.hpp"

namespace d2 {
struct ManualVelocity {
    std::array<double,3> velocity{};
    int64_t stamp=0;
    bool ready=false,neutral=false;
};
class NeutralGate {
    int64_t after_=0,since_=0,last_=0;
    bool armed_=false;
public:
    void reset(int64_t now) {after_=now;since_=last_=0;armed_=false;}
    bool armed() const {return armed_;}
    bool observe(const ManualVelocity& sample,int64_t now,double seconds) {
        if(armed_)return true;
        if(!sample.ready||sample.stamp<=after_||sample.stamp>now||now-sample.stamp>100'000'000) {
            since_=0;return false;
        }
        if(sample.stamp==last_)return false;
        if(last_&&sample.stamp-last_>100'000'000)since_=0;
        last_=sample.stamp;
        if(!sample.neutral){since_=0;return false;}
        if(!since_)since_=sample.stamp;
        armed_=sample.stamp-since_+1>=int64_t(std::llround(seconds*1e9));
        return armed_;
    }
};

// Shared by the hardware loop and pure simulator, with injectable input time.
// Navigation and manual inputs select a target; only CommandRamp shapes it.
class VelocityInputs {
    CommandRamp& ramp_;
    std::string state_;
    int64_t accept_after_=0;
    bool switching_=false;
public:
    Navigation navigation;
    NeutralGate neutral;
    bool joystick_enabled=false;
    int64_t input_stamp=0;
    const char* stop_reason="startup";
    explicit VelocityInputs(CommandRamp& ramp):ramp_(ramp){}
    const char* source() const {return navigation.enabled()?"navigation":navigation.timed_out()?"navigation_timeout":joystick_enabled?"joystick":"keyboard";}
    const char* gate() const {return switching_?"source_switch":joystick_enabled&&!navigation.enabled()&&!neutral.armed()?"await_neutral":"ready";}
    void reset(int64_t now=0) {
        navigation.disable();neutral.reset(now);accept_after_=now;switching_=false;
        input_stamp=0;state_.clear();stop_reason="startup";
    }
    void sync_state(const std::string& state,int64_t now) {
        if(state==state_)return;
        state_=state;
        if(state=="Warmup"||!policy_state(state)) {
            ramp_.clear();accept_after_=now;neutral.reset(now);
        }
        if(state=="RL") {accept_after_=now;neutral.reset(now);navigation.outside_rl(now);}
    }
    char key(char k,const std::string& state,int64_t now,bool navigation_available=true) {
        sync_state(state,now);
        if(k=='P'||k=='p') {
            navigation.disable();switching_=false;neutral.reset(now);accept_after_=now;
            input_stamp=now;stop_reason="damping";return ramp_.key('P',state);
        }
        if(k=='N'||k=='n') {
            if(!navigation_available||ramp_.destination)return 0;
            navigation.toggle(now);ramp_.requested.fill(0);switching_=true;
            accept_after_=now;neutral.reset(now);input_stamp=now;stop_reason="source_switch";return 0;
        }
        if(k=='0'||k=='9') {
            input_stamp=now;stop_reason=k=='0'?"stand":"lie";
            return ramp_.key(k,state);
        }
        if(k=='1')return ramp_.key(k,state);
        if(!navigation.manual_allowed()||switching_||joystick_enabled||ramp_.destination)return 0;
        input_stamp=now;stop_reason=k==' '?"release":"none";
        return ramp_.key(k,state);
    }
    // Returns true on the single timeout edge, for reporting by the caller.
    bool update(const std::string& state,int64_t now,const ManualVelocity& sample={}) {
        sync_state(state,now);
        if(state!="RL")navigation.outside_rl(now);
        const bool expired=navigation.expire(now);
        if(expired) {
            ramp_.requested.fill(0);stop_reason="navigation_timeout";
            if(policy_state(state)&&!ramp_.destination)ramp_.key('0',state);
        }
        if(ramp_.destination){ramp_.requested.fill(0);return expired;}
        if(switching_) {
            ramp_.requested.fill(0);
            if(ramp_.zero()) {
                switching_=false;accept_after_=now;neutral.reset(now);
                // Discard inputs received during the braking interval too.
                navigation.outside_rl(now);
            }
            return expired;
        }
        if(navigation.enabled()) {
            ramp_.joystick(navigation.velocity(now),state);
            input_stamp=navigation.received_at();
            stop_reason=ramp_.requested==std::array<double,3>{}?"navigation_zero":"none";
        }else if(navigation.timed_out())ramp_.requested.fill(0);
        else if(joystick_enabled) {
            input_stamp=sample.stamp;
            const bool accepted=state=="RL"&&neutral.observe(sample,now,ramp_.settings.neutral_seconds);
            const bool fresh=sample.ready&&sample.stamp>accept_after_&&sample.stamp<=now&&now-sample.stamp<=100'000'000;
            ramp_.joystick(accepted&&fresh?sample.velocity:std::array<double,3>{},state);
            stop_reason=!accepted?"await_neutral":!fresh?"stale_manual":ramp_.requested==std::array<double,3>{}?"release":"none";
        }
        return expired;
    }
};
} // namespace d2
