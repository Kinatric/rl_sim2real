#pragma once
#include "d2/literadio4_protocol.hpp"
#include "d2/velocity_control.hpp"

namespace d2::literadio4 {
inline int signed_axis(uint16_t raw) {return 2*int(raw)-32767;}
inline bool neutral(const Report& r,double deadzone) {
    for(unsigned index:{0U,1U,5U})if(rescale_axis(signed_axis(r.axes[index]),deadzone)!=0)return false;
    return true;
}
inline bool startup_safe(const Report& r) {
    return r.axes[7]==0&&!r.damping()&&!(r.buttons&3);
}
class Mapping {
    VelocitySettings settings_;
    bool seen_=false,chord_armed_=false;
    int64_t startup_since_=0;
public:
    Report report{};
    bool ready=false;
    int64_t neutral_since=0;
    explicit Mapping(VelocitySettings settings={}):settings_(settings){settings_.validate();}
    bool velocity_neutral() const {return neutral(report,settings_.deadzone);}
    bool startup_safe() const {
        return literadio4::startup_safe(report);
    }
    char accept(const Report& next,int64_t now) {
        const Report previous=report;const bool initialized=seen_;report=next;seen_=true;
        if(velocity_neutral()){if(!neutral_since)neutral_since=now;}else neutral_since=0;
        if(!ready) {
            if(startup_safe()){if(!startup_since_)startup_since_=now;}else startup_since_=0;
            if(startup_since_&&now-startup_since_>=int64_t(settings_.neutral_seconds*1e9))ready=true;
            chord_armed_=ready&&!(report.buttons&3);
            return 0; // First reports and startup switch positions are never commands.
        }
        if(report.damping()) {
            chord_armed_=false;
            return !previous.damping()?'P':0;
        }
        if(!(report.buttons&3))chord_armed_=true;
        char key=0;
        if(chord_armed_&&(report.buttons&3)==3) {
            chord_armed_=false;
            if(report.stand()&&neutral_since&&now-neutral_since>=int64_t(settings_.neutral_seconds*1e9))key='1';
        }
        if(initialized&&previous.axes[7]==32767&&report.axes[7]==0)return '9';
        if(initialized&&previous.axes[7]==0&&report.axes[7]==32767)return '0';
        return key;
    }
    std::array<double,3> velocity() const {
        if(!ready||report.damping())return {};
        return {COMMAND_VELOCITY_LIMITS[0]*shape_joystick_axis(signed_axis(report.axes[1]),settings_.deadzone,settings_.joystick_expo[0]),
               -COMMAND_VELOCITY_LIMITS[1]*shape_joystick_axis(signed_axis(report.axes[5]),settings_.deadzone,settings_.joystick_expo[1]),
               -COMMAND_VELOCITY_LIMITS[2]*shape_joystick_axis(signed_axis(report.axes[0]),settings_.deadzone,settings_.joystick_expo[2])};
    }
};
// Stand must have been observed before the combination edge. No pending RL request.
class RLGate {
    int64_t stand_since_=0;
public:
    void state(const std::string& state,int64_t now) {
        if(state!="Stand")stand_since_=0;
        else if(!stand_since_)stand_since_=now;
    }
    bool allow(int64_t edge)const{return stand_since_&&edge>=stand_since_;}
};
} // namespace d2::literadio4
