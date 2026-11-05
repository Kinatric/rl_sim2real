#pragma once
#include "d2/command_limits.hpp"
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>

namespace d2 {
struct VelocityInput {
    std::array<double,3> velocity{};
    int64_t received_ns=0;
    bool valid=false;
};

// Control-thread owned. Receiving a Twist never changes the FSM or enables navigation.
class Navigation {
    bool enabled_=false,latched_=false;
    int64_t enabled_at_=0,accept_after_=0;
    VelocityInput latest_{};
public:
    static constexpr int64_t timeout_ns=300'000'000;
    bool enabled() const {return enabled_;}
    bool timed_out() const {return latched_;}
    int64_t switched_at() const {return enabled_at_;}
    void receive(const VelocityInput& input) {
        latest_=input;
        for(double v:input.velocity)if(!std::isfinite(v))latest_.valid=false;
    }
    int64_t received_at() const {return latest_.received_ns;}
    void toggle(int64_t now) {
        enabled_=!enabled_;latched_=false;enabled_at_=accept_after_=now;latest_={};
    }
    void disable() {enabled_=false;latched_=false;latest_={};}
    // Flush commands received outside RL; entering RL requires a new command.
    void outside_rl(int64_t now) {accept_after_=now;}
    bool fresh(int64_t now) const {
        return latest_.valid&&latest_.received_ns>accept_after_&&latest_.received_ns<=now&&
               now-latest_.received_ns<=timeout_ns;
    }
    bool expire(int64_t now) {
        if(!enabled_)return false;
        const auto last=latest_.valid&&latest_.received_ns>enabled_at_&&latest_.received_ns<=now?latest_.received_ns:enabled_at_;
        if(now>=last&&now-last>timeout_ns) {enabled_=false;latched_=true;latest_={};return true;}
        return false;
    }
    std::array<double,3> velocity(int64_t now) const {
        if(!enabled_||!fresh(now))return {};
        auto result=latest_.velocity;
        for(size_t i=0;i<3;++i)result[i]=std::clamp(result[i],-COMMAND_VELOCITY_LIMITS[i],COMMAND_VELOCITY_LIMITS[i]);
        return result;
    }
    bool manual_allowed() const {return !enabled_&&!latched_;}
};
} // namespace d2
