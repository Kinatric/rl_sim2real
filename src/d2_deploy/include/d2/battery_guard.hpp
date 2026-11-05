#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <string>

namespace d2 {
struct BatterySettings {
    bool enabled=true;
    std::string topic="/battery/state";
    double stop_percentage=.05,start_percentage=.08;
    unsigned confirm_samples=2;
    double stale_seconds=3,startup_seconds=5,lie_timeout_seconds=12;
    double joint_error_rad=.15,joint_speed_rad_s=.5,settle_seconds=.2,settle_timeout_seconds=2;
    void validate() const {
        const auto positive=[](double x){return std::isfinite(x)&&x>0;};
        if(topic.empty()||topic.front()!='/'||!std::isfinite(stop_percentage)||
           !std::isfinite(start_percentage)||stop_percentage<0||start_percentage<=stop_percentage||
           start_percentage>1||confirm_samples<2||confirm_samples>100||
           !positive(stale_seconds)||!positive(startup_seconds)||!positive(lie_timeout_seconds)||
           !positive(joint_error_rad)||!positive(joint_speed_rad_s)||!positive(settle_seconds)||
           !positive(settle_timeout_seconds)||settle_seconds>settle_timeout_seconds)
            throw std::runtime_error("Invalid battery_protection configuration");
    }
};

// Receipt time is monotonic. Source age is measured against the ROS clock once,
// at receipt, so repeated or delayed messages cannot renew the freshness lease.
struct BatteryInput {
    uint64_t sequence=0;
    int64_t stamp_ns=0,received_ns=0,source_age_ns=0;
    float percentage=std::numeric_limits<float>::quiet_NaN();
    bool present=false;
};
struct BatteryStatus {
    double percentage=std::numeric_limits<double>::quiet_NaN(),age_seconds=-1;
    bool enabled=false,fresh=false,latched=false,lie_completed=false;
    const char* phase="disabled";
};

// Single consumer, no ROS dependency, no allocation in sample processing.
class BatteryGuard {
    BatterySettings settings_;
    BatteryInput latest_{};
    uint64_t sequence_=0;
    int64_t last_stamp_=0;
    unsigned low_=0,start_=0;
    bool valid_=false,armed_=false,latched_=false;
public:
    explicit BatteryGuard(BatterySettings settings={}):settings_(std::move(settings)){settings_.validate();}
    const BatterySettings& settings() const{return settings_;}
    double age(int64_t now) const {
        if(!latest_.received_ns||now<latest_.received_ns)return -1;
        return double(latest_.source_age_ns+now-latest_.received_ns)/1e9;
    }
    bool fresh(int64_t now) const {
        const auto seconds=age(now);
        return valid_&&seconds>=0&&seconds<=settings_.stale_seconds;
    }
    void tick(int64_t now) {if(!fresh(now))low_=start_=0;}
    void observe(const BatteryInput& input,int64_t now) {
        tick(now);
        if(input.sequence<=sequence_)return;
        // Latest-value transport may coalesce a burst. Never infer consecutive
        // good/low samples across an unseen message (which could be invalid).
        if(sequence_&&input.sequence!=sequence_+1)low_=start_=0;
        sequence_=input.sequence;
        const bool candidate=input.present&&std::isfinite(input.percentage)&&input.percentage>=0&&
            input.percentage<=1&&input.stamp_ns>0&&input.received_ns>0&&
            input.received_ns<=now&&input.source_age_ns>=0&&
            double(input.source_age_ns+now-input.received_ns)/1e9<=settings_.stale_seconds;
        if(!candidate) {latest_=input;valid_=false;low_=start_=0;return;}
        if(input.stamp_ns<=last_stamp_)return;
        latest_=input;last_stamp_=input.stamp_ns;valid_=true;
        if(!fresh(now)){low_=start_=0;return;}
        // BatteryState uses float32: compare with representable boundaries so
        // exactly 5% and exactly 8% have the intended inclusive semantics.
        low_=input.percentage<=static_cast<float>(settings_.stop_percentage)?std::min(low_+1,settings_.confirm_samples):0;
        start_=input.percentage>=static_cast<float>(settings_.start_percentage)?std::min(start_+1,settings_.confirm_samples):0;
        if(settings_.enabled&&armed_&&low_>=settings_.confirm_samples)latched_=true;
    }
    bool startup_ready(int64_t now) const {return !settings_.enabled||(fresh(now)&&start_>=settings_.confirm_samples);}
    void arm(){armed_=true;low_=0;}
    bool latched() const{return latched_;}
    BatteryStatus status(int64_t now) const {
        return {latest_.percentage,age(now),settings_.enabled,fresh(now),latched_,false,
            !settings_.enabled?"disabled":!armed_?"startup":latched_?"stopping":"monitoring"};
    }
};
} // namespace d2
