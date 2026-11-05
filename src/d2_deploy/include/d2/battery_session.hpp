#pragma once
#include "d2/battery_guard.hpp"
#include "d2/ros_interface.hpp"
#include "d2_sim_fsm.hpp"
#include <chrono>
#include <functional>
#include <sstream>
#include <thread>

namespace d2 {
// One instance per motion process. All methods run on its main/control thread.
class BatterySession {
    BatteryGuard guard_;
    RosInterface* ros_;
    std::function<void(const char*,const std::string&)> sink_;
    bool running_=false,started_=false,passive_exit_=false,completed_=false,last_fresh_=false;
    int64_t triggered_ns_=0;
    const char* phase_="startup";
public:
    BatterySession(const BatterySettings& settings,RosInterface* ros,
                   std::function<void(const char*,const std::string&)> sink)
        :guard_(settings),ros_(ros),sink_(std::move(sink)) {
        if(settings.enabled&&!ros_)throw std::runtime_error("Battery protection requires --ros; no motor enabled");
        if(!settings.enabled)phase_="disabled";
    }
    void poll(int64_t now) {
        if(!guard_.settings().enabled)return;
        BatteryInput input;
        if(ros_->take_battery(input)) {now=now_ns();guard_.observe(input,now);}
        guard_.tick(now);
        const bool fresh=guard_.fresh(now);
        if(running_&&fresh!=last_fresh_)
            sink_(fresh?"INFO":"WARNING",fresh?"Battery data recovered":
                "Battery data unavailable/stale; warning only, motion continues unless low SOC was already latched");
        last_fresh_=fresh;
        ros_->battery_status(status(now));
    }
    template<class Cancel> void wait_ready(Cancel cancelled) {
        if(!guard_.settings().enabled)return;
        sink_("INFO","Battery start gate: waiting for "+std::to_string(guard_.settings().confirm_samples)+
            " fresh samples >= "+std::to_string(100*guard_.settings().start_percentage)+"%; no motor enabled");
        const auto began=now_ns();
        while(true) {
            const auto now=now_ns();poll(now);
            if(cancelled()||!ros_->healthy())throw std::runtime_error("Battery startup wait cancelled");
            if(guard_.startup_ready(now)){sink_("INFO","Battery start gate ready");return;}
            if(double(now-began)/1e9>=guard_.settings().startup_seconds)
                throw std::runtime_error("Battery start gate rejected: missing, stale, invalid or below restart SOC; no motor enabled");
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    }
    void require_start_ready() {
        const auto now=now_ns();poll(now);
        if(!guard_.startup_ready(now))throw std::runtime_error("Battery start gate lost during preparation; cancelling motor enable");
    }
    void arm(){guard_.arm();running_=true;phase_=guard_.settings().enabled?"monitoring":"disabled";}
    bool latched() const{return guard_.latched();}
    bool allow_key(char key) const{return !latched()||key=='P'||key=='p'||key=='x'||key==27;}
    bool begin(d2_sim::Context& c,int64_t now) {
        if(!latched()||started_)return false;
        started_=true;triggered_ns_=now;passive_exit_=c.state()=="Passive";
        sink_("WARNING","Low battery latched: new motion blocked; controlled lie-down then STOP and exit");
        if(passive_exit_){phase_="passive_exit_no_lie";return true;}
        if(c.config.lie.v3())c.lie.intent(c.now,4);
        if(c.config.lie.adaptive()){phase_="braking";return true;}
        const auto& s=guard_.settings();
        auto& gate=c.battery_lie;
        // A Select exit may already be settling/unloading; never re-arm it.
        gate.configure_and_arm(s,c.config.lie_seconds,c.config.lie_hold_seconds,c.state()=="GetDown"?c.now-c.began:0);
        phase_="braking";return true;
    }
    bool advance(const d2_sim::Context& c,int64_t now) {
        if(!started_)return false;
        if(passive_exit_)return true;
        if(c.battery_lie.failed)throw std::runtime_error(c.config.lie.simple()?
            "Battery lie-down aborted: "+c.lie.result_reason:"Battery lie-down joint settling timeout");
        if(c.battery_lie.completed) {
            if(!completed_)sink_("INFO",c.config.lie.simple()?
                "Battery lie-down completed: trajectory and unloading commands sent; STOP next":
                "Battery lie-down completed: joint settling and unloading confirmed; STOP next");
            completed_=true;phase_="lie_complete";return true;
        }
        if(c.state()=="Passive")throw std::runtime_error("Battery lie-down interrupted before verified completion");
        if(c.config.lie.v3())c.lie.check_timeout(c.now,c.config.lie);
        if(!c.config.lie.v3()&&double(now-triggered_ns_)/1e9>=guard_.settings().lie_timeout_seconds)
            throw std::runtime_error("Battery controlled exit exceeded lie timeout");
        phase_=c.config.lie.adaptive()?c.lie.phase:c.state()=="GetDown"?(c.battery_lie.verified?"unloading":
            c.now-c.began>=c.config.lie_seconds?"settling":"lowering"):
            c.state()=="ReturnStand"?"return_stand":"braking";
        return false;
    }
    void fault_hold(){phase_="fault_hold";completed_=false;}
    void finishing(bool success) {if(latched()&&success&&completed_)phase_="stopped_after_lie";else if(latched()&&!success)phase_="cleanup_failed";}
    BatteryStatus status(int64_t now) const {
        auto value=guard_.status(now);value.phase=phase_;value.lie_completed=completed_;return value;
    }
    std::string report() const {
        const auto b=status(now_ns());std::ostringstream out;
        out<<" battery_phase="<<b.phase<<" battery_soc="<<b.percentage<<" battery_age_s="<<b.age_seconds
           <<" low_battery_latched="<<b.latched<<" lie_completed="<<b.lie_completed
           <<" battery_reason="<<(b.latched?"confirmed_low_soc":"none");
        return out.str();
    }
};
} // namespace d2
