#include "d2/startup_feedback.hpp"
#include <functional>
#include <iostream>
#include <limits>
#include <vector>

namespace {
constexpr int64_t MS=1'000'000, EPOCH=1'000'000'000;
int cases=0,checks=0;
void check(bool value,const char* message) {++checks;if(!value)throw std::runtime_error(message);}
struct Reply {size_t joint;int64_t at;};
struct Fixture {
    int64_t now=EPOCH;
    unsigned rounds=0;
    std::array<d2::Mapping,d2::N> mapping{};
    d2::Snapshot state{};
    std::vector<Reply> pending;
    std::vector<int64_t> sends;
    std::function<int(size_t,unsigned)> delay=[](size_t i,unsigned){return 1+int(i%3);};
    std::function<void(d2::Snapshot&)> mutate=[](d2::Snapshot&){};
    std::function<bool()> cancelled=[]{return false;};
    uint16_t send_mask=d2::ALL_JOINTS;
    int64_t read_delay=0,sleep_delay=MS;
    bool require_imu=true;
    Fixture() {
        for(size_t i=0;i<d2::N;++i) {
            auto& m=mapping[i];m.name=d2::JOINT_NAMES[i];m.bus="can"+std::to_string(i/3);m.id=uint8_t(i%3+1);
            m.hard_lower=-1.05;m.hard_upper=1.05;
            state.joints[i]={.107553,0,0,25,0,0,0};
        }
    }
    uint16_t send() {
        sends.push_back(now);++rounds;
        for(size_t i=0;i<d2::N;++i) {
            // Exercise the real command encoder; this fixture can only STOP.
            auto frame=robstride::stop(mapping[i].id,0);
            check((frame.id>>24)==4&&frame.size==8,"refresh sent a non-STOP command");
            const int wait=delay(i,rounds);
            if(wait>=0&&(send_mask&(1U<<i)))pending.push_back({i,now+wait*MS});
        }
        return send_mask;
    }
    d2::Snapshot read() {
        now+=read_delay;
        for(auto it=pending.begin();it!=pending.end();) {
            if(it->at>now){++it;continue;}
            state.joints[it->joint].stamp=std::max(state.joints[it->joint].stamp,it->at);
            it=pending.erase(it);
        }
        state.imu_connected=true;state.imu_stamp=state.imu_receipt_ns=now;
        auto result=state;mutate(result);return result;
    }
    d2::StartupFeedbackResult run(const char* name) {
        auto result=d2::collect_startup_feedback(mapping,120,.785,require_imu,
            [&]{return read();},[&]{return send();},[&]{return now;},[&]{now+=sleep_delay;},[&]{return cancelled();});
        for(size_t i=1;i<sends.size();++i)
            check(sends[i]-sends[i-1]>=d2::STARTUP_FEEDBACK_REFRESH_NS,"refresh flood/catch-up burst");
        if(result.status==d2::StartupFeedbackStatus::ready) {
            check(d2::startup_feedback_pending(result.snapshot,result.started,result.checked)==0,"ready contains stale/missing/nonstopped feedback");
            check(d2::stopped_startup_error(result.snapshot,mapping,result.checked,120,.785,require_imu).empty(),"ready bypassed health guard");
        }
        std::cout<<name<<": status="<<int(result.status)<<" rounds="<<result.rounds
            <<" elapsed_ms="<<double(now-EPOCH)/MS<<" error="<<result.error<<'\n';
        ++cases;return result;
    }
};
using Status=d2::StartupFeedbackStatus;
}
int main() {
    try {
        {
            Fixture f;const auto r=f.run("normal");
            check(r.status==Status::ready&&f.now==EPOCH+3*MS&&r.rounds==1,"normal startup regressed");
        }
        for(int delay:{25,65,125}) {
            Fixture f;f.delay=[=](size_t i,unsigned){return i==11?delay:1;};
            const auto r=f.run(("slow_motor_"+std::to_string(delay)+"ms").c_str());
            check(r.status==Status::ready&&f.now==EPOCH+delay*MS,"late reply was not refreshed");
            check(r.checked-r.snapshot.joints[0].stamp<=5*MS,"early motor was not refreshed");
            check(f.sends.back()<r.checked,"redundant STOP queued immediately before ENABLE handoff");
        }
        {
            // Same arrival spread as the original race: STOP ack succeeds,
            // but the earliest reply is already too old for pre-enable.
            Fixture f;f.delay=[](size_t i,unsigned){return i==11?25:1;};f.send();f.now+=25*MS;
            auto s=f.read();
            for(const auto& a:s.joints)check(d2::stop_feedback_confirmed(a,EPOCH),"old STOP criteria changed");
            check(d2::stopped_startup_error(s,f.mapping,f.now,120,.785).find("stale_feedback")!=std::string::npos,
                "original 24ms-old reply not rejected");++cases;
        }
        for(bool missing:{false,true}) {
            Fixture f;
            f.delay=[=](size_t i,unsigned round){return i==11?(missing?-1:65):(missing||round==1?1:-1);};
            const auto r=f.run(missing?"missing_motor":"one_shot_early_replies");
            check(r.status==Status::timeout&&f.now==EPOCH+d2::STARTUP_FEEDBACK_WAIT_NS,"missing/old feedback escaped deadline");
            check(r.rounds==36&&r.first_pending_checked>0,"timeout evidence/round count missing");
        }
        for(bool future:{false,true}) {
            Fixture f;f.mutate=[=](d2::Snapshot& s){s.joints[0].stamp=future?EPOCH+1'000*MS:EPOCH-1;};
            check(f.run(future?"future_stamp":"previous_request_stamp").status==Status::timeout,"invalid timestamp accepted");
        }
        {
            Fixture f;f.mutate=[](d2::Snapshot& s){s.joints[0].mode=2;};
            check(f.run("not_stopped").status==Status::timeout,"running motor accepted");
        }
        const std::vector<std::pair<const char*,std::function<void(d2::Snapshot&)>>> invalid{
            {"not_stationary",[](d2::Snapshot& s){s.joints[0].dq=.6;}},
            {"motor_fault",[](d2::Snapshot& s){s.joints[0].flags=4;}},
            {"temperature_invalid",[](d2::Snapshot& s){s.joints[0].temperature=120;}},
            {"position_out_of_bounds",[](d2::Snapshot& s){s.joints[0].q=1.06;}},
            {"position_out_of_bounds",[](d2::Snapshot& s){s.joints[0].q=std::numeric_limits<double>::quiet_NaN();}},
            {"not_stationary",[](d2::Snapshot& s){s.joints[0].dq=std::numeric_limits<double>::infinity();}},
            {"temperature_invalid",[](d2::Snapshot& s){s.joints[0].temperature=std::numeric_limits<double>::quiet_NaN();}},
            {"CAN/IMU freshness",[](d2::Snapshot& s){s.imu_stamp-=21*MS;}},
            {"CAN/IMU freshness",[](d2::Snapshot& s){s.imu_receipt_ns-=21*MS;}},
            {"quaternion",[](d2::Snapshot& s){s.quaternion[0]=0;}},
            {"body tilt",[](d2::Snapshot& s){s.quaternion={.7071067811865476,.7071067811865476,0,0};}},
            {"CAN transport",[](d2::Snapshot& s){s.transport_ok=false;}}
        };
        for(const auto& item:invalid) {
            Fixture f;f.mutate=item.second;const auto r=f.run(item.first);
            check(r.status==Status::invalid&&r.error.find(item.first)!=std::string::npos,"health guard removed or diagnosis incorrect");
        }
        {
            Fixture f;f.require_imu=false;f.mutate=[](d2::Snapshot& s){s.imu_connected=false;};
            check(f.run("stand_without_imu").status==Status::ready,"stand now requires IMU");
        }
        {
            Fixture f;f.send_mask=0x07ff;const auto r=f.run("send_failed");
            check(r.status==Status::send_failed&&r.sent==0x07ff&&r.rounds==1,"transmit failure hidden");
        }
        for(int delay:{0,7}) {
            Fixture f;f.delay=[](size_t,unsigned){return -1;};f.cancelled=[&]{return f.now>=EPOCH+delay*MS;};
            const auto r=f.run(delay?"cancel_during_wait":"cancel_before_stop");
            check(r.status==Status::cancelled&&f.now==EPOCH+delay*MS,"cancellation delayed");
            check(f.rounds==(delay?2u:0u),"STOP sent after cancellation");
        }
        {
            Fixture f;f.sleep_delay=25*MS;
            check(f.run("main_thread_scheduling_delay").status==Status::timeout,"old cached frame accepted after scheduling delay");
        }
        {
            Fixture f;f.read_delay=180*MS;
            check(f.run("deadline_during_snapshot").status==Status::timeout,"slow snapshot bypassed total deadline");
        }
        {
            Fixture f;const auto r=f.run("handoff_delay");
            const auto error=d2::startup_handoff_error(r.snapshot,f.mapping,r.started,r.checked+25*MS,120,.785,true);
            check(error.find("stale_feedback")!=std::string::npos&&error.find("age_ms=27")!=std::string::npos,
                "handoff guard accepted stale snapshot or omitted actual age");
            check(error.find("dq=0")!=std::string::npos&&error.find("mode=0")!=std::string::npos&&error.find("fault=0x0")!=std::string::npos,
                "handoff failure diagnostics incomplete");
            check(d2::feedback_fresh(r.snapshot.joints[0],r.snapshot.joints[0].stamp+20*MS),"20ms boundary tightened");
            check(!d2::feedback_fresh(r.snapshot.joints[0],r.snapshot.joints[0].stamp+20*MS+1),"20ms boundary relaxed");
            check(d2::startup_handoff_error(r.snapshot,f.mapping,r.started,r.checked,120,.785,true).empty(),"valid handoff rejected");
            check(d2::startup_handoff_error(r.snapshot,f.mapping,r.checked,r.checked,120,.785,true).find("predates")!=std::string::npos,
                "handoff accepted feedback from an older request");
            check(d2::startup_handoff_error(r.snapshot,f.mapping,r.checked-180*MS,r.checked,120,.785,true).find("deadline")!=std::string::npos,
                "handoff resumed beyond refresh deadline");
        }
        std::cout<<"PASS "<<cases<<" scenarios; "<<checks<<" checks; fake clock/STOP only, no hardware opened\n";
    } catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}
}
