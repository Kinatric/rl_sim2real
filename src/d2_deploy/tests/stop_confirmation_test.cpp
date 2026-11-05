#include "d2/stop_confirmation.hpp"
#include <functional>
#include <iostream>
#include <vector>

namespace {
constexpr int64_t MS=1'000'000,EPOCH=1'000'000'000;
int cases=0,checks=0;
void check(bool ok,const char* message) {++checks;if(!ok)throw std::runtime_error(message);}
struct Request {int64_t at;uint16_t mask;};
struct Reply {int64_t at;size_t joint;};
struct Fixture {
    int64_t now=EPOCH,read_delay=0,sleep_delay=0;
    std::array<d2::Sensor,d2::N> feedback{};
    std::vector<Request> requests;
    std::vector<Reply> replies;
    std::function<int(size_t,uint16_t)> delay=[](size_t,uint16_t){return 1;};
    std::function<void(std::array<d2::Sensor,d2::N>&)> mutate=[](auto&){};
    std::function<uint16_t(uint16_t)> accepted=[](uint16_t mask){return mask;};
    uint16_t send(uint16_t mask) {
        requests.push_back({now,mask});
        const auto sent=accepted(mask);
        for(size_t i=0;i<d2::N;++i)if(mask&(1U<<i)) {
            const auto f=robstride::stop(uint8_t(i%3+1),0);
            check((f.id>>24)==4&&f.data==std::array<uint8_t,8>{},"non-STOP frame");
            const auto wait=delay(i,mask);
            if(wait>=0&&(sent&(1U<<i)))replies.push_back({now+wait*MS,i});
        }
        return sent;
    }
    auto read() {
        now+=read_delay;
        for(auto it=replies.begin();it!=replies.end();) {
            if(it->at>now){++it;continue;}
            feedback[it->joint].stamp=std::max(feedback[it->joint].stamp,it->at);
            it=replies.erase(it);
        }
        auto value=feedback;mutate(value);return value;
    }
    auto run(const char* label) {
        const size_t first=requests.size();const auto start=now;
        auto r=d2::confirm_stop([&]{return read();},[&](uint16_t mask){return send(mask);},
            [&]{return now;},[&](int64_t ns){now+=std::max(ns,sleep_delay);});
        check(requests[first].at==start&&requests[first].mask==d2::ALL_JOINTS,"initial full STOP delayed/replaced");
        for(size_t i=first+1;i<requests.size();++i) {
            check(requests[i].mask&&(requests[i].mask&(requests[i].mask-1))==0,"retry is not individual");
            check(requests[i].at-requests[i-1].at>=d2::STOP_RETRY_GAP_NS,"retry flood");
            check(requests[i].at<start+d2::STOP_CONFIRM_WAIT_NS,"sent after deadline");
        }
        check(r.retries==requests.size()-first-1,"retry count incorrect");
        std::cout<<label<<": confirmed="<<r.confirmed<<" pending="<<r.pending
            <<" retries="<<r.retries<<" elapsed_ms="<<double(now-start)/MS<<'\n';
        ++cases;return r;
    }
};
}

int main() {try {
    {
        Fixture f;auto r=f.run("all_first_replies");
        check(r.confirmed&&r.retries==0&&f.now==EPOCH+MS,"normal STOP regressed");
    }
    for(auto missing:{uint16_t(1U<<2),uint16_t((1U<<2)|(1U<<8)),uint16_t(0x924),d2::ALL_JOINTS}) {
        Fixture f;f.delay=[=](size_t i,uint16_t mask){return mask==d2::ALL_JOINTS&&(missing&(1U<<i))?-1:1;};
        auto r=f.run("batch_tail_missing");uint16_t retried=0;
        for(size_t i=1;i<f.requests.size();++i)retried|=f.requests[i].mask;
        check(r.confirmed&&retried==missing,"recovery retries acknowledged motor or misses pending motor");
        check(f.now<EPOCH+20*MS,"bounded healthy retry path unexpectedly slow");
    }
    {
        Fixture f;f.delay=[](size_t i,uint16_t mask){return i==0?-1:(mask==d2::ALL_JOINTS?-1:1);};
        auto r=f.run("one_dead_motor_does_not_block_others");
        check(!r.confirmed&&r.pending==1&&f.now==EPOCH+180*MS,"missing motor hidden/deadline extended");
        check(r.feedback[11].stamp<EPOCH+25*MS&&r.feedback[11].stamp>=EPOCH,"missing first motor starved last motor");
    }
    {
        Fixture f;f.delay=[](size_t,uint16_t){return -1;};
        auto r=f.run("all_missing");std::array<int,d2::N> counts{};
        for(size_t i=1;i<f.requests.size();++i)for(size_t j=0;j<d2::N;++j)if(f.requests[i].mask&(1U<<j))++counts[j];
        check(!r.confirmed&&r.pending==d2::ALL_JOINTS&&f.now==EPOCH+180*MS,"all-missing failure hidden");
        check(*std::max_element(counts.begin(),counts.end())-*std::min_element(counts.begin(),counts.end())<=1,"retry scheduling unfair");
    }
    for(int kind=0;kind<3;++kind) {
        Fixture f;f.mutate=[=](auto& a){if(kind==0)a[2].stamp=EPOCH-1;if(kind==1)a[2].mode=2;if(kind==2)a[2].stamp=EPOCH+1000*MS;};
        auto r=f.run(kind==0?"old_reply":kind==1?"still_running":"future_reply");
        check(!r.confirmed&&r.pending==(1U<<2),"invalid feedback accepted");
    }
    {
        Fixture f;f.delay=[](size_t i,uint16_t){return i==11?65:1;};auto r=f.run("slow_reply_without_fresh_pose_requirement");
        check(r.confirmed&&f.now==EPOCH+65*MS&&r.feedback[0].stamp==EPOCH+MS,"STOP incorrectly requires 20ms pose freshness");
        for(size_t i=1;i<f.requests.size();++i)check(f.requests[i].mask==(1U<<11),"refreshed already stopped motors");
    }
    {
        Fixture f;auto first=f.run("first_stop");check(first.confirmed,"first STOP failed");
        f.now+=MS;f.delay=[](size_t,uint16_t){return -1;};auto second=f.run("restore_requires_new_stop_reply");
        check(!second.confirmed&&second.pending==d2::ALL_JOINTS,"duplicate STOP reused previous operation feedback");
    }
    {
        Fixture f;unsigned calls=0;
        f.accepted=[&](uint16_t mask){return ++calls==1?uint16_t(mask&~(1U<<8)):mask;};
        auto r=f.run("partial_send_recovers");
        check(r.confirmed&&r.retries==1&&r.send_failed==(1U<<8),"partial send not retried/reported");
    }
    {
        Fixture f;f.accepted=[](uint16_t mask){return uint16_t(mask&~(1U<<8));};
        f.mutate=[&](auto& a){a[8].stamp=f.now;};auto r=f.run("unsolicited_feedback_cannot_hide_send_failure");
        check(!r.confirmed&&r.pending==(1U<<8),"send failure accepted as STOP confirmation");
    }
    {
        Fixture f;f.sleep_delay=200*MS;auto r=f.run("scheduler_overruns_deadline");
        check(!r.confirmed&&r.retries==0,"scheduling delay extended confirmation deadline");
    }
    {
        Fixture f;f.read_delay=180*MS;auto r=f.run("snapshot_overruns_deadline");
        check(!r.confirmed&&r.retries==0,"slow snapshot bypassed deadline");
    }
    {
        Fixture f;f.delay=[](size_t i,uint16_t){return i==0?50:1;};
        f.mutate=[&](auto& a){if(f.now>=EPOCH+2*MS)a[1].mode=2;};
        auto r=f.run("previously_confirmed_motor_changes_mode");
        check(!r.confirmed&&r.pending==2,"confirmation latched despite latest running state");
    }
    std::cout<<"PASS "<<cases<<" scenarios; "<<checks<<" checks; no hardware opened\n";
} catch(const std::exception& e){std::cerr<<"FAIL "<<e.what()<<'\n';return 1;}}
