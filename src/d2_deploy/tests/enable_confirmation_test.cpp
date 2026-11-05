#include "d2/enable_confirmation.hpp"
#include <iostream>
#include <functional>
using namespace d2;
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Fixture {
    int64_t now=1'000'000'000;Snapshot s{};std::array<unsigned,N> sends{};
    std::array<int64_t,N> sent{};unsigned heartbeat=0,logs=0;
    size_t missing=11;unsigned required=1;bool never=false,stale=false,fault=false,bad_mode=false,send_fail=false,beat_fail=false;
    int64_t jump=0,cancel_at=INT64_MAX;bool lost=false;
    Fixture(){for(auto&a:s.joints){a.stamp=now;a.mode=0;}}
    EnableConfirmation run(){return confirm_enable([&]{
            now+=jump;
            for(size_t i=0;i<N;++i){auto&a=s.joints[i];
                if(!stale)a.stamp=now;
                if(now>sent[i]&&sends[i]>=(i==missing?required:1)&&!(never&&i==missing))a.mode=2;
            }
            if(fault)s.joints[missing].flags=1;
            if(bad_mode)s.joints[missing].mode=1;
            if(lost&&now>=1'010'000'000)s.joints[0].mode=0;
            return s;
        },[&](size_t i){auto f=robstride::enable(uint8_t(i+1),0);check(f.id>>24==3,"non-ENABLE retry");++sends[i];sent[i]=now;return !send_fail;},
        [&]{++heartbeat;return beat_fail?uint16_t(0):ALL_JOINTS;},
        [](const Snapshot&s,int64_t now){for(const auto&a:s.joints){if(!feedback_fresh(a,now))return std::string("stale");if(a.flags)return std::string("fault");if(a.mode!=0&&a.mode!=2)return std::string("mode");}return std::string{};},
        [&]{return now;},[&](int64_t ns){now+=ns;},[&]{return now>=cancel_at;},[&](size_t,unsigned,uint16_t){++logs;});}
};
int main(){try{
    {Fixture f;auto r=f.run();check(r.success&&r.checks==2,"normal enable");for(auto n:r.attempts)check(n==1,"normal retried");}
    for(unsigned attempts:{2U,3U}){Fixture f;f.required=attempts;auto r=f.run();check(r.success&&r.attempts[11]==attempts,"missing ACK not recovered");for(int i=0;i<11;++i)check(r.attempts[i]==1,"confirmed motor retried");check(r.checked-r.started<=55'000'000,"retry added fixed wait");}
    {Fixture f;f.never=true;auto r=f.run();check(!r.success&&r.attempts[11]==3&&f.now-r.started==ENABLE_WAIT_NS,"retry exceeded bound");}
    for(int kind=0;kind<7;++kind){Fixture f;f.never=true;
        if(kind==0)f.stale=true;if(kind==1)f.fault=true;if(kind==2)f.bad_mode=true;if(kind==3)f.send_fail=true;
        if(kind==4)f.beat_fail=true;if(kind==5)f.cancel_at=f.now+10'000'000;if(kind==6)f.lost=true;
        auto r=f.run();check(!r.success&&!r.error.empty(),"invalid startup accepted");check(f.sends[11]<=1,"invalid state retried");}
    {Fixture f;f.cancel_at=f.now;auto r=f.run();check(!r.success&&f.sends[0]==0,"cancel ignored");}
    {Fixture f;f.jump=110'000'000;auto r=f.run();check(!r.success&&r.attempts[11]==1,"late snapshot extended deadline");}
    std::cout<<"PASS enable: normal, targeted 2/3 attempts, bounded timeout, stale/fault/mode/send/heartbeat/cancel/lost ACK/scheduling delay\n";
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
