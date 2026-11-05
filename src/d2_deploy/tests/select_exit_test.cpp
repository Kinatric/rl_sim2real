#include "d2/select_exit.hpp"
#include <iostream>
#include <memory>

namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
struct Request {
    int fds[2];
    Request(){check(pipe2(fds,O_NONBLOCK|O_CLOEXEC)==0,"pipe");setenv("D2_SELECT_STOP_FD",std::to_string(fds[0]).c_str(),1);}
    ~Request(){close(fds[1]);unsetenv("D2_SELECT_STOP_FD");}
    void send(char reason='L'){check(write(fds[1],&reason,1)==1,"request");}
};
void init(d2_sim::Context& c) {
    c.log_sink=[](const char*,const std::string&){};
    c.config.smooth_lie_down=true;c.config.lie_seconds=2.6;c.config.lie_hold_seconds=.2;c.config.lie_release_seconds=.8;
    c.q=c.config.rest;d2_sim::reset(c,0);
}
void start(d2_sim::Context& c){c.now=1;c.key='0';d2_sim::tick(c);}
void tick(d2_sim::Context& c,double now){c.now=now;d2_sim::tick(c);}
template<class F> void fails(F f,const std::string& message) {
    bool caught=false;try{f();}catch(const std::runtime_error& e){caught=std::string(e.what()).find(message)!=std::string::npos;}
    check(caught,"expected safety failure");
}
void tests() {
    FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::Factory>("Passive"),[](const char*,const std::string&){});
    d2::BatterySettings settings;
    {
        d2_sim::Context c;init(c);c.config.lie.allow_stand_reversal=true;c.lie.request(0);
        check(d2_sim::can_reverse_to_stand(c),"manual lie reversal unavailable");
        for(unsigned reason:{2U,4U,8U}) {
            c.lie.source_mask=1U|reason;
            check(!d2_sim::can_reverse_to_stand(c),"controlled exit allowed stand reversal");
        }
    }
    {
        Request pipe;pipe.send(); // A request before native startup must survive exec/startup.
        d2::SelectExit exit;check(exit.requested(),"early request lost");
        d2_sim::Context c;init(c);check(exit.begin(c,settings,0),"begin passive");
        check(exit.advance(c,0)&&!c.battery_lie.enabled,"passive must not move");
        check(exit.report().find("select_lie_completed=0")!=std::string::npos,"passive misreported as lie");
    }
    for(char reason:std::string("LT"))
    for(const auto& state:{std::string("Prepare"),std::string("GetUp"),std::string("Stand"),std::string("GetDown")}) {
        Request pipe;d2::SelectExit exit;check(!exit.requested(),"empty pipe blocks or requests");
        d2_sim::Context c;init(c);start(c);
        if(state!="Prepare")tick(c,2.1);
        if(state=="Stand"||state=="GetDown")tick(c,4.2);
        if(state=="GetDown"){c.key='9';d2_sim::tick(c);tick(c,7.3);}
        const double kp=c.kp;pipe.send(reason);check(exit.begin(c,settings,1),"request missing");
        if(reason=='T') {
            check(exit.input_timeout(),"timeout pipe cause lost");
            const double freeze=c.battery_lie.freeze_at;
            exit.request_input_timeout();pipe.send('T');
            check(!exit.begin(c,settings,2)&&c.battery_lie.freeze_at==freeze,"duplicate timeout restarted trajectory");
            // A concurrently latched battery uses the same gate and cannot re-arm it.
            c.battery_lie.configure_and_arm(settings,99,99,99);
            check(c.battery_lie.freeze_at==freeze,"battery re-armed timeout lie");
        }
        for(char key:std::string("019Nwasd"))check(!exit.allow_key(key),"new motion allowed during exit");
        check(exit.allow_key('P'),"damping must override");
        check(!exit.begin(c,settings,2),"repeat restarted exit");
        if(state!="GetDown"){c.key='9';d2_sim::tick(c);}else {d2_sim::tick(c);check(c.kp<=kp+1e-9,"already unloading increased gains");}
        const double began=c.began;
        c.q=c.config.rest;c.dq.fill(0);
        bool done=false;
        for(int i=0;i<1300&&!done;++i){tick(c,c.now+.005);done=exit.advance(c,int64_t((c.now-began)*1e9));}
        check(done&&c.state()=="Passive"&&c.battery_lie.completed,"verified lie did not finish");
        check(exit.report().find("select_lie_completed=1")!=std::string::npos,"missing completion report");
        if(reason=='T')check(exit.report().find("controlled_exit_reason=input_timeout")!=std::string::npos,"timeout logged as battery/SA");
    }
    {
        Request pipe;d2::SelectExit exit;exit.request_input_timeout();
        d2_sim::Context c;init(c);check(exit.begin(c,settings,0),"local timeout lost");
        check(exit.advance(c,0)&&!c.battery_lie.enabled,"passive timeout caused movement");
    }
    {
        Request pipe;d2::SelectExit exit;d2_sim::Context c;init(c);start(c);pipe.send();exit.begin(c,settings,0);
        c.key='9';d2_sim::tick(c);c.q[0]+=.3;tick(c,5.6);
        check(c.kp==c.config.kp&&!c.battery_lie.completed,"unloaded without settling");
        fails([&]{exit.advance(c,5'000'000'000);},"settling timeout");
    }
    {
        Request pipe;d2::SelectExit exit;d2_sim::Context c;init(c);start(c);pipe.send();exit.begin(c,settings,0);
        fails([&]{exit.advance(c,12'000'000'000);},"lie timeout");
        c.key='P';d2_sim::tick(c);fails([&]{exit.advance(c,1);},"interrupted");
        check(!c.battery_lie.completed,"emergency falsely completed lie");
    }
    {
        Request pipe;d2::SelectExit exit;close(pipe.fds[1]);pipe.fds[1]=-1;
        fails([&]{exit.requested();},"disconnected");
    }
    setenv("D2_SELECT_STOP_FD","1",1);fails([]{d2::SelectExit exit;},"Invalid");unsetenv("D2_SELECT_STOP_FD");
}
}
int main(){try{tests();std::cout<<"Select channel, state exits, settling and fault tests passed\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
