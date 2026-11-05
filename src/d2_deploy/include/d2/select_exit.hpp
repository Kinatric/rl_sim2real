#pragma once
#include "d2/battery_guard.hpp"
#include "d2_sim_fsm.hpp"
#include <cerrno>
#include <cstdlib>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

namespace d2 {
// A private inherited pipe carries Select requests, including before main().
// Signals remain immediate interrupts. Only the control thread reads this pipe.
class SelectExit {
    int fd_=-1;
    bool requested_=false,started_=false,passive_=false,completed_=false;
    bool input_timeout_=false;
    int64_t began_=0;
    double timeout_=12;
public:
    SelectExit() {
        const char* value=std::getenv("D2_SELECT_STOP_FD");
        if(!value)return;
        char* end=nullptr;const long fd=std::strtol(value,&end,10);
        struct stat status{};
        if(!*value||*end||fd<3||fd>INT32_MAX||fstat(int(fd),&status)||!S_ISFIFO(status.st_mode)||
           !(fcntl(int(fd),F_GETFL)&O_NONBLOCK))
            throw std::runtime_error("Invalid Select stop channel; no motor enabled");
        fd_=int(fd);
        fcntl(fd_,F_SETFD,FD_CLOEXEC);
    }
    ~SelectExit(){if(fd_>=0)close(fd_);}
    SelectExit(const SelectExit&)=delete;
    SelectExit& operator=(const SelectExit&)=delete;
    bool requested() {
        if(fd_>=0) {
            char values[64];const auto n=read(fd_,values,sizeof values);
            if(n>0)for(ssize_t i=0;i<n;++i) {
                if(values[i]=='T')request_input_timeout();
                else if(values[i]=='L')requested_=true;
                else throw std::runtime_error("Invalid controlled exit request");
            }
            // A lost supervisor must never leave an unattended controller.
            else if((n==0&&!requested_)||(n<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR))
                throw std::runtime_error("Select stop channel disconnected");
        }
        return requested_;
    }
    void request_input_timeout(){requested_=true;input_timeout_=true;}
    bool input_timeout() const{return input_timeout_;}
    bool active() const{return started_;}
    bool completed() const{return started_&&(passive_||completed_);}
    bool allow_key(char key) const{return !started_||key=='P'||key=='p';}
    bool begin(d2_sim::Context& c,const BatterySettings& settings,int64_t now) {
        if(!requested()||started_)return false;
        started_=true;began_=now;timeout_=settings.lie_timeout_seconds;
        passive_=c.state()=="Passive";
        c.log_sink("INFO",std::string(input_timeout_?"Input timeout exit: ":"Select exit: ")+
            (passive_?"already Passive; STOP without new motion":"motion inputs blocked; controlled lie-down then STOP"));
        if(passive_)return true;
        if(!c.config.smooth_lie_down)throw std::runtime_error("Select exit requires smooth lie-down");
        if(c.config.lie.v3())c.lie.intent(c.now,input_timeout_?8:2);
        if(c.config.lie.adaptive())return true; // Shared trajectory owns the completion gate.
        auto& gate=c.battery_lie;
        gate.configure_and_arm(settings,c.config.lie_seconds,c.config.lie_hold_seconds,c.state()=="GetDown"?c.now-c.began:0);
        return true;
    }
    bool advance(const d2_sim::Context& c,int64_t now) {
        if(!started_)return false;
        if(passive_)return true;
        if(c.battery_lie.failed)throw std::runtime_error(c.config.lie.simple()?
            "Select lie-down aborted: "+c.lie.result_reason:"Select lie-down joint settling timeout");
        if(c.battery_lie.completed) {
            if(!completed_)c.log_sink("INFO",c.config.lie.simple()?
                "Select lie-down completed: trajectory and unloading commands sent; STOP next":
                "Select lie-down completed: joint settling and unloading confirmed; STOP next");
            completed_=true;return true;
        }
        if(c.state()=="Passive")throw std::runtime_error("Select lie-down interrupted before verified completion");
        if(c.config.lie.v3())c.lie.check_timeout(c.now,c.config.lie);
        if(!c.config.lie.v3()&&double(now-began_)/1e9>=timeout_)throw std::runtime_error("Select controlled exit exceeded lie timeout");
        return false;
    }
    std::string report() const {
        return " select_exit_requested="+std::to_string(requested_)+
            " select_lie_completed="+std::to_string(completed_)+
            " select_exit_phase="+(completed_?"lie_complete":passive_?"passive_no_lie":started_?"interrupted":"startup_or_unused")+
            " controlled_exit_reason="+(input_timeout_?"input_timeout":requested_?"select":"none")+
            " controlled_exit_phase="+(completed_?"lie_complete":passive_?"passive_no_lie":started_?"interrupted":"startup_or_unused");
    }
};
} // namespace d2
