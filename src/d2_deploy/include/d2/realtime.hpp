#pragma once

#include <cerrno>
#include <cstring>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <string>
#include <sys/mman.h>
#include <atomic>
#include <chrono>
#include <thread>

namespace d2 {

inline void pin_current_thread(int cpu) {
    if(cpu<0||cpu>=CPU_SETSIZE)throw std::runtime_error("Invalid CPU affinity index");
    cpu_set_t set; CPU_ZERO(&set); CPU_SET(cpu,&set);
    const auto error=pthread_setaffinity_np(pthread_self(),sizeof set,&set);
    if(error) throw std::runtime_error("D2 CPU affinity failed: "+std::string(std::strerror(error)));
}

inline void set_fifo_priority(int priority) {
    sched_param parameter{}; parameter.sched_priority=priority;
    if(pthread_setschedparam(pthread_self(),SCHED_FIFO,&parameter))
        throw std::runtime_error("D2 SCHED_FIFO unavailable");
}

class PriorityMutex {
    pthread_mutex_t mutex_{};
public:
    PriorityMutex() {
        pthread_mutexattr_t attr;
        int error=pthread_mutexattr_init(&attr);
        if(error)throw std::runtime_error("PI mutex attributes unavailable");
        error=pthread_mutexattr_setprotocol(&attr,PTHREAD_PRIO_INHERIT);
        if(!error)error=pthread_mutex_init(&mutex_,&attr);
        pthread_mutexattr_destroy(&attr);
        if(error)throw std::runtime_error("PI mutex unavailable");
    }
    ~PriorityMutex(){pthread_mutex_destroy(&mutex_);}
    PriorityMutex(const PriorityMutex&)=delete;
    PriorityMutex& operator=(const PriorityMutex&)=delete;
    void lock(){const int e=pthread_mutex_lock(&mutex_);if(e)throw std::runtime_error("PI mutex lock failed");}
    void unlock()noexcept{pthread_mutex_unlock(&mutex_);}
};

// A failed affinity/priority setup must be reported before prepare() can enable motors.
inline bool wait_receiver_start(const std::atomic<int>& state) {
    for(int i=0;i<1000&&state.load(std::memory_order_acquire)==0;++i)
        std::this_thread::sleep_for(std::chrono::milliseconds(1));
    return state.load(std::memory_order_acquire)==1;
}

class RealtimeGuard {
public:
    RealtimeGuard(int cpu,int priority) {
        if(mlockall(MCL_CURRENT|MCL_FUTURE))
            throw std::runtime_error("D2 mlockall failed: "+std::string(std::strerror(errno)));
        try { pin_current_thread(cpu); set_fifo_priority(priority); active_=true; }
        catch(...) { munlockall(); throw; }
    }
    ~RealtimeGuard() {
        if(active_) {
            sched_param parameter{};
            pthread_setschedparam(pthread_self(),SCHED_OTHER,&parameter);
            munlockall();
        }
    }
private:
    bool active_=false;
};

} // namespace d2
