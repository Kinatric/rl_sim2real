#pragma once
// Linux joydev / LiteRadio 4 raw HID. No CAN, IMU, ROS or policy dependency.
#include "d2/velocity_inputs.hpp"
#include "d2/latest.hpp"
#include "d2/literadio4.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <linux/input.h>
#include <linux/joystick.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/file.h>
#include <thread>
#include <unistd.h>

namespace d2::gamepad {
inline int64_t clock_ns() {
    return std::chrono::duration_cast<std::chrono::nanoseconds>(
        std::chrono::steady_clock::now().time_since_epoch()).count();
}
inline constexpr int64_t heartbeat_timeout_ns=100'000'000;
inline double axis(int raw,double deadzone=.05) {return rescale_axis(raw,deadzone);}
inline int priority(char key) {
    return key=='P'?5:key=='9'?4:key=='0'?3:key=='1'?2:key=='N'?1:0;
}
inline char choose(char a,char b) { return priority(b)>priority(a)?b:a; }

// Control readers and the supervisor share this lock. A preview holds it
// exclusively, so manipulating SA in a preview cannot start the robot.
class InputUseLock {
    int fd_=-1;
public:
    explicit InputUseLock(bool preview=false) {
        fd_=::open("/tmp/d2-joystick-use.lock",O_RDWR|O_CREAT|O_CLOEXEC|O_NOFOLLOW,0660);
        if(fd_<0)throw std::runtime_error("Cannot open D2 joystick use lock");
        if(::flock(fd_,(preview?LOCK_EX:LOCK_SH)|LOCK_NB)) {
            ::close(fd_);fd_=-1;
            throw std::runtime_error(preview?"Preview blocked: stop D2 control and d2-select-launcher.service first":
                "D2 joystick input is reserved by a read-only preview");
        }
    }
    ~InputUseLock(){if(fd_>=0)::close(fd_);}
    InputUseLock(const InputUseLock&)=delete;
    InputUseLock& operator=(const InputUseLock&)=delete;
};

struct Options {
    std::string source="keyboard",device="",profile="xbox";
    bool headless=false;
    bool enabled() const { return source=="joystick"; }
    std::string device_path()const{return device.empty()?(profile=="literadio4"?literadio4::device:"/dev/input/d2-gamepad"):device;}
    void validate(bool fast,bool scripted) const {
        if(source!="keyboard"&&source!="joystick") throw std::runtime_error("--input must be keyboard or joystick");
        if(profile!="xbox"&&profile!="literadio4") throw std::runtime_error("--joystick-profile must be xbox or literadio4");
        if(headless&&!enabled()) throw std::runtime_error("--headless requires --input joystick");
        if(enabled()&&(fast||scripted)) throw std::runtime_error("Joystick cannot be combined with --fast or automatic --events");
    }
};

// Pure mapping, also exercised with synthetic events in the unit test.
class Mapping {
    unsigned axes_count_,buttons_count_;
    double deadzone_;
    std::array<double,3> expo_;
    std::array<bool,64> seen_axes_{},seen_buttons_{};
    bool x_candidate_=false;
public:
    std::array<int,64> axes{};
    std::array<bool,64> buttons{};
    bool ready=false;
    Mapping(unsigned axes_count,unsigned buttons_count,double deadzone=.05,std::array<double,3> expo={}):axes_count_(axes_count),buttons_count_(buttons_count),deadzone_(deadzone),expo_(expo) {
        if(!std::isfinite(deadzone)||deadzone<0||deadzone>=1)throw std::runtime_error("Invalid joystick deadzone");
        for(double value:expo_)if(!std::isfinite(value)||value<0||value>1)throw std::runtime_error("Invalid joystick expo");
        if(axes_count<8||axes_count>64||buttons_count<6||buttons_count>64)
            throw std::runtime_error("Unsupported joystick axis/button count");
    }
    bool neutral() const {
        for(unsigned n=0;n<buttons_count_;++n) if(buttons[n]) return false;
        return velocity_neutral()&&axes[6]==0&&axes[7]==0;
    }
    bool velocity_neutral() const {
        return axis(axes[0],deadzone_)==0&&axis(axes[1],deadzone_)==0&&axis(axes[3],deadzone_)==0;
    }
    void finish_batch() {
        if(ready) return;
        for(unsigned n=0;n<axes_count_;++n) if(!seen_axes_[n]) return;
        for(unsigned n=0;n<buttons_count_;++n) if(!seen_buttons_[n]) return;
        if(neutral()) ready=true;
    }
    char accept(const js_event& e) {
        const auto type=e.type&~JS_EVENT_INIT;
        const bool passive_before=buttons[4]&&buttons[2];
        const bool rl_before=buttons[5]&&axes[7]<0;
        bool pressed=false;
        if(type==JS_EVENT_BUTTON) {
            if(e.number>=buttons_count_) throw std::runtime_error("Joystick button index out of range");
            pressed=!buttons[e.number]&&e.value!=0;
            buttons[e.number]=e.value!=0;seen_buttons_[e.number]=true;
        } else if(type==JS_EVENT_AXIS) {
            if(e.number>=axes_count_) throw std::runtime_error("Joystick axis index out of range");
            axes[e.number]=e.value;seen_axes_[e.number]=true;
        } else throw std::runtime_error("Invalid joystick event type");
        if(e.type&JS_EVENT_INIT) {ready=false;x_candidate_=false;return 0;}
        if(!ready) return 0;
        // Commit plain X on release. X then LB must produce damping only,
        // even if the two presses land in different reader/control batches.
        if(buttons[4]||buttons[5])x_candidate_=false;
        if(type==JS_EVENT_BUTTON&&e.number==2) {
            if(pressed&&!buttons[4]&&!buttons[5])x_candidate_=true;
            if(!e.value&&x_candidate_) {x_candidate_=false;return 'N';}
        }
        if(buttons[4]&&buttons[2]&&!passive_before) return 'P';
        if(buttons[5]&&axes[7]<0&&!rl_before) return '1';
        if(type==JS_EVENT_BUTTON&&pressed&&!buttons[4]&&!buttons[5]) {
            if(e.number==0) return '0';
            if(e.number==1) return '9';
        }
        return 0;
    }
    std::array<double,3> velocity() const {
        if(!ready) return {};
        return {-COMMAND_VELOCITY_LIMITS[0]*shape_joystick_axis(axes[1],deadzone_,expo_[0]),
                -COMMAND_VELOCITY_LIMITS[1]*shape_joystick_axis(axes[0],deadzone_,expo_[1]),
                -COMMAND_VELOCITY_LIMITS[2]*shape_joystick_axis(axes[3],deadzone_,expo_[2])};
    }
};

template<class T,unsigned Capacity> class Queue {
    std::array<T,Capacity> slots_{};
    std::atomic<uint64_t> write_{0},read_{0};
public:
    bool push(const T& item) noexcept {
        const auto w=write_.load(std::memory_order_relaxed);
        if(w-read_.load(std::memory_order_acquire)>=Capacity) return false;
        slots_[w%Capacity]=item;write_.store(w+1,std::memory_order_release);return true;
    }
    bool pop(T& item) noexcept {
        const auto r=read_.load(std::memory_order_relaxed);
        if(r==write_.load(std::memory_order_acquire)) return false;
        item=slots_[r%Capacity];read_.store(r+1,std::memory_order_release);return true;
    }
    bool latest(T& item) noexcept {
        const auto w=write_.load(std::memory_order_acquire);
        if(read_.load(std::memory_order_relaxed)==w) return false;
        item=slots_[(w-1)%Capacity];read_.store(w,std::memory_order_release);return true;
    }
};

struct Sample {
    std::array<double,3> velocity{};int64_t stamp=0;bool ready=false,neutral=false;
    int64_t last_event_ns=0; // joydev event time; not proof of RF link health
    bool damping=false,sd_stand=false;
    literadio4::Report raw{};
    ManualVelocity manual() const {return {velocity,stamp,ready,neutral};}
};
struct Edge { char key=0;int64_t stamp=0; };
enum class Failure { none,disconnected,read_error,invalid_event,overflow,thread_setup,report_timeout,reader_timeout };
struct View { Sample sample{};char key=0;const char* error=nullptr;Failure failure=Failure::none; };
inline const char* failure_text(Failure failure) {
    switch(failure) {
        case Failure::disconnected:return "joystick disconnected";
        case Failure::read_error:return "joystick read failed";
        case Failure::invalid_event:return "invalid joystick event";
        case Failure::overflow:return "joystick command queue overflow";
        case Failure::thread_setup:return "joystick SCHED_OTHER setup failed";
        case Failure::report_timeout:return "LiteRadio 4 report timeout (800 ms)";
        case Failure::reader_timeout:return "joystick reader heartbeat timeout";
        default:return nullptr;
    }
}
inline const char* health(Failure failure,int64_t heartbeat,int64_t now) {
    if(const auto* text=failure_text(failure)) return text;
    if(!heartbeat||now<heartbeat||now-heartbeat>heartbeat_timeout_ns) return "joystick reader heartbeat timeout";
    return nullptr;
}

class Reader {
    int fd_=-1;
    unsigned axes_=0,buttons_=0;
    std::string name_;
    Latest<Sample> samples_;
    const VelocitySettings settings_;
    InputUseLock use_lock_;
    Queue<Edge,64> edges_;
    std::atomic<bool> stop_{false};
    std::atomic<Failure> failure_{Failure::none};
    std::atomic<int64_t> heartbeat_{0};
    std::thread thread_;
    Sample latest_{};
    int64_t accept_after_=0;
    bool literadio_=false;
    literadio4::RLGate rl_gate_;
    void latch_report_timeout() {
        auto expected=Failure::none;
        failure_.compare_exchange_strong(expected,Failure::report_timeout);
    }
    void work_literadio() {
        literadio4::Mapping mapping(settings_);
        int64_t last_report=0;const auto began=clock_ns();
        while(!stop_.load(std::memory_order_acquire)) {
            pollfd p{fd_,POLLIN,0};const int result=::poll(&p,1,10);
            if(result<0&&errno==EINTR)continue;
            if(result<0){failure_.store(Failure::read_error);return;}
            if(p.revents&(POLLHUP|POLLERR|POLLNVAL)){failure_.store(Failure::disconnected);return;}
            for(unsigned n=0;n<256;++n) {
                unsigned char data[64]{};const auto count=::read(fd_,data,sizeof data);
                if(count<0&&(errno==EAGAIN||errno==EWOULDBLOCK))break;
                if(count<0&&errno==EINTR)continue;
                if(count<=0){failure_.store(count==0||errno==ENODEV?Failure::disconnected:Failure::read_error);return;}
                const auto now=clock_ns();
                // A resumed stream cannot erase an already expired report deadline.
                if(now-(last_report?last_report:began)>literadio4::report_timeout_ns)latch_report_timeout();
                const char key=mapping.accept(literadio4::decode(data,size_t(count)),now);
                last_report=now;
                if(key&&failure_.load()==Failure::none&&!edges_.push({key,now})){failure_.store(Failure::overflow);return;}
            }
            const auto now=clock_ns();
            if(now-(last_report?last_report:began)>literadio4::report_timeout_ns)latch_report_timeout();
            Sample sample{mapping.velocity(),now,mapping.ready,mapping.velocity_neutral(),last_report};
            sample.damping=mapping.report.damping();sample.sd_stand=mapping.report.stand();sample.raw=mapping.report;
            samples_.put(sample);heartbeat_.store(now,std::memory_order_release);
        }
    }
    void work() noexcept {
        sched_param scheduler{};
        if(pthread_setschedparam(pthread_self(),SCHED_OTHER,&scheduler)) {
            failure_.store(Failure::thread_setup,std::memory_order_release);return;
        }
        try {
            if(literadio_){work_literadio();return;}
            Mapping mapping(axes_,buttons_,settings_.deadzone,settings_.joystick_expo);
            int64_t last_event_ns=0;
            while(!stop_.load(std::memory_order_acquire)) {
                pollfd p{fd_,POLLIN,0};
                const int result=::poll(&p,1,10);
                if(result<0&&errno==EINTR) continue;
                if(result<0) {failure_.store(Failure::read_error);break;}
                if(p.revents&(POLLHUP|POLLERR|POLLNVAL)) {failure_.store(Failure::disconnected);break;}
                // Bound each batch even for a faulty device generating endless events.
                for(unsigned n=0;n<256;++n) {
                    js_event event{};
                    const auto count=::read(fd_,&event,sizeof event);
                    if(count<0&&(errno==EAGAIN||errno==EWOULDBLOCK)) break;
                    if(count<0&&errno==EINTR) continue;
                    if(count!=sizeof event) {
                        failure_.store(count==0||errno==ENODEV?Failure::disconnected:Failure::read_error);
                        return;
                    }
                    last_event_ns=clock_ns();
                    if(char key=mapping.accept(event);key&&!edges_.push({key,clock_ns()})) {
                        failure_.store(Failure::overflow);return;
                    }
                }
                mapping.finish_batch();
                const auto now=clock_ns();
                // Snapshot heartbeat is reader liveness, not a wireless-packet heartbeat.
                samples_.put({mapping.velocity(),now,mapping.ready,mapping.velocity_neutral(),last_event_ns});
                heartbeat_.store(now,std::memory_order_release);
            }
        } catch(...) { failure_.store(Failure::invalid_event,std::memory_order_release); }
    }
public:
    explicit Reader(const std::string& path,VelocitySettings settings={},const std::string& profile="xbox",bool preview=false):settings_(settings),use_lock_(preview),literadio_(profile=="literadio4") {
        if(profile!="xbox"&&!literadio_)throw std::runtime_error("Unknown joystick profile");
        settings_.validate();
        fd_=::open(path.c_str(),O_RDONLY|O_NONBLOCK|O_CLOEXEC);
        if(fd_<0) throw std::runtime_error("Cannot open joystick "+path+": "+std::strerror(errno));
        try {
            if(literadio_) {
                literadio4::validate_device(fd_);axes_=8;buttons_=16;name_="BETAFPV Joystick (LiteRadio 4 raw HID)";
                thread_=std::thread([this]{work();});return;
            }
            unsigned char axes=0,buttons=0;
            char name[128]{};
            std::array<unsigned char,ABS_CNT> axes_map{};
            std::array<unsigned short,KEY_MAX-BTN_MISC+1> buttons_map{};
            if(ioctl(fd_,JSIOCGAXES,&axes)<0||ioctl(fd_,JSIOCGBUTTONS,&buttons)<0||
               ioctl(fd_,JSIOCGNAME(sizeof name),name)<0||ioctl(fd_,JSIOCGAXMAP,axes_map.data())<0||
               ioctl(fd_,JSIOCGBTNMAP,buttons_map.data())<0) throw std::runtime_error("Joystick identity ioctl failed");
            axes_=axes;buttons_=buttons;name_=name;
            Mapping validation(axes_,buttons_);
            const std::array<unsigned char,8> expected_axes{ABS_X,ABS_Y,ABS_Z,ABS_RX,ABS_RY,ABS_RZ,ABS_HAT0X,ABS_HAT0Y};
            const std::array<unsigned short,6> expected_buttons{BTN_SOUTH,BTN_EAST,BTN_NORTH,BTN_WEST,BTN_TL,BTN_TR};
            if(!std::equal(expected_axes.begin(),expected_axes.end(),axes_map.begin())||
               !std::equal(expected_buttons.begin(),expected_buttons.end(),buttons_map.begin()))
                throw std::runtime_error("Joystick mapping is not the D1 Xbox layout; run gamepad_probe before enabling motion");
            thread_=std::thread([this]{work();});
        } catch(...) {::close(fd_);fd_=-1;throw;}
    }
    ~Reader() {stop_.store(true,std::memory_order_release);if(thread_.joinable())thread_.join();if(fd_>=0)::close(fd_);}
    Reader(const Reader&)=delete;
    Reader& operator=(const Reader&)=delete;
    const std::string& name() const {return name_;}
    unsigned axes_count() const {return axes_;}
    unsigned buttons_count() const {return buttons_;}
    const char* fault() const {
        const auto failure=failure_.load(std::memory_order_acquire);
        const auto heartbeat=heartbeat_.load(std::memory_order_acquire);
        // Read the clock after acquiring the publication, not in an unordered
        // function argument: a concurrent new heartbeat is not future-dated.
        return health(failure,heartbeat,clock_ns());
    }
    View take(const std::string& state="") {
        samples_.get(latest_);
        if(literadio_)rl_gate_.state(state,clock_ns());
        View result{latest_,0,nullptr,failure_.load(std::memory_order_acquire)};
        const auto heartbeat=heartbeat_.load(std::memory_order_acquire);
        const auto now=clock_ns();
        if((result.failure==Failure::none||result.failure==Failure::report_timeout)&&
           (!heartbeat||now<heartbeat||now-heartbeat>heartbeat_timeout_ns))
            result.failure=Failure::reader_timeout;
        result.error=failure_text(result.failure);
        Edge edge;
        for(unsigned n=0;n<64&&edges_.pop(edge);++n)
            if(edge.stamp>accept_after_&&(!literadio_||edge.key!='1'||
                (rl_gate_.allow(edge.stamp)&&latest_.sd_stand&&latest_.neutral&&!latest_.damping)))
                result.key=choose(result.key,edge.key);
        if(literadio_&&latest_.damping){result.key='P';result.sample.velocity.fill(0);}
        if(!result.error&&latest_.stamp&&clock_ns()-latest_.stamp>heartbeat_timeout_ns) {
            result.failure=Failure::reader_timeout;result.error="joystick sample timeout";
        }
        if(!result.error&&literadio_&&latest_.last_event_ns&&clock_ns()-latest_.last_event_ns>literadio4::report_timeout_ns) {
            latch_report_timeout();result.failure=failure_.load(std::memory_order_acquire);result.error=failure_text(result.failure);
        }
        if(result.error||!result.sample.ready) {result.key=0;result.sample.velocity.fill(0);}
        // A fresh manual damping request still overrides an in-progress timeout lie-down.
        if(result.failure==Failure::report_timeout&&latest_.damping&&latest_.last_event_ns&&
           clock_ns()-latest_.last_event_ns<=literadio4::report_timeout_ns)result.key='P';
        return result;
    }
    void wait_ready(const std::function<bool()>& cancelled) {
        const auto began=clock_ns();int64_t neutral_since=0;
        while(clock_ns()-began<10'000'000'000LL) {
            if(cancelled()) throw std::runtime_error("Joystick startup cancelled");
            const auto state=take();
            if(failure_.load()!=Failure::none) throw std::runtime_error(failure_text(failure_.load()));
            if(state.error&&clock_ns()-began>heartbeat_timeout_ns) throw std::runtime_error(state.error);
            const bool startup_safe=literadio_?literadio4::startup_safe(state.sample.raw):state.sample.neutral;
            if(!state.error&&state.sample.ready&&startup_safe) {
                if(!neutral_since)neutral_since=state.sample.stamp;
                if(state.sample.stamp-neutral_since>=int64_t(settings_.neutral_seconds*1e9))return;
            }else neutral_since=0;
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        throw std::runtime_error(literadio_?"LiteRadio 4 not ready: SD=0, damping off, SE/SF released; stick position does not block startup":
            "Joystick not neutral: release all buttons and center sticks/D-pad, then restart");
    }
    // Discard commands pressed while CAN/IMU initialization was in progress.
    void begin_control(const std::function<bool()>& cancelled) {
        const auto began=clock_ns();
        samples_.get(latest_);
        // Motors may already be enabled after prepare(). Never block that
        // control loop waiting for the operator. The RL neutral gate is nonblocking.
        while(clock_ns()-began<heartbeat_timeout_ns) {
            if(cancelled())throw std::runtime_error("Joystick startup cancelled");
            const auto view=take();
            if(view.error)throw std::runtime_error(view.error);
            if(view.sample.stamp>=began) {
                accept_after_=clock_ns();Edge ignored;while(edges_.pop(ignored)){};return;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        throw std::runtime_error("Joystick stopped while preparing hardware");
    }
};
} // namespace d2::gamepad
