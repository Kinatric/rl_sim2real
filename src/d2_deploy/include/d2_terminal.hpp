#pragma once
#include "d2/latest.hpp"
#include "d2/lie_result.hpp"
// D2 presentation only. One serialized producer (controller / locked MuJoCo UI)
// publishes POD snapshots and events; only the worker formats or writes text.
#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <iomanip>
#include <memory>
#include <pthread.h>
#include <signal.h>
#include <sstream>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>

namespace d2_terminal {
using Clock = std::chrono::steady_clock;
using Sink = std::function<void(const char*, const std::string&)>;
enum class Phase { Passive, Settling, Prepare, GetUp, Stand, Warmup, Blend, RL, ReturnStand, GetDown };
struct Frame {
    Phase phase = Phase::Passive;
    double now = 0, end = 0, progress = -1;
    std::array<double,3> requested{}, applied{};
    bool paused = false;
    char destination = 0;
    bool lie_tracked=false;
    d2::LieResult lie_result=d2::LieResult::idle;
};

template<class T> using Latest=d2::Latest<T>;
struct Event {
    char level[12]{};
    char text[2048]{};
    bool completion = false;
    Phase phase = Phase::Passive;
};
template<std::size_t N> class Events {
    std::array<Event,N> data_{};
    std::atomic<std::size_t> write_{0}, read_{0};
public:
    bool push(const Event& event) noexcept {
        const auto w = write_.load(std::memory_order_relaxed);
        if (w - read_.load(std::memory_order_acquire) == N) return false;
        data_[w % N] = event;
        write_.store(w + 1, std::memory_order_release);
        return true;
    }
    bool pop(Event& event) noexcept {
        const auto r = read_.load(std::memory_order_relaxed);
        if (r == write_.load(std::memory_order_acquire)) return false;
        event = data_[r % N];
        read_.store(r + 1, std::memory_order_release);
        return true;
    }
};
inline const char* phase_name(Phase phase) {
    switch (phase) {
        case Phase::Settling: return "Initial settling";
        case Phase::Prepare: return "Pre Getting up";
        case Phase::GetUp: return "Getting up";
        case Phase::GetDown: return "Getting down";
        case Phase::ReturnStand: return "Returning to stand";
        case Phase::Warmup: return "Policy warmup";
        case Phase::Blend: return "Policy transition";
        case Phase::Stand: return "Stand";
        case Phase::RL: return "RL";
        default: return "Passive";
    }
}
inline bool completed(const Frame& before, const Frame& after) {
    if(before.lie_tracked||after.lie_tracked){
        if(after.now<before.now)return false;
        if(after.lie_result==d2::LieResult::completed&&before.lie_result!=d2::LieResult::completed)return true;
        if(before.phase==Phase::GetDown)return false;
    }
    if (after.now < before.now || after.phase == before.phase) return false;
    if (before.phase == Phase::Warmup) return after.phase == Phase::Blend;
    if (after.now + 1e-8 < before.end) return false;
    return (before.phase == Phase::Prepare && after.phase == Phase::GetUp) ||
           (before.phase == Phase::GetUp && after.phase == Phase::Stand) ||
           (before.phase == Phase::GetDown && after.phase == Phase::Passive) ||
           (before.phase == Phase::ReturnStand && (after.phase == Phase::Stand || after.phase == Phase::GetDown)) ||
           (before.phase == Phase::Blend && after.phase == Phase::RL);
}
inline std::string triple(const std::array<double,3>& values) {
    std::ostringstream text;
    text << std::fixed << std::setprecision(2);
    for (unsigned i = 0; i < 3; ++i) {
        if (i) text << '/';
        text << (std::abs(values[i]) < .005 ? 0.0 : values[i]);
    }
    return text.str();
}
inline std::string prefix(const char* level, bool color) {
    const std::string label = std::string("[") + level + "]";
    const char* code = !std::strcmp(level,"ERROR") ? "\033[0;31m" :
        !std::strcmp(level,"WARNING") ? "\033[0;33m" :
        !std::strcmp(level,"NOTE") ? "\033[0;34m" : "\033[0;37m";
    return (color ? code : "") + label + std::string(label.size() < 9 ? 9-label.size() : 1, ' ') +
        (color ? "\033[0m" : "");
}
// Returns one visible line fitting cols-1; only the progress bar contains UTF-8.
inline std::string render(const Frame& frame, int cols, bool color) {
    const int budget = std::max(0, cols - 1 - 9);
    std::string body;
    if (frame.phase == Phase::RL) {
        const auto req = triple(frame.requested), applied = triple(frame.applied);
        const std::string tail = (frame.destination ? (frame.destination == '0' ? " ->Stand" : " ->Down") : "") +
            std::string(frame.paused ? " [Paused]" : "");
        body = "RL Controller [D2] req:" + req + " applied:" + applied;
        if (int(body.size()+tail.size()) > budget) body = "RL req:" + req + " applied:" + applied;
        if (int(body.size()+tail.size()) > budget) body = "RL r:" + req + " a:" + applied;
        if (frame.destination) body += frame.destination == '0' ? " ->Stand" : " ->Down";
    } else if (frame.progress >= 0) {
        std::ostringstream percent;
        percent << std::fixed << std::setprecision(2) << 100*std::clamp(frame.progress,0.,1.) << "% - " << phase_name(frame.phase);
        std::string suffix = percent.str();
        if(frame.phase==Phase::ReturnStand && frame.destination=='9')suffix+=" ->Down";
        const int width = std::clamp(budget - int(suffix.size()) - 3 - (frame.paused ? 9 : 0), 0, 40);
        if (width >= 3) {
            const int filled = int(width * std::clamp(frame.progress,0.,1.));
            body = "[";
            if (color) body += "\033[36m";
            for (int i=0; i<width; ++i) body += i<filled ? "█" : "░";
            if (color) body += "\033[0m";
            body += "] " + suffix;
            if (frame.paused) body += " [Paused]";
            return prefix("INFO",color) + body;
        }
        body = suffix;
    } else {
        body = frame.phase == Phase::Stand ? "Stand | 1: RL, 9: lie down, P: damping" :
                                            "Passive | 0: stand, P: damping";
    }
    if (frame.paused) body += " [Paused]";
    if (int(body.size()) > budget) body = "Widen terminal";
    if (cols <= 10) return std::string("Widen terminal").substr(0,std::max(0,cols-1));
    if (int(body.size()) > budget) body.resize(budget);
    return prefix("INFO",color) + body;
}

class Display {
    struct Shared {
        int fd = -1, log_fd = -1;
        bool socket = false, log_socket = false;
        bool interactive = false;
        Latest<Frame> frames;
        Latest<Event> last_error;
        Events<128> events;
        std::atomic<unsigned> dropped{0};
        std::atomic<bool> stop{false}, done{false};
        ~Shared() { if (fd >= 0) ::close(fd);if(log_fd>=0)::close(log_fd); }
    };
    std::shared_ptr<Shared> shared_;
    std::thread worker_;
    Frame previous_{};
    bool have_previous_ = false;

    static ssize_t write_output(int fd, bool socket, const char* data, std::size_t size) noexcept {
        // MSG_DONTWAIT is per call: unlike F_SETFL on a dup, it cannot make
        // the controller's or launcher's shared journal stdout nonblocking.
        return socket ? ::send(fd,data,size,MSG_DONTWAIT|MSG_NOSIGNAL) : ::write(fd,data,size);
    }

    static void enqueue(const std::shared_ptr<Shared>& s, const Event& event) noexcept {
        if (s->stop.load(std::memory_order_relaxed)) return;
        if (!s->events.push(event)) {
            s->dropped.fetch_add(1,std::memory_order_relaxed);
            if (!std::strcmp(event.level,"ERROR")) s->last_error.put(event);
        }
    }
    static void work(const std::shared_ptr<Shared>& s) noexcept {
        // A closed output must never deliver SIGPIPE to the motor thread.
        sigset_t mask; sigemptyset(&mask); sigaddset(&mask,SIGPIPE);
        pthread_sigmask(SIG_BLOCK,&mask,nullptr);
        try {
            std::string pending, last, last_plain, pending_log;
            std::size_t offset=0;
            bool active=false, have=false, ending=false;
            Frame current;
            auto last_draw=Clock::now()-std::chrono::seconds(1);
            auto last_plain_at=last_draw;
            auto stop_at=Clock::time_point::max();
            auto event_line=[&](const Event& event) {
                if (active) { pending += "\r\033[K"; active=false; }
                last.clear();
                std::string text=event.completion ? std::string(phase_name(event.phase))+" completed" : event.text;
                while (!text.empty() && (text.back()=='\n'||text.back()=='\r')) text.pop_back();
                pending += prefix(event.level,s->interactive)+text+"\n";
                // Only plain events are copied to the launch log, never progress bars.
                if(s->log_fd>=0&&pending_log.size()<65536)
                    pending_log+=prefix(event.level,false)+text+"\n";
            };
            for (;;) {
                const auto now=Clock::now();
                if (s->stop.load(std::memory_order_acquire) && stop_at==Clock::time_point::max())
                    stop_at=now+std::chrono::milliseconds(150);
                if (offset < pending.size()) {
                    const auto written=write_output(s->fd,s->socket,pending.data()+offset,pending.size()-offset);
                    if (written>0) offset+=std::size_t(written);
                    else if (written<0 && errno!=EAGAIN && errno!=EWOULDBLOCK && errno!=EINTR) break;
                }
                if (offset==pending.size()) { pending.clear(); offset=0; }
                if(!pending_log.empty()) {
                    const auto written=write_output(s->log_fd,s->log_socket,pending_log.data(),pending_log.size());
                    if(written>0)pending_log.erase(0,std::size_t(written));
                    else if(written<0&&errno!=EAGAIN&&errno!=EWOULDBLOCK&&errno!=EINTR)pending_log.clear();
                }
                if (ending && pending.empty()&&pending_log.empty()) break;
                Event event;
                bool got_event=false;
                while (pending.size()<65536 && s->events.pop(event)) { event_line(event); got_event=true; }
                if (pending.size()<65536 && s->last_error.get(event)) { event_line(event); got_event=true; }
                if (pending.empty()) {
                    const auto dropped=s->dropped.exchange(0,std::memory_order_relaxed);
                    if (dropped) {
                        Event summary; std::strcpy(summary.level,"WARNING");
                        const auto message=std::to_string(dropped)+
                            " terminal messages coalesced while output was slow; control continued.";
                        std::strncpy(summary.text,message.c_str(),sizeof(summary.text)-1);
                        event_line(summary); got_event=true;
                    }
                }
                Frame next;
                if (s->frames.get(next)) { current=next; have=true; }
                if (stop_at!=Clock::time_point::max()) {
                    if (now>=stop_at) break;
                    if (!got_event && pending.empty()) {
                        if (active) pending="\r\033[K\033[0m\n";
                        active=false; ending=true;
                    }
                } else if (have && pending.empty()) {
                    if (s->interactive && now-last_draw>=std::chrono::milliseconds(100)) {
                        winsize size{};
                        const int cols=ioctl(s->fd,TIOCGWINSZ,&size)==0 && size.ws_col ? size.ws_col : 80;
                        const auto text=render(current,cols,true);
                        if (text!=last) { pending="\r\033[K"+text; active=true; last=text; last_draw=now; }
                    } else if (!s->interactive && current.phase==Phase::RL &&
                               now-last_plain_at>=std::chrono::seconds(1)) {
                        const auto text=render(current,200,false);
                        if (text!=last_plain) { pending=text+"\n"; last_plain=text; last_plain_at=now; }
                    }
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(5));
            }
        } catch (...) { /* Presentation failures cannot escape into control. */ }
        s->done.store(true,std::memory_order_release);
    }
public:
    explicit Display(int output=STDOUT_FILENO) : shared_(std::make_shared<Shared>()) {
        struct stat status{};
        if(::fstat(output,&status)<0)
            throw std::runtime_error("Cannot inspect terminal output: "+std::string(std::strerror(errno)));
        shared_->socket=S_ISSOCK(status.st_mode);
        if(shared_->socket) {
            // systemd StandardOutput=journal supplies an AF_UNIX stream socket.
            // Linux cannot reopen a socket through /proc/self/fd (ENXIO).
            shared_->fd=::fcntl(output,F_DUPFD_CLOEXEC,0);
        } else {
            // Reopen files/pipes/TTYs so O_NONBLOCK is private to this worker.
            const std::string path="/proc/self/fd/"+std::to_string(output);
            shared_->fd=::open(path.c_str(),O_WRONLY|O_NONBLOCK|O_APPEND|O_CLOEXEC|O_NOCTTY);
        }
        if (shared_->fd<0) throw std::runtime_error("Cannot open terminal output: "+std::string(std::strerror(errno)));
        const char* term=std::getenv("TERM");
        shared_->interactive=::isatty(output) && (!term || std::strcmp(term,"dumb"));
        const char* direct=std::getenv("D2_LAUNCH_TTY");
        if(direct&&!std::strcmp(direct,"1")) {
            const int tty=::open("/dev/tty",O_WRONLY|O_NONBLOCK|O_CLOEXEC|O_NOCTTY);
            if(tty>=0) {
                shared_->log_fd=shared_->fd;shared_->log_socket=shared_->socket;
                shared_->fd=tty;shared_->socket=false;
                shared_->interactive=!term||std::strcmp(term,"dumb");
            }
        }
        worker_=std::thread([state=shared_]{work(state);});
    }
    ~Display() { finish(); }
    Display(const Display&)=delete;
    Display& operator=(const Display&)=delete;
    Sink sink() const {
        return [state=shared_](const char* level,const std::string& text) {
            Event event;
            std::strncpy(event.level,level,sizeof(event.level)-1);
            const auto size=std::min(text.size(),sizeof(event.text)-1);
            std::memcpy(event.text,text.data(),size);
            enqueue(state,event);
        };
    }
    void event(const char* level,const std::string& text) { sink()(level,text); }
    void publish(const Frame& frame) noexcept {
        if (have_previous_ && completed(previous_,frame)) {
            Event event; std::strcpy(event.level,"INFO"); event.completion=true;
            event.phase=frame.lie_tracked&&frame.lie_result==d2::LieResult::completed?Phase::GetDown:previous_.phase;
            enqueue(shared_,event);
        }
        previous_=frame; have_previous_=true;
        shared_->frames.put(frame);
    }
    template<class Context,class Policy>
    void publish(const Context& c,const Policy& policy,const std::array<double,3>& requested,
                 const std::array<double,3>& applied,bool paused=false,char destination=0) noexcept {
        Frame f; f.now=c.now; f.requested=requested; f.applied=applied; f.paused=paused;
        f.lie_tracked=c.config.lie.adaptive();f.lie_result=c.lie.result;
        f.destination=c.lie_after_return?'9':destination;
        // GetStateName returns a reference: no allocation on the 200 Hz path.
        const auto& state=c.fsm.current_state_->GetStateName();
        double duration=0;
        if (state=="Prepare") { f.phase=Phase::Prepare; duration=c.config.prepare_seconds; }
        else if (state=="GetUp") { f.phase=Phase::GetUp; duration=c.config.rise_seconds; }
        else if (state=="GetDown") { f.phase=Phase::GetDown; duration=c.config.lie_total_seconds(); }
        else if (state=="ReturnStand") { f.phase=Phase::ReturnStand; duration=2.; }
        else if (state=="Blend") { f.phase=Phase::Blend; duration=.25; }
        else if (state=="Warmup") { f.phase=Phase::Warmup; f.progress=std::clamp(policy.warm_frames/10.,0.,1.); }
        else if (state=="RL") f.phase=Phase::RL;
        else if (state=="Stand") f.phase=Phase::Stand;
        else if (c.now<c.ready_at) { f.phase=Phase::Settling; f.progress=std::clamp(1-(c.ready_at-c.now),0.,1.); }
        if (duration>0) { f.end=c.began+duration; f.progress=std::clamp((c.now-c.began)/duration,0.,1.); }
        if(c.rise.active){
            f.end=c.rise.done?c.now:std::max(c.now+c.config.dt,c.rise.segment_began+c.rise.duration);
            f.progress=std::clamp((c.now-c.rise.segment_began)/std::max(c.rise.duration,c.config.dt),0.,1.);
        }
        if(state=="GetDown"&&c.config.lie.adaptive()) {
            // A measured settling gate has no predicted completion timestamp.
            // Never display success just because the old fixed timer expired.
            f.end=c.config.lie.simple()?c.now+c.config.dt:c.lie.release_at>=0?c.lie.release_at+c.config.lie.release_seconds:
                c.now+c.config.lie.release_seconds+c.config.dt;
            f.progress=c.lie.release_at>=0?.8+.2*std::clamp((c.now-c.lie.release_at)/c.config.lie.release_seconds,0.,1.):
                .8*std::clamp((c.now-c.lie.began)/std::max(c.lie.duration,c.config.dt),0.,1.);
        }
        publish(f);
    }
    void finish() noexcept {
        if (!worker_.joinable()) return;
        shared_->stop.store(true,std::memory_order_release);
        const auto deadline=Clock::now()+std::chrono::milliseconds(250);
        while (!shared_->done.load(std::memory_order_acquire) && Clock::now()<deadline)
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        if (shared_->done.load(std::memory_order_acquire)) worker_.join();
        else worker_.detach(); // Only owns Shared and its fd, never controller data.
    }
};
} // namespace d2_terminal
