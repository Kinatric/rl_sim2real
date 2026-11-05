#pragma once
#include "d2/config.hpp"
#include "d2/realtime.hpp"
#include "d2/transport_timing.hpp"
#include "d2/motor_diagnostics.hpp"
#include "d2/position_mapping.hpp"
#include "d2/startup_feedback.hpp"
#include "d2/enable_confirmation.hpp"
#include "atom_imu/protocol.hpp"
#include "atom_imu/reader.hpp"
#include "atom_imu/diagnostics.hpp"
#include "atom_imu/serial.hpp"
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <functional>
#include <iostream>
#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <linux/can/netlink.h>
#include <linux/rtnetlink.h>
#include <map>
#include <memory>
#include <mutex>
#include <net/if.h>
#include <poll.h>
#include <set>
#include <sstream>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

namespace d2 {
inline int64_t now_ns() {
    timespec t{}; clock_gettime(CLOCK_MONOTONIC,&t);
    return int64_t(t.tv_sec)*1000000000LL+t.tv_nsec;
}
struct Parameter { uint32_t bits=0; int64_t stamp=0; bool error=false; };
struct MotorData {
    Sensor sensor;
    uint64_t uid=0;
    uint32_t version=0;
    MotorDiagnostics diagnostics;
    bool uid_conflict=false;
    int64_t uid_stamp=0, version_stamp=0;
    std::map<uint16_t,Parameter> parameters;
};
inline bool classic_megabit_link(const std::string& name) {
    const int fd=socket(AF_NETLINK,SOCK_RAW|SOCK_CLOEXEC,NETLINK_ROUTE);
    if(fd<0) return false;
    timeval timeout{1,0}; setsockopt(fd,SOL_SOCKET,SO_RCVTIMEO,&timeout,sizeof timeout);
    struct Request { nlmsghdr header; ifinfomsg info; } request{};
    request.header.nlmsg_len=NLMSG_LENGTH(sizeof(ifinfomsg)); request.header.nlmsg_type=RTM_GETLINK;
    request.header.nlmsg_flags=NLM_F_REQUEST; request.header.nlmsg_seq=1;
    request.info.ifi_family=AF_UNSPEC; request.info.ifi_index=int(if_nametoindex(name.c_str()));
    sockaddr_nl destination{}; destination.nl_family=AF_NETLINK;
    if(!request.info.ifi_index||sendto(fd,&request,request.header.nlmsg_len,0,reinterpret_cast<sockaddr*>(&destination),sizeof destination)<0) { ::close(fd); return false; }
    alignas(nlmsghdr) char buffer[16384]; int length=int(recv(fd,buffer,sizeof buffer,0)); ::close(fd);
    bool can=false,megabit=false;
    for(auto h=reinterpret_cast<nlmsghdr*>(buffer);length>0&&NLMSG_OK(h,length);h=NLMSG_NEXT(h,length)) {
        if(h->nlmsg_type!=RTM_NEWLINK) continue;
        auto info=reinterpret_cast<ifinfomsg*>(NLMSG_DATA(h)); int attrs=IFLA_PAYLOAD(h);
        for(auto attr=IFLA_RTA(info);RTA_OK(attr,attrs);attr=RTA_NEXT(attr,attrs)) {
            if(attr->rta_type!=IFLA_LINKINFO) continue;
            int nested=RTA_PAYLOAD(attr);
            for(auto item=reinterpret_cast<rtattr*>(RTA_DATA(attr));RTA_OK(item,nested);item=RTA_NEXT(item,nested)) {
                if(item->rta_type==IFLA_INFO_KIND&&RTA_PAYLOAD(item)>=4) can=std::memcmp(RTA_DATA(item),"can\0",4)==0;
                if(item->rta_type!=IFLA_INFO_DATA) continue;
                int data_len=RTA_PAYLOAD(item);
                for(auto data=reinterpret_cast<rtattr*>(RTA_DATA(item));RTA_OK(data,data_len);data=RTA_NEXT(data,data_len))
                    if(data->rta_type==IFLA_CAN_BITTIMING&&RTA_PAYLOAD(data)>=sizeof(can_bittiming)) {
                        can_bittiming timing{}; std::memcpy(&timing,RTA_DATA(data),sizeof timing); megabit=timing.bitrate==1000000;
                    }
            }
        }
    }
    return can&&megabit;
}
class CanBus {
public:
    explicit CanBus(std::string name, uint8_t host,int cpu,int priority) : name_(std::move(name)),host_(host) {
        if(!classic_megabit_link(name_)) throw std::runtime_error("Kernel CAN bitrate is not 1000000: "+name_);
        lock_=::open(("/tmp/d2-can-"+name_+".lock").c_str(),O_CREAT|O_RDWR|O_CLOEXEC,0600);
        if(lock_<0||flock(lock_,LOCK_EX|LOCK_NB)) { close(); throw std::runtime_error("CAN already owned: "+name_); }
        fd_=socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);
        if(fd_<0) { close(); throw std::runtime_error("CAN socket failed"); }
        ifreq ifr{}; std::strncpy(ifr.ifr_name,name_.c_str(),IFNAMSIZ-1);
        if(ioctl(fd_,SIOCGIFFLAGS,&ifr)<0||!(ifr.ifr_flags&IFF_UP)) { close(); throw std::runtime_error("CAN must be UP: "+name_); }
        if(ioctl(fd_,SIOCGIFMTU,&ifr)<0||ifr.ifr_mtu!=CAN_MTU) { close(); throw std::runtime_error("Classic CAN MTU required: "+name_); }
        int buffer=65536;
        if(setsockopt(fd_,SOL_SOCKET,SO_RCVBUF,&buffer,sizeof buffer)) {close();throw std::runtime_error("CAN receive buffer setup failed");}
        int timestamp=1;
        if(setsockopt(fd_,SOL_SOCKET,SO_TIMESTAMPNS,&timestamp,sizeof timestamp)) {close();throw std::runtime_error("CAN kernel timestamp unavailable");}
        int overflow=1;
        if(setsockopt(fd_,SOL_SOCKET,SO_RXQ_OVFL,&overflow,sizeof overflow)) { close(); throw std::runtime_error("CAN drop accounting failed"); }
        can_err_mask_t errors=CAN_ERR_MASK;
        if(setsockopt(fd_,SOL_CAN_RAW,CAN_RAW_ERR_FILTER,&errors,sizeof errors)) { close(); throw std::runtime_error("CAN error subscription failed"); }
        sockaddr_can address{}; address.can_family=AF_CAN; address.can_ifindex=int(if_nametoindex(name_.c_str()));
        if(!address.can_ifindex||bind(fd_,reinterpret_cast<sockaddr*>(&address),sizeof address)) { close(); throw std::runtime_error("CAN bind failed: "+name_); }
        running_=true;
        try {
            thread_=std::thread([this,cpu,priority]{
                try {pin_current_thread(cpu);set_fifo_priority(priority);started_=1;receive();}
                catch(...) {unavailable=true;started_=-1;}
            });
            if(!wait_receiver_start(started_))throw std::runtime_error("CAN RX realtime startup failed: "+name_);
        } catch(...) {close();throw;}
    }
    ~CanBus(){ close(); }
    CanBus(const CanBus&)=delete;
    CanBus& operator=(const CanBus&)=delete;
    std::atomic<uint64_t> tx_ok{0}, tx_fail{0}, rx_ok{0}, rx_invalid{0}, rx_dropped{0}, errors{0}, rx_stale{0};
    std::atomic<bool> unavailable{false};
    bool send(const robstride::Frame& f) {
        can_frame frame{}; frame.can_id=f.id|CAN_EFF_FLAG; frame.can_dlc=8;
        std::memcpy(frame.data,f.data.data(),8);
        const auto count=::send(fd_,&frame,sizeof frame,MSG_DONTWAIT|MSG_NOSIGNAL);
        if(count!=sizeof frame) { ++tx_fail; unavailable=true; return false; }
        ++tx_ok; return true;
    }
    MotorData data(uint8_t id) { std::lock_guard<PriorityMutex> lock(mutex_); return data_[id]; }
    Sensor sensor(uint8_t id) { std::lock_guard<PriorityMutex> lock(mutex_); return data_[id].sensor; }
    std::array<Sensor,3> sensors(const std::array<uint8_t,3>& ids) {
        std::lock_guard<PriorityMutex> lock(mutex_);
        return {data_[ids[0]].sensor,data_[ids[1]].sensor,data_[ids[2]].sensor};
    }
    void close() {
        running_=false; if(thread_.joinable()) thread_.join();
        if(fd_>=0) ::close(fd_);
        fd_=-1;
        if(lock_>=0) ::close(lock_);
        lock_=-1;
    }
private:
    void receive() {
        KernelTimestampMapper mapper;
        timespec real{},mono{};clock_gettime(CLOCK_MONOTONIC,&mono);clock_gettime(CLOCK_REALTIME,&real);
        int64_t ignored=0;mapper.map(0,int64_t(real.tv_sec)*1'000'000'000+real.tv_nsec,int64_t(mono.tv_sec)*1'000'000'000+mono.tv_nsec,ignored);
        while(running_) {
            pollfd p{fd_,POLLIN,0}; int ready=poll(&p,1,5);
            if(ready<0) { if(errno==EINTR) continue; ++errors; unavailable=true; break; }
            if(!ready) continue;
            if(p.revents&(POLLERR|POLLHUP|POLLNVAL)) { ++errors; unavailable=true; break; }
            int drained=0;
            for(;drained<128;++drained) {
                can_frame f{}; iovec iov{&f,sizeof f}; alignas(cmsghdr) char ancillary[CMSG_SPACE(sizeof(uint32_t))+CMSG_SPACE(sizeof(timespec))]{};
                msghdr envelope{}; envelope.msg_iov=&iov; envelope.msg_iovlen=1;
                envelope.msg_control=ancillary; envelope.msg_controllen=sizeof ancillary;
                auto n=recvmsg(fd_,&envelope,MSG_DONTWAIT);
                if(n<0 && (errno==EAGAIN||errno==EWOULDBLOCK)) break;
                if(n<0&&errno==EINTR)continue;
                if(n<0) {++errors;unavailable=true;break;}
                if(n!=sizeof f||(envelope.msg_flags&(MSG_TRUNC|MSG_CTRUNC))) {++rx_invalid;continue;}
                int64_t kernel_real=0;
                for(auto c=CMSG_FIRSTHDR(&envelope);c;c=CMSG_NXTHDR(&envelope,c)) {
                    if(c->cmsg_level==SOL_SOCKET&&c->cmsg_type==SO_RXQ_OVFL&&c->cmsg_len>=CMSG_LEN(sizeof(uint32_t))) {
                        uint32_t dropped=0; std::memcpy(&dropped,CMSG_DATA(c),sizeof dropped); rx_dropped=dropped;
                    }
                    if(c->cmsg_level==SOL_SOCKET&&c->cmsg_type==SO_TIMESTAMPNS&&c->cmsg_len>=CMSG_LEN(sizeof(timespec))) {
                        timespec time{};std::memcpy(&time,CMSG_DATA(c),sizeof time);
                        kernel_real=int64_t(time.tv_sec)*1'000'000'000+time.tv_nsec;
                    }
                }
                if(f.can_id&CAN_ERR_FLAG) {++errors;if(fatal_can_error(f.can_id))unavailable=true;continue;}
                timespec real{},mono{};clock_gettime(CLOCK_MONOTONIC,&mono);clock_gettime(CLOCK_REALTIME,&real);
                int64_t stamp=0;
                if(!mapper.map(kernel_real,int64_t(real.tv_sec)*1'000'000'000+real.tv_nsec,
                               int64_t(mono.tv_sec)*1'000'000'000+mono.tv_nsec,stamp)) {++rx_stale;continue;}
                robstride::Frame wire; wire.id=f.can_id&CAN_EFF_MASK; wire.extended=f.can_id&CAN_EFF_FLAG;
                wire.remote=f.can_id&CAN_RTR_FLAG; wire.size=f.can_dlc;
                std::memcpy(wire.data.data(),f.data,8);
                auto message=robstride::decode(wire);
                if(message.kind==robstride::Kind::ignored || (message.kind!=robstride::Kind::identity&&message.host!=host_)) {
                    ++rx_invalid; continue;
                }
                ++rx_ok;
                std::lock_guard<PriorityMutex> lock(mutex_); auto& d=data_[message.motor];
                if(message.kind==robstride::Kind::identity) {
                    if(d.uid&&d.uid!=message.uid) d.uid_conflict=true;
                    d.uid=message.uid; d.uid_stamp=stamp;
                }
                else if(message.kind==robstride::Kind::version) { d.version=message.bits; d.version_stamp=stamp; }
                else if(message.kind==robstride::Kind::parameter) d.parameters[message.index]={message.bits,stamp,message.parameter_error};
                else if(message.kind==robstride::Kind::fault) {
                    d.diagnostics.observe(message,stamp);
                    d.sensor.flags=d.diagnostics.fault_flags(d.sensor.flags);
                }
                // Type 24 has a conflicting velocity range in the manual; never use it for control freshness.
                else if(message.kind==robstride::Kind::feedback && (wire.id>>24)==2) {
                    d.diagnostics.observe_feedback(message.flags,stamp);
                    d.sensor={message.position,message.velocity,message.torque,message.temperature,stamp,d.diagnostics.fault_flags(message.flags),message.mode};
                }
            }
            // Four equal-priority receivers share CPU6. A permanently ready
            // bus must let the other three receivers run after its budget.
            if(drained==128)sched_yield();
        }
    }
    std::string name_; uint8_t host_;
    int fd_=-1,lock_=-1;
    std::atomic<bool> running_{false}; std::atomic<int> started_{0}; std::thread thread_; PriorityMutex mutex_;
    std::array<MotorData,256> data_{};
};

inline void copy_imu_sample(Snapshot& s,const atom_imu::TimedSample& value,bool connected) {
    s.imu_stamp=value.stamp_ns; s.imu_receipt_ns=value.receipt_ns;
    s.imu_device_us=value.sample.time_us; s.imu_sequence=value.sequence;
    s.imu_connected=connected; s.quaternion=value.sample.q; s.gyro=value.sample.gyro;
    s.acceleration=value.sample.accel;s.acceleration_valid=connected&&value.sequence>0;
    for(double a:s.acceleration)s.acceleration_valid=s.acceleration_valid&&std::isfinite(a);
}

class Imu {
public:
    explicit Imu(const Config& c) : rotation_(atom_imu::mount_quaternion(c.mount)), gyro_sign_(c.gyro_sign) {
        open_started_ns_=now_ns(); session_id_=++next_session_id_;
        serial_.open(c.imu_port,c.baud); running_=true; connected_=true;
        stats_.receive.session_id=session_id_; stats_.receive.open_started_ns=open_started_ns_;
        try {
            thread_=std::thread([this,cpu=c.imu_cpu,priority=c.imu_priority]{
                try {pin_current_thread(cpu);set_fifo_priority(priority);started_=1;loop();}
                catch(...) {std::lock_guard<PriorityMutex> lock(mutex_);connected_=false;
                    stats_.receive.error=atom_imu::ReceiveError::realtime_setup;started_=-1;}
            });
            if(!wait_receiver_start(started_))throw std::runtime_error("IMU realtime startup failed");
        } catch(...) {running_=false;if(thread_.joinable())thread_.join();throw;}
    }
    ~Imu() { stop(); }
    // Owner-thread only. Keep the final diagnostic snapshot available to the
    // writer after the reader and fd have stopped; no stale sample survives.
    void stop() {
        running_=false; if(thread_.joinable()) thread_.join();
        serial_.close();
        std::lock_guard<PriorityMutex> lock(mutex_);
        connected_=false; latest_={};
        if(!stats_.receive.stopped_ns)stats_.receive.stopped_ns=now_ns();
    }
    void copy(Snapshot& s) {
        std::lock_guard<PriorityMutex> lock(mutex_); copy_imu_sample(s,latest_,connected_);
    }
    atom_imu::ReaderStats statistics() const {
        std::lock_guard<PriorityMutex> lock(mutex_); return stats_;
    }
private:
    void loop() {
        atom_imu::Reader reader;
        reader.begin_session(session_id_,open_started_ns_);
        while(running_) {
            auto result=reader.read_once(serial_.fd());
            if(result.status==atom_imu::ReadStatus::sample) {
                // Fix the configured raw gyro convention without changing quaternion/acceleration.
                // Apply in sensor axes before rotating all fields into body axes.
                for(std::size_t i=0;i<3;++i) result.value.sample.gyro[i]*=gyro_sign_[i];
                result.value.sample=atom_imu::transform(result.value.sample,rotation_);
            }
            const auto stats=reader.stats();
            const bool terminal=result.status==atom_imu::ReadStatus::disconnected ||
                result.status==atom_imu::ReadStatus::io_error || result.status==atom_imu::ReadStatus::clock_reset;
            {
                std::lock_guard<PriorityMutex> lock(mutex_);
                stats_=stats;
                if(result.status==atom_imu::ReadStatus::sample) latest_=result.value;
                if(terminal) connected_=false;
            }
            if(terminal) break; // The control session faults; never reconnect into motion.
        }
    }
    inline static std::atomic<uint64_t> next_session_id_{0};
    uint64_t session_id_{}; int64_t open_started_ns_{};
    atom_imu::Serial serial_; std::array<double,4> rotation_; std::array<double,3> gyro_sign_;
    atom_imu::TimedSample latest_; atom_imu::ReaderStats stats_; bool connected_=false;
    mutable PriorityMutex mutex_; std::atomic<bool> running_{false}; std::atomic<int> started_{0}; std::thread thread_;
};

class Backend {
public:
    virtual ~Backend()=default;
    virtual Snapshot snapshot()=0;
    virtual void prepare(const std::function<bool()>& cancelled = {})=0;
    // Bit i is set only when the kernel accepted joint i's complete motion frame.
    virtual uint16_t send(const std::array<robstride::Command,N>&)=0;
    virtual uint16_t send_selected(const std::array<robstride::Command,N>&,uint16_t mask)=0;
    // Request only; final stop() still confirms all twelve motors before restore.
    virtual uint16_t request_stop(uint16_t mask)=0;
    virtual double wire_position(size_t, double calibrated) const { return calibrated; }
    virtual bool stop()=0;
    virtual bool restore()=0;
    virtual std::string statistics() const=0;
};

class RealBackend : public Backend {
public:
    explicit RealBackend(const Config& c, std::function<void(const char*,const std::string&)> log_sink = {})
        : config_(c), log_sink_(std::move(log_sink)) {
        for(const auto& m:c.joints) if(!buses_.count(m.bus)) buses_[m.bus]=std::make_unique<CanBus>(m.bus,c.host,c.can_rx_cpu,c.can_rx_priority);
        if(c.imu_required) imu_=std::make_unique<Imu>(c);
    }
    Snapshot snapshot() override {
        Snapshot s;
        for(size_t leg=0;leg<N;leg+=3) {
            const auto& a=config_.joints[leg];
            const auto data=buses_.at(a.bus)->sensors({a.id,config_.joints[leg+1].id,config_.joints[leg+2].id});
            for(size_t j=0;j<3;++j) {
                const size_t i=leg+j;const auto& m=config_.joints[i];const auto& d=data[j];
                const bool ready=positions_[i].ready();
                s.joints[i]={ready?positions_[i].joint_position(m,d.q):std::numeric_limits<double>::quiet_NaN(),
                    m.joint_velocity(d.dq),m.joint_torque(d.tau),d.temperature,ready?d.stamp:0,d.flags,d.mode};
            }
        }
        for(auto& b:buses_) if(b.second->unavailable) s.transport_ok=false;
        if(imu_) imu_->copy(s);
        return s;
    }
    void prepare(const std::function<bool()>& cancelled = {}) override {
        const auto check_cancel=[&]{ if(cancelled&&cancelled()) throw std::runtime_error("D2 startup cancelled"); };
        check_cancel();
        config_.qualify_motion();
        const auto started=now_ns();
        // Inspect the complete supported ID range before enabling any mapped motor.
        for(int id=0;id<=127;++id) {
            check_cancel();
            for(auto& b:buses_) if(!b.second->send(robstride::query_identity(uint8_t(id),config_.host)))
                throw std::runtime_error("Identity scan transmission failed");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        std::set<uint64_t> discovered_uids;
        for(auto& b:buses_) {
            size_t discovered=0;
            std::ostringstream identities;
            for(int id=0;id<=127;++id) {
                const auto d=b.second->data(uint8_t(id));
                if(d.uid_stamp>=started) {
                    if(discovered) identities<<',';
                    identities<<id;
                    ++discovered;
                    if(!d.uid||!discovered_uids.insert(d.uid).second)
                        throw std::runtime_error("Zero or duplicate discovered motor UID");
                }
                if(d.uid_conflict) throw std::runtime_error("Multiple UIDs replied on one CAN ID");
            }
            if(discovered!=3) {
                std::ostringstream message;
                message<<"CAN identity discovery failed: "<<b.first<<" expected 3 motors; found "
                       <<discovered<<" IDs=["<<identities.str()<<"]; missing mapped motors:";
                for(const auto& m:config_.joints)
                    if(m.bus==b.first && b.second->data(m.id).uid_stamp<started)
                        message<<' '<<m.name<<"(ID="<<int(m.id)<<')';
                throw std::runtime_error(message.str());
            }
        }
        wait([&]{ for(const auto& m:config_.joints) {
            const auto d=buses_.at(m.bus)->data(m.id);
            if(d.uid_stamp<started||d.uid_conflict) return false;
        } return true; },500,"CAN ID discovery verification failed");
        if(!stop()) throw std::runtime_error("Initial STOP not confirmed");
        for(const auto& m:config_.joints) {
            check_cancel();
            auto stamp=now_ns(); must_send(m,robstride::read_version(m.id,config_.host));
            wait([&]{auto d=buses_.at(m.bus)->data(m.id); return d.version_stamp>=stamp;},200,"Firmware reply missing");
            const auto version=buses_.at(m.bus)->data(m.id).version;
            if(config_.commissioning_test&&m.firmware=="runtime_discovery") {
                if(!version) throw std::runtime_error("Invalid firmware response: "+m.name);
                if(log_sink_) {
                    std::ostringstream text; text<<"firmware "<<m.bus<<" id="<<int(m.id)<<" version=0x"<<std::hex<<version;
                    log_sink_("INFO",text.str());
                } else std::cout<<"[D2] firmware "<<m.bus<<" id="<<int(m.id)<<" version=0x"<<std::hex<<version<<std::dec<<'\n';
            } else if(version!=std::stoul(m.firmware,nullptr,0)) throw std::runtime_error("Firmware identity changed");
        }
        // Determine each startup turn before any parameter write or enable.
        // Query mechPos and cross-check fresh, stopped Type2 feedback, whose
        // wire coordinate is also used by outbound position commands.
        for(size_t i=0;i<N;++i) {
            check_cancel();
            const auto& m=config_.joints[i];
            const double raw=robstride::bits_float(read_param(m,0x7019));
            const auto stamp=now_ns(); must_send(m,robstride::stop(m.id,config_.host));
            wait([&]{return buses_.at(m.bus)->sensor(m.id).stamp>=stamp;},200,"Alignment STOP feedback missing");
            const auto f=buses_.at(m.bus)->sensor(m.id);
            if(f.mode!=0||f.flags||!std::isfinite(f.dq)||std::abs(f.dq)>.5) {
                std::ostringstream message;
                message<<"Startup alignment requires stationary stopped feedback: "<<m.name
                       <<"; bus="<<m.bus<<" id="<<int(m.id)
                       <<" mode="<<int(f.mode)<<" flags=0x"<<std::hex<<int(f.flags)<<std::dec
                       <<" dq="<<f.dq<<" rad/s; require mode=0, flags=0, finite |dq|<=0.5";
                throw std::runtime_error(message.str());
            }
            try { positions_[i].initialize(m,raw,f.q); }
            catch(const std::exception& e) { throw std::runtime_error(m.name+": "+e.what()); }
            if(log_sink_) {
                std::ostringstream text; text<<"[D2 turn] "<<m.name<<" "<<m.bus<<'/'<<int(m.id)
                    <<" mechPos="<<raw<<" type2="<<f.q<<" turns="<<positions_[i].turns()
                    <<" q="<<positions_[i].joint_position(m,f.q)<<" rad (RAM only)";
                log_sink_("INFO",text.str());
            } else std::cout<<"[D2 turn] "<<m.name<<" "<<m.bus<<'/'<<int(m.id)
                <<" mechPos="<<raw<<" type2="<<f.q<<" turns="<<positions_[i].turns()
                <<" q="<<positions_[i].joint_position(m,f.q)<<" rad (RAM only)\n";
        }
        // Snapshot every value before the first mutation, and restore only after confirmed STOP.
        for(size_t i=0;i<N;++i) for(auto index:{0x7005,0x700B,0x7028}) saved_[i][uint16_t(index)]=read_param(config_.joints[i],uint16_t(index));
        saved_valid_=true;
        for(size_t i=0;i<N;++i) {
            check_cancel();
            const auto& m=config_.joints[i];
            write_verify(m,0x7005,0);
            write_verify(m,0x700B,robstride::float_bits(
                float(config_.active_torque_limit_nm)));
            write_verify(m,0x7028,2000); // RS06 manual: 20000 = 1 s; 2000 = 100 ms.
        }
        // Refresh early replies while waiting for slower motors. A confirmed
        // shutdown STOP alone does not establish a fresh twelve-joint pose.
        auto feedback=collect_startup_feedback(config_.joints,config_.temperature_limit_c,
            config_.tilt_limit_rad,config_.imu_required,[&]{return snapshot();},
            [&]{return request_stop(ALL_JOINTS);},[]{return now_ns();},
            []{std::this_thread::sleep_for(std::chrono::milliseconds(1));},
            [&]{return cancelled&&cancelled();});
        if(feedback.status==StartupFeedbackStatus::cancelled)
            throw std::runtime_error("D2 startup cancelled");
        if(feedback.status!=StartupFeedbackStatus::ready) {
            report_startup_feedback(feedback);
            throw std::runtime_error(feedback.error);
        }
        check_cancel();
        // Revalidate at the handoff, before any logging/formatting or ENABLE.
        // If this thread was delayed, never enable from the old accepted pose.
        feedback.snapshot=snapshot();feedback.checked=now_ns();
        feedback.error=startup_handoff_error(feedback.snapshot,config_.joints,feedback.started,feedback.checked,
            config_.temperature_limit_c,config_.tilt_limit_rad,config_.imu_required);
        if(!feedback.error.empty()) {
            feedback.error="Pre-enable handoff: "+feedback.error;
            report_startup_feedback(feedback);
            throw std::runtime_error(feedback.error);
        }
        // Defer successful startup messages until after enable confirmation:
        // console work must not age the pre-enable snapshot or delay heartbeat.
        const auto report_ready=[&] {
            const auto& s=feedback.snapshot;
            if(config_.commissioning_test) {
                for(size_t i=0;i<N;++i) {
                    const auto& m=config_.joints[i]; const double q=s.joints[i].q;
                    if(q<m.soft_lower||q>m.soft_upper) {
                        if(log_sink_) {
                            std::ostringstream text; text<<m.name<<" start q="<<q<<" rad accepted outside target soft limits; inward transition on 0";
                            log_sink_("NOTE",text.str());
                        } else std::cout<<"[D2] "<<m.name<<" start q="<<q<<" rad accepted outside target soft limits; inward transition on 0\n";
                    }
                }
                std::ostringstream text;
                text<<"pre-enable feedback OK; canTimeout=2000 verified on all 12 motors; refresh_rounds="
                    <<feedback.rounds<<" checks="<<feedback.checks<<" wait_ms="<<double(feedback.checked-feedback.started)/1e6;
                emit_diagnostic("INFO",text.str());
            }
        };
        std::array<robstride::Command,N> damping{};
        for(size_t i=0;i<N;++i)
            damping[i]=config_.joints[i].passive_command(PASSIVE_KD);
        auto confirmation=confirm_enable([&]{return snapshot();},
            [&](size_t i){const auto&m=config_.joints[i];return buses_.at(m.bus)->send(robstride::enable(m.id,config_.host));},
            [&]{return send(damping);},[&](const Snapshot& measured,int64_t checked){
                auto checked_state=measured;
                for(size_t i=0;i<N;++i){auto&a=checked_state.joints[i];
                    if(a.mode!=0&&a.mode!=2)return std::string("Invalid mode during enable: ")+config_.joints[i].name;
                    if(a.mode==0)a.mode=2; // Running/stopped mix is valid only during this handshake.
                }
                const auto fault=health_fault(checked_state,config_.joints,checked,config_.active_torque_limit_nm,
                    config_.temperature_limit_c,config_.check_calf_feedback_limits,config_.imu_required);
                return fault?"Enable feedback safety code "+std::to_string(fault):std::string{};
            },[]{return now_ns();},[](int64_t ns){std::this_thread::sleep_for(std::chrono::nanoseconds(ns));},
            [&]{return cancelled&&cancelled();},[&](size_t i,unsigned attempt,uint16_t confirmed){
                if(i<N){const auto&m=config_.joints[i];emit_diagnostic("WARNING","Enable retry: "+m.name+" "+m.bus+"/"+
                    std::to_string(m.id)+", attempt="+std::to_string(attempt)+"/3");}
                else {unsigned count=0;for(size_t j=0;j<N;++j)count+=(confirmed>>j)&1U;
                    emit_diagnostic("INFO","Enable confirmed: "+std::to_string(count)+"/12");}
            });
        if(confirmation.success){report_ready();return;}
        const auto& last_enable_feedback=confirmation.snapshot;
        const auto start=confirmation.started,last_enable_check=confirmation.checked;
        const auto enable_checks=confirmation.checks;
        // Report the last snapshot actually checked, before STOP overwrites its
        // modes. The log sink queues these bounded events to the display/ROS worker.
        const auto emit=[&](const std::string& message) {
            if(log_sink_)log_sink_("ERROR",message);
            else std::cerr<<"[D2] "<<message<<'\n';
        };
        std::ostringstream failure;
        failure<<"Enable was not confirmed by all twelve motors; reason="<<confirmation.error<<"; unconfirmed:";
        for(size_t i=0;i<N;++i) {
            const auto& m=config_.joints[i];const auto& sensor=last_enable_feedback.joints[i];
            const bool acknowledged=confirmation.attempts[i]>0&&feedback_fresh(sensor,last_enable_check)&&
                enable_feedback_confirmed(sensor,confirmation.first_sent[i]);
            if(acknowledged)continue;
            failure<<' '<<m.name<<'('<<m.bus<<'/'<<int(m.id)<<')';
            const auto data=buses_.at(m.bus)->data(m.id);
            std::ostringstream detail;
            detail<<"enable feedback: "<<enable_feedback_detail(m,sensor,confirmation.first_sent[i],last_enable_check)
                  <<" attempts="<<confirmation.attempts[i]<<"/3"
                  <<" type21_fault=0x"<<std::hex<<data.diagnostics.latched_fault
                  <<" type21_warning=0x"<<data.diagnostics.latched_warning;
            emit(detail.str());
        }
        failure<<"; checks="<<enable_checks<<" last_check_ms="<<double(last_enable_check-start)/1e6;
        for(const auto& item:buses_) {
            const auto& bus=*item.second;
            std::ostringstream detail;
            detail<<"enable transport: "<<item.first<<" tx_failed="<<bus.tx_fail.load()
                  <<" rx_rejected="<<bus.rx_invalid.load()<<" rx_stale="<<bus.rx_stale.load()
                  <<" rx_dropped="<<bus.rx_dropped.load()<<" can_errors="<<bus.errors.load()
                  <<" unavailable="<<bus.unavailable.load();
            emit(detail.str());
        }
        throw std::runtime_error(failure.str());
    }
    uint16_t send(const std::array<robstride::Command,N>& commands) override {
        return send_selected(commands,0x0fff);
    }
    uint16_t send_selected(const std::array<robstride::Command,N>& commands,uint16_t mask) override {
        // Validate/encode the whole batch before sending any joint's frame.
        std::array<robstride::Frame,N> frames;
        for(size_t i=0;i<N;++i) {
            if(!(mask&(1U<<i)))continue;
            auto wire=commands[i]; wire.position=wire_position(i,wire.position);
            frames[i]=robstride::control(config_.joints[i].id,wire);
        }
        uint16_t accepted=0;
        for(size_t i=0;i<N;++i) { const auto& m=config_.joints[i];
            if(!(mask&(1U<<i)))continue;
            if(buses_.at(m.bus)->send(frames[i])) accepted|=uint16_t(1U<<i); }
        return accepted;
    }
    uint16_t request_stop(uint16_t mask) override {
        uint16_t accepted=0;
        for(size_t i=0;i<N;++i)if(mask&(1U<<i)) {
            const auto& m=config_.joints[i];
            if(buses_.at(m.bus)->send(robstride::stop(m.id,config_.host)))accepted|=uint16_t(1U<<i);
        }
        return accepted;
    }
    double wire_position(size_t i,double calibrated) const override {
        return positions_.at(i).wire_position(calibrated);
    }
    bool stop() override {
        const auto result=confirm_stop([&] {
            std::array<Sensor,N> feedback{};
            for(size_t i=0;i<N;++i) {const auto& m=config_.joints[i];
                feedback[i]=buses_.at(m.bus)->sensor(m.id);
            }
            return feedback;
        },[&](uint16_t mask){return request_stop(mask);},[]{return now_ns();},
            [](int64_t ns){std::this_thread::sleep_for(std::chrono::nanoseconds(ns));});
        if(result.confirmed) {
            if(result.retries)emit_diagnostic("NOTE","STOP confirmed after targeted_retries="+
                std::to_string(result.retries)+" elapsed_ms="+
                std::to_string(double(result.checked-result.started)/1e6));
            return true;
        }
        std::ostringstream failure;
        failure<<"STOP not confirmed; targeted_retries="<<result.retries<<" checks="<<result.checks
            <<" elapsed_ms="<<double(result.checked-result.started)/1e6
            <<" pending_mask=0x"<<std::hex<<result.pending
            <<" send_failed_mask=0x"<<result.send_failed
            <<" last_requested_mask=0x"<<result.last_requested
            <<" last_sent_mask=0x"<<result.last_sent<<std::dec<<" unconfirmed:";
        for(size_t i=0;i<N;++i)if(result.pending&(1U<<i)) {
            const auto& m=config_.joints[i];failure<<' '<<m.name<<'('<<m.bus<<'/'<<int(m.id)<<')';
        }
        emit_diagnostic("ERROR",failure.str());
        for(size_t i=0;i<N;++i)
            emit_diagnostic("ERROR","STOP feedback: "+stopped_feedback_detail(
                config_.joints[i],result.feedback[i],result.started,result.checked));
        return false;
    }
    bool restore() override {
        if(!saved_valid_) return true;
        if(!stop()) return false;
        try {
            for(size_t i=0;i<N;++i) for(auto index:{0x7005,0x700B}) write_verify(config_.joints[i],uint16_t(index),saved_[i].at(uint16_t(index)));
            // The old timeout, possibly disabled, is always restored last.
            for(size_t i=0;i<N;++i) write_verify(config_.joints[i],0x7028,saved_[i].at(0x7028));
            saved_valid_=false; return true;
        } catch(...) { return false; }
    }
    std::string statistics() const override {
        uint64_t tx=0,fail=0,rx=0,bad=0,errors=0,dropped=0; std::string buses="[";
        for(const auto& p:buses_) {
            const auto& b=*p.second; tx+=b.tx_ok; fail+=b.tx_fail; rx+=b.rx_ok; bad+=b.rx_invalid; errors+=b.errors; dropped+=b.rx_dropped;
            if(buses.size()>1) buses+=",";
            buses+="{\"interface\":\""+p.first+"\",\"tx_success\":"+std::to_string(b.tx_ok)+",\"tx_failed\":"+std::to_string(b.tx_fail)+
                ",\"rx_valid\":"+std::to_string(b.rx_ok)+",\"rx_rejected\":"+std::to_string(b.rx_invalid)+
                ",\"rx_dropped\":"+std::to_string(b.rx_dropped)+",\"can_errors\":"+std::to_string(b.errors)+",\"rx_stale\":"+std::to_string(b.rx_stale)+",\"unavailable\":"+(b.unavailable?"true":"false")+"}";
        }
        std::string turns="[",warnings="[",faults="[";
        const auto checked=now_ns();
        for(size_t i=0;i<N;++i) {
            if(i) {turns+=",";warnings+=",";}
            turns+=positions_[i].ready()?std::to_string(positions_[i].turns()):"null";
            const auto& m=config_.joints[i];
            const auto data=buses_.at(m.bus)->data(m.id);const auto& diagnostic=data.diagnostics;
            warnings+=std::to_string(diagnostic.latched_warning);
            if(diagnostic.last_type2_fault||diagnostic.latched_fault) {
                if(faults.size()>1)faults+=",";
                faults+="{\"joint\":\""+m.name+"\",\"can\":\""+m.bus+"/"+std::to_string(m.id)+
                    "\",\"type2_fault_bits\":"+std::to_string(diagnostic.last_type2_fault)+
                    ",\"type21_fault_bits\":"+std::to_string(diagnostic.latched_fault)+
                    ",\"type2_age_ms\":"+std::to_string(diagnostic.type2_fault_stamp?double(checked-diagnostic.type2_fault_stamp)/1e6:-1)+
                    ",\"type21_age_ms\":"+std::to_string(diagnostic.type21_fault_stamp?double(checked-diagnostic.type21_fault_stamp)/1e6:-1)+"}";
            }
        }
        const auto imu=imu_ ? imu_->statistics() : atom_imu::ReaderStats{};
        return "\"startup_turns\":"+turns+"],\"motor_warning_bits\":"+warnings+"],\"motor_faults\":"+faults+"],\"tx_success\":"+std::to_string(tx)+",\"tx_failed\":"+std::to_string(fail)+",\"rx_valid\":"+std::to_string(rx)+
            ",\"rx_rejected\":"+std::to_string(bad)+",\"rx_dropped\":"+std::to_string(dropped)+",\"can_errors\":"+std::to_string(errors)+",\"buses\":"+buses+"]"+
            ",\"imu\":"+(imu_ ? "{\"rx_valid\":"+std::to_string(imu.valid)+",\"crc_errors\":"+std::to_string(imu.crc_errors)+
            ",\"invalid\":"+std::to_string(imu.invalid)+",\"discarded\":"+std::to_string(imu.discarded)+
            ",\"duplicates\":"+std::to_string(imu.duplicates)+",\"overruns\":"+std::to_string(imu.overruns)+
            ",\"clock_resets\":"+std::to_string(imu.clock_resets)+",\"io_errors\":"+std::to_string(imu.io_errors)+",\"receive\":"+atom_imu::receive_diagnostics_json(imu)+"}" : "null");
    }
private:
    void emit_diagnostic(const char* level,const std::string& text) {
        if(log_sink_)log_sink_(level,text);else std::cerr<<"[D2] "<<text<<'\n';
    }
    void report_startup_feedback(const StartupFeedbackResult& result) {
        std::ostringstream text;
        text<<result.error<<"; refresh_rounds="<<result.rounds<<" checks="<<result.checks
            <<" elapsed_ms="<<double(result.checked-result.started)/1e6
            <<" pending_mask=0x"<<std::hex<<startup_feedback_pending(result.snapshot,result.started,result.checked)
            <<" last_sent_mask=0x"<<result.sent;
        emit_diagnostic("ERROR",text.str());
        const auto report=[&](const char* phase,const Snapshot& s,int64_t checked) {
            for(size_t i=0;i<N;++i) {
                auto reason=stopped_joint_error(s.joints[i],config_.joints[i],checked,config_.temperature_limit_c);
                if(s.joints[i].stamp<result.started)reason+=(reason.empty()?"":",")+std::string("before_request");
                emit_diagnostic("ERROR",std::string("pre-enable ")+phase+": "+
                    stopped_feedback_detail(config_.joints[i],s.joints[i],result.started,checked)+
                    " reason="+(reason.empty()?"OK":reason));
            }
            std::ostringstream detail;
            detail<<"pre-enable "<<phase<<" transport_ok="<<s.transport_ok<<" imu_required="<<config_.imu_required
                <<" imu_connected="<<s.imu_connected<<" imu_sample_age_ms="<<double(checked-s.imu_stamp)/1e6
                <<" imu_receipt_age_ms="<<double(checked-s.imu_receipt_ns)/1e6;
            emit_diagnostic("ERROR",detail.str());
        };
        if(result.first_pending_checked)report("first_pending",result.first_pending_snapshot,result.first_pending_checked);
        report("failed",result.snapshot,result.checked);
    }
    void must_send(const Mapping& m,const robstride::Frame& f) { if(!buses_.at(m.bus)->send(f)) throw std::runtime_error("CAN send failed: "+m.name); }
    template<class F> void wait(F condition,int ms,const char* message) {
        auto end=now_ns()+int64_t(ms)*1000000;
        while(now_ns()<end) { if(condition()) return; std::this_thread::sleep_for(std::chrono::milliseconds(1)); }
        throw std::runtime_error(message);
    }
    uint32_t read_param(const Mapping& m,uint16_t index) {
        auto stamp=now_ns(); must_send(m,robstride::read_parameter(m.id,config_.host,index));
        Parameter value;
        wait([&]{ auto d=buses_.at(m.bus)->data(m.id); auto it=d.parameters.find(index);
            if(it==d.parameters.end()) return false;
            value=it->second;
            return value.stamp>=stamp;
        },200,"Parameter reply missing");
        if(value.error) throw std::runtime_error("Motor rejected parameter read");
        return value.bits;
    }
    void write_verify(const Mapping& m,uint16_t index,uint32_t value) {
        must_send(m,robstride::write_parameter(m.id,config_.host,index,value));
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
        const auto read=read_param(m,index);
        if(index==0x7005 ? (read&255)!=(value&255) : read!=value) throw std::runtime_error("Parameter readback mismatch");
    }
    Config config_; std::map<std::string,std::unique_ptr<CanBus>> buses_; std::unique_ptr<Imu> imu_;
    std::function<void(const char*,const std::string&)> log_sink_;
    std::array<StartupPosition,N> positions_{};
    bool saved_valid_=false; std::array<std::map<uint16_t,uint32_t>,N> saved_;
};

class SimBackend : public Backend {
public:
    explicit SimBackend(const Config& config, std::string fault = {},
                        const std::array<double,N>* initial_pose=nullptr)
        : mappings_(config.joints), torque_limit_nm_(config.active_torque_limit_nm), temperature_limit_c_(config.temperature_limit_c),
          fault_(std::move(fault)),dt_(double(config.motor_period_ns())/1e9),imu_enabled_(config.imu_required) {
        constexpr std::array<double,N> initial{
            .1,.8,-1.5,-.1,.8,-1.5,.1,1.,-1.5,-.1,1.,-1.5};
        for(size_t i=0;i<N;++i) data_.joints[i].q=initial_pose?(*initial_pose)[i]:initial[i];
        if(fault_=="folded_feedback_pose")data_.joints[5].q=-2.73594824046;
    }
    Snapshot snapshot() override {
        auto now=now_ns(); auto s=data_;
        for(size_t i=0;i<N;++i) {auto& a=s.joints[i];a.stamp=now;a.mode=(enabled_&(1U<<i))?2:0;a.temperature=30;}
        if(imu_enabled_) {
            s.imu_stamp=now;s.imu_receipt_ns=now;s.imu_device_us=uint64_t(now/1000);
            s.imu_sequence=++imu_sequence_;s.imu_connected=true;
            // The interface fixture has an upright, stationary body. Publish
            // SI specific force including gravity, as the physical IMU does.
            // This is not a body/contact dynamics simulation (use MuJoCo).
            s.acceleration={0,0,9.80665};s.acceleration_valid=true;
        }
        if(fault_active()) {
            if(fault_=="feedback_drop") s.joints[3].stamp=now-30000000;
            if(fault_=="stale_before_send") s.joints[3].stamp=now-19000000;
            if(fault_=="bus_disconnect") s.transport_ok=false;
            if(fault_=="motor_fault") s.joints[5].flags=1;
            if(imu_enabled_ && fault_=="imu_stale") s.imu_stamp=now-30000000;
            if(imu_enabled_ && fault_=="imu_receipt_stale") s.imu_receipt_ns=now-30000000;
            if(imu_enabled_ && (fault_=="imu_disconnect"||fault_=="imu_clock_reset")) s.imu_connected=false;
            if(fault_=="overtemperature") s.joints[2].temperature=temperature_limit_c_;
            if(fault_=="motor_mode")s.joints[0].mode=0;
            if(fault_=="overspeed")s.joints[0].dq=mappings_[0].max_velocity+1;
            if(fault_=="over_torque")s.joints[0].tau=torque_limit_nm_+2;
            if(fault_=="position_limit")s.joints[0].q=mappings_[0].hard_upper+.1;
            if(fault_=="invalid_feedback")s.joints[0].q=NAN;
            if(fault_=="imu_invalid")s.quaternion[0]=NAN;
            if(!s.imu_connected)s.acceleration_valid=false;
        }
        // Reproduce the actual late left-rear pair only after the FSM can enter RL.
        if(armed_&&fault_.rfind("feedback_damping",0)==0&&now-started_>=9'000'000'000) {
            const auto age=now-started_-9'000'000'000;
            if(age<80'000'000 || fault_=="feedback_damping_persistent")
                for(size_t i:{7,8})s.joints[i].stamp=started_+9'000'000'000-25'000'000;
            if(fault_=="feedback_damping_hot"&&age>300'000'000)s.joints[0].temperature=120;
            if(fault_=="feedback_damping_later_drop"&&age>300'000'000)s.joints[0].stamp=now-25'000'000;
        }
        return s;
    }
    void prepare(const std::function<bool()>& cancelled = {}) override {
        if(cancelled&&cancelled()) throw std::runtime_error("D2 startup cancelled");
        armed_=true;enabled_=0x0fff; started_=now_ns();
    }
    uint16_t send(const std::array<robstride::Command,N>& commands) override {
        return send_selected(commands,0x0fff);
    }
    uint16_t send_selected(const std::array<robstride::Command,N>& commands,uint16_t mask) override {
        if(fault_active()&&fault_=="send_fail") { ++failed_; return 0; }
        if(fault_=="feedback_damping_send_fail"&&now_ns()-started_>=9'000'000'000)mask&=~1U;
        const double dt=dt_;
        for(size_t i=0;i<N;++i) {
            if(!(mask&(1U<<i)))continue;
            const auto& mapping=mappings_[i];
            const auto& command=commands[i];
            const double target_q=mapping.joint_position(command.position);
            const double target_dq=mapping.joint_velocity(command.velocity);
            const double kp=command.kp*mapping.ratio*mapping.ratio;
            const double kd=command.kd*mapping.ratio*mapping.ratio;
            const double tau_ff=mapping.joint_torque(command.torque);
            const double requested=kp*(target_q-data_.joints[i].q)+
                kd*(target_dq-data_.joints[i].dq)+tau_ff;
            const double tau=std::clamp(requested,-torque_limit_nm_,torque_limit_nm_);
            // A deterministic joint-space plant for software validation. The
            // control law itself is the same law executed inside the RS06.
            // This is an interface/safety plant, not a dynamics claim.  Use
            // enough passive damping to keep a bounded RS06 PD target from
            // creating an artificial velocity-limit trip in the unit plant.
            const double acceleration=tau-4.0*data_.joints[i].dq;
            data_.joints[i].dq+=acceleration*dt;
            data_.joints[i].q+=data_.joints[i].dq*dt;
            data_.joints[i].tau=tau;
        }
        for(size_t i=0;i<N;++i)if(mask&(1U<<i))++tx_;
        return mask;
    }
    uint16_t request_stop(uint16_t mask) override {enabled_&=~mask;return mask;}
    bool stop() override { armed_=false;enabled_=0; ++stops_; return fault_!="stop_unconfirmed"; }
    bool restore() override { return fault_!="stop_unconfirmed"; }
    std::string statistics() const override { return "\"tx_success\":"+std::to_string(tx_)+",\"tx_failed\":"+std::to_string(failed_)+",\"stop_calls\":"+std::to_string(stops_); }
private:
    bool fault_active() const { return armed_&&now_ns()-started_>180000000; }
    std::array<Mapping,N> mappings_{};
    double torque_limit_nm_=8.0,temperature_limit_c_=120.0;
    std::string fault_; double dt_=0.005; bool imu_enabled_=true; Snapshot data_; bool armed_=false; uint16_t enabled_=0; int64_t started_=0; uint64_t tx_=0,failed_=0,stops_=0,imu_sequence_=0;
};
} // namespace d2
