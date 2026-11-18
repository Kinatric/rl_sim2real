// SPDX-License-Identifier: GPL-3.0-or-later
#include "robstride_can/socketcan.hpp"
#include <linux/can.h>
#include <linux/can/raw.h>
#include <linux/can/error.h>
#include <sys/socket.h>
#include <net/if.h>
#include <poll.h>
#include <unistd.h>
#include <time.h>
#include <cerrno>
#include <cstring>
#include <iomanip>
#include <stdexcept>
#include <filesystem>
#include <iostream>

namespace robstride {
int64_t monotonic_ns() { timespec t{}; clock_gettime(CLOCK_MONOTONIC,&t); return int64_t(t.tv_sec)*1000000000+t.tv_nsec; }
Recorder::Recorder(const std::string& dir,bool bounded,bool repeat):raw_(dir+"/frames.csv"),csv_(dir+"/motion.csv"),directory_(dir),bounded_(bounded),repeat_(repeat) {
  if(!raw_||!csv_) throw std::runtime_error("Cannot open trace files");
  raw_<<"monotonic_ns,direction,channel,can_id,dlc,data,kernel_realtime_ns,extended,remote,error\n";
  csv_<<"monotonic_ns,channel,steady,target_rad,target_rad_s,position_rad,velocity_rad_s,torque_nm,temperature_c,feedback_ns,feedback_seq,lateness_us,tx_skew_us,origin_rad,command_torque_nm,p_term_nm,i_term_nm,d_term_nm,filtered_velocity_rad_s,unlimited_torque_nm,torque_saturated,control_dt_s,motor_pd,motor_kp,motor_kd,motor_pd_estimate_nm,imu_speed,imu_tilt_deg,imu_age_ms,repeat_period_s\n";
  writer_=std::thread(&Recorder::loop,this);
}
Recorder::~Recorder() { done_=true; if(writer_.joinable())writer_.join(); }
void Recorder::push(const Record& r,bool receiver) {
  auto& q=rings_[receiver?1:0]; auto w=q.write.load(std::memory_order_relaxed);
  if(w-q.read.load(std::memory_order_acquire)>=q.entries.size()) { ++dropped_; return; }
  q.entries[w%q.entries.size()]=r; q.write.store(w+1,std::memory_order_release);
}
void Recorder::loop() {
  int64_t progress=0,flushed=0,printed=monotonic_ns();
  std::array<Record,4> latest{};
  while(true) {
    bool any=false;
    for(auto& q:rings_) {
      auto r=q.read.load(std::memory_order_relaxed),w=q.write.load(std::memory_order_acquire);
      for(;r<w;++r) {
        any=true; const auto& e=q.entries[r%q.entries.size()];
        if(e.kind==2) {
          progress=e.time;
          if(e.channel>=0&&e.channel<4)latest[e.channel]=e;
          csv_<<e.time<<','<<e.channel<<','<<e.steady<<','<<std::setprecision(12)<<e.target<<','<<e.target_velocity<<','<<e.position<<','<<e.velocity<<','<<e.torque<<','<<e.temperature<<','<<e.feedback_time<<','<<e.feedback_seq<<','<<e.lateness_us<<','<<e.skew_us<<','<<e.origin<<','<<e.command_torque
            <<','<<e.p_term<<','<<e.i_term<<','<<e.d_term<<','<<e.filtered_velocity<<','<<e.unlimited_torque<<','<<e.torque_saturated<<','<<e.control_dt
            <<','<<e.motor_pd<<','<<e.motor_kp<<','<<e.motor_kd<<','<<e.motor_torque_estimate
            <<','<<e.imu_speed<<','<<e.imu_tilt_deg<<','<<e.imu_age_ms<<','<<e.repeat_period_s<<'\n';
        } else {
          raw_<<e.time<<','<<(e.kind==0?"tx":"rx")<<','<<e.channel<<','<<std::hex<<e.frame.id<<std::dec<<','<<unsigned(e.frame.size)<<',';
          for(unsigned b=0;b<e.frame.size&&b<8;++b)raw_<<std::hex<<std::setw(2)<<std::setfill('0')<<unsigned(e.frame.data[b]);
          raw_<<std::dec<<','<<e.kernel_time<<','<<e.frame.extended<<','<<e.frame.remote<<','<<e.frame.error<<'\n';
        }
      }
      q.read.store(r,std::memory_order_release);
    }
    if(!raw_||!csv_) ++dropped_;
    if(bounded_&&monotonic_ns()-flushed>=500000000) {
      try {
        raw_.flush();csv_.flush();
        if(monotonic_ns()-printed>(repeat_?500000000:5000000000LL)) {
          for(const auto& r:latest)if(r.time) {
            if(repeat_) {
              std::cout<<"REPEAT port="<<r.channel<<" target_deg="<<(r.target-r.origin)*180/3.14159265358979323846
                <<" actual_deg="<<(r.position-r.origin)*180/3.14159265358979323846;
              if(r.motor_pd)std::cout<<" motor_kp="<<r.motor_kp<<" motor_kd="<<r.motor_kd<<" ff_nm="<<r.command_torque<<" pd_est_nm="<<r.motor_torque_estimate;
              else std::cout<<" command_nm="<<r.command_torque<<" i_nm="<<r.i_term<<" limited="<<r.torque_saturated;
              std::cout<<" feedback_nm="<<r.torque<<" velocity_rad_s="<<r.velocity
                <<" temperature="<<r.temperature<<" feedback_age_ms="<<(r.time-r.feedback_time)/1e6<<std::endl;
            }
            else std::cout<<"SPIN channel="<<r.channel<<" velocity="<<r.velocity<<" rad/s torque="<<r.torque<<" Nm temperature="<<r.temperature<<" C"<<std::endl;
          }
          if(latest[0].time&&latest[0].imu_speed) {
            const auto& r=latest[0];
            std::cout<<"IMU tilt_deg="<<r.imu_tilt_deg<<" period_s="<<r.repeat_period_s
              <<" speed_scale="<<4/r.repeat_period_s<<" age_ms="<<r.imu_age_ms<<std::endl;
          }
          printed=monotonic_ns();
        }
        if(progress) {
          std::ofstream f(directory_+"/progress.tmp");f<<progress<<'\n';f.close();
          if(!f)throw std::runtime_error("Progress write failed");
          std::filesystem::rename(directory_+"/progress.tmp",directory_+"/progress.txt");
        }
        auto rotate=[&](std::ofstream& stream,const std::string& name,const char* header) {
          if(stream.tellp()<32*1024*1024)return;
          stream.close();const std::string path=directory_+"/"+name;
          std::filesystem::remove(path+".3");
          for(int i=2;i>=0;--i){auto from=path+(i?"."+std::to_string(i):"");if(std::filesystem::exists(from))std::filesystem::rename(from,path+"."+std::to_string(i+1));}
          stream.open(path);stream<<header;
        };
        rotate(raw_,"frames.csv","monotonic_ns,direction,channel,can_id,dlc,data,kernel_realtime_ns,extended,remote,error\n");
        rotate(csv_,"motion.csv","monotonic_ns,channel,steady,target_rad,target_rad_s,position_rad,velocity_rad_s,torque_nm,temperature_c,feedback_ns,feedback_seq,lateness_us,tx_skew_us,origin_rad,command_torque_nm,p_term_nm,i_term_nm,d_term_nm,filtered_velocity_rad_s,unlimited_torque_nm,torque_saturated,control_dt_s,motor_pd,motor_kp,motor_kd,motor_pd_estimate_nm,imu_speed,imu_tilt_deg,imu_age_ms,repeat_period_s\n");
      }catch(...){++dropped_;}
      flushed=monotonic_ns();
    }
    if(done_&&!any)break;
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
}
SocketCAN::SocketCAN(const std::vector<std::string>& names,uint8_t host,Recorder& recorder):host_(host),recorder_(recorder) {
  try {
    for(const auto& name:names) {
      auto c=std::make_unique<Channel>();
      c->fd=socket(PF_CAN,SOCK_RAW|SOCK_NONBLOCK|SOCK_CLOEXEC,CAN_RAW);
      if(c->fd<0)throw std::runtime_error("Cannot create SocketCAN socket");
      channels_.push_back(std::move(c)); int fd=channels_.back()->fd;
      int one=1,buf=262144; can_err_mask_t errors=CAN_ERR_MASK;
      if(setsockopt(fd,SOL_CAN_RAW,CAN_RAW_ERR_FILTER,&errors,sizeof errors)||
         setsockopt(fd,SOL_SOCKET,SO_TIMESTAMPNS,&one,sizeof one)||
         setsockopt(fd,SOL_SOCKET,SO_RXQ_OVFL,&one,sizeof one)||
         setsockopt(fd,SOL_SOCKET,SO_RCVBUF,&buf,sizeof buf)) throw std::runtime_error("SocketCAN socket options failed");
      sockaddr_can addr{}; addr.can_family=AF_CAN; addr.can_ifindex=if_nametoindex(name.c_str());
      if(!addr.can_ifindex||bind(fd,reinterpret_cast<sockaddr*>(&addr),sizeof addr))throw std::runtime_error("Cannot bind "+name);
    }
    receiver_=std::thread(&SocketCAN::loop,this);
  } catch(...) { for(auto& c:channels_)if(c->fd>=0)close(c->fd); throw; }
}
SocketCAN::~SocketCAN() { done_=true; if(receiver_.joinable())receiver_.join(); for(auto& c:channels_)close(c->fd); }
void SocketCAN::select(size_t i,int motor) { channels_.at(i)->motor=motor; }
void SocketCAN::send(size_t i,const Frame& f) {
  if(!f.extended||f.error||f.remote||f.size!=8||f.id>CAN_EFF_MASK)throw std::invalid_argument("Only extended classic CAN data frames may be sent");
  can_frame wire{}; wire.can_id=f.id|CAN_EFF_FLAG; wire.can_dlc=8;
  std::memcpy(wire.data,f.data.data(),8);
  if(::send(channels_.at(i)->fd,&wire,sizeof wire,MSG_DONTWAIT)!=sizeof wire)
    throw std::runtime_error("CAN send failed: "+std::string(std::strerror(errno)));
  Record r; r.kind=0; r.channel=i; r.time=monotonic_ns(); r.frame=f; recorder_.push(r);
}
bool SocketCAN::best_effort_send(size_t i,const Frame& f) noexcept { try{send(i,f);return true;}catch(...){return false;} }
Snapshot SocketCAN::snapshot(size_t i) { auto& c=*channels_.at(i); std::lock_guard<std::mutex> lock(c.mutex); return c.data; }
void SocketCAN::loop() noexcept {
  try {
    std::vector<pollfd> fds; for(auto& c:channels_)fds.push_back({c->fd,POLLIN,0});
    while(!done_) {
      int n=poll(fds.data(),fds.size(),10);
      if(n<0&&errno!=EINTR)throw std::runtime_error("CAN poll failed");
      if(n<=0)continue;
      for(size_t i=0;i<fds.size();++i) {
        if(fds[i].revents&(POLLHUP|POLLNVAL|POLLERR))error_=1;
        if(fds[i].revents&POLLIN)receive(i);
      }
    }
  }catch(...){error_=2;}
}
void SocketCAN::receive(size_t i) {
  auto& c=*channels_[i];
  for(int batch=0;batch<64;++batch) {
    can_frame wire{}; char ancillary[128]{};
    iovec io{&wire,sizeof wire}; msghdr hdr{}; hdr.msg_iov=&io; hdr.msg_iovlen=1; hdr.msg_control=ancillary; hdr.msg_controllen=sizeof ancillary;
    auto n=recvmsg(c.fd,&hdr,MSG_DONTWAIT);
    if(n<0&&(errno==EAGAIN||errno==EWOULDBLOCK))return;
    if(n<0&&errno==EINTR)continue;
    if(n!=sizeof wire) {error_=3;return;}
    Record r; r.kind=1; r.channel=i; r.time=monotonic_ns();
    r.frame.id=wire.can_id&CAN_EFF_MASK; r.frame.extended=wire.can_id&CAN_EFF_FLAG;
    r.frame.remote=wire.can_id&CAN_RTR_FLAG; r.frame.error=wire.can_id&CAN_ERR_FLAG; r.frame.size=wire.can_dlc;
    std::memcpy(r.frame.data.data(),wire.data,8);
    uint32_t drops=0;
    for(auto* cm=CMSG_FIRSTHDR(&hdr);cm;cm=CMSG_NXTHDR(&hdr,cm)) {
      if(cm->cmsg_level==SOL_SOCKET&&cm->cmsg_type==SO_TIMESTAMPNS) {
        timespec t; std::memcpy(&t,CMSG_DATA(cm),sizeof t); r.kernel_time=int64_t(t.tv_sec)*1000000000+t.tv_nsec;
      }
      if(cm->cmsg_level==SOL_SOCKET&&cm->cmsg_type==SO_RXQ_OVFL)std::memcpy(&drops,CMSG_DATA(cm),sizeof drops);
    }
    recorder_.push(r,true);
    if(r.frame.error){error_=4;continue;}
    if(hdr.msg_flags&(MSG_TRUNC|MSG_CTRUNC)){error_=5;continue;}
    auto m=decode(r.frame); int selected=c.motor.load();
    std::lock_guard<std::mutex> lock(c.mutex); c.data.dropped=drops;
    if(m.kind==Kind::identity&&m.motor<128) {
      if(c.data.seen[m.motor]&&c.data.identities[m.motor]!=m.uid)error_=6;
      c.data.seen[m.motor]=true; c.data.identities[m.motor]=m.uid;
    }
    if(selected<0||m.motor!=selected||m.host!=host_)continue;
    if(m.kind==Kind::parameter&&m.index>=0x7000&&m.index<0x7030)c.data.parameters[m.index-0x7000]={m.bits,r.time,m.parameter_error};
    if(m.kind==Kind::feedback) {
      timespec now{}; clock_gettime(CLOCK_REALTIME,&now);
      double age=r.kernel_time?((int64_t(now.tv_sec)*1000000000+now.tv_nsec-r.kernel_time)/1e6):0;
      if(age>20||age< -1)error_=7;
      c.data.max_kernel_age_ms=std::max(c.data.max_kernel_age_ms,age);
      c.data.feedback=m; c.data.feedback_time=r.time; ++c.data.feedback_seq;
      if(m.flags)c.data.fault|=m.flags;
    }
    if(m.kind==Kind::fault){c.data.fault|=m.bits;c.data.warning|=m.warning;}
    if(m.kind==Kind::version)c.data.version=m.bits;
  }
}
}
