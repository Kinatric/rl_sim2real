#include "d2/backend.hpp"
#include <pty.h>
#include <iostream>

// This PTY test does not require root, CPU7 or FIFO. Only scheduling setup is
// wrapped; production Imu/Reader, threads, locks, serial and syscalls stay real.
extern "C" int __wrap_pthread_setaffinity_np(pthread_t,size_t,const cpu_set_t*) {return 0;}
extern "C" int __wrap_pthread_setschedparam(pthread_t,int,const sched_param*) {return 0;}
namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<class F> void wait_for(F f) {
  const auto deadline=d2::now_ns()+1'000'000'000;
  while(!f()) {check(d2::now_ns()<deadline,"PTY event deadline");std::this_thread::sleep_for(std::chrono::milliseconds(1));}
}
struct Pty {
  int master=-1,slave=-1;char path[128]{};
  Pty(){check(openpty(&master,&slave,path,nullptr,nullptr)==0,"openpty");::close(slave);slave=-1;}
  ~Pty(){if(master>=0)::close(master);if(slave>=0)::close(slave);}
};
}
int main(){try {
  Pty p;d2::Config c;c.imu_port=p.path;c.baud=2000000;c.imu_cpu=0;c.imu_priority=1;
  d2::Imu first(c);
  std::array<uint8_t,64> frame{};frame[0]=0xa5;frame[1]=1;
  float values[13]={1,0,0,0,0,0,0,0,0,1,0,0,0};
  std::memcpy(frame.data()+11,values,sizeof(values));frame[63]=atom_imu::crc8(frame.data(),63);
  check(::write(p.master,frame.data(),frame.size())==ssize_t(frame.size()),"frame write");
  wait_for([&]{return first.statistics().receive.first_sample_ns!=0;});
  d2::Snapshot s;first.copy(s);check(s.imu_connected&&s.imu_sequence>0,"first sample missing");
  const auto old_session=first.statistics().receive.session_id;
  const auto stop_start=d2::now_ns();first.stop();
  check(d2::now_ns()-stop_start<250'000'000,"stop did not cancel receive promptly");
  first.copy(s);check(!s.imu_connected&&s.imu_sequence==0&&s.imu_stamp==0,"stopped sample survived");
  check(first.statistics().receive.raw_bytes==64&&first.statistics().receive.stopped_ns>0,"final evidence lost");
  const auto stopped=first.statistics().receive.stopped_ns;first.stop();
  check(first.statistics().receive.stopped_ns==stopped,"stop not idempotent");
  d2::Imu second(c);
  wait_for([&]{return second.statistics().receive.poll_timeouts>0;});
  second.copy(s);check(s.imu_sequence==0&&s.imu_stamp==0,"new session reused old sample");
  check(second.statistics().receive.raw_bytes==0,"new session reused old bytes");
  check(second.statistics().receive.session_id!=old_session,"session id reused");
  ::close(p.master);p.master=-1;
  wait_for([&]{return second.statistics().receive.error!=atom_imu::ReceiveError::none;});
  second.copy(s);check(!s.imu_connected,"hangup kept session connected");
  second.stop();check(second.statistics().receive.error==atom_imu::ReceiveError::hangup,"terminal cause lost on stop");
  std::cout<<"PASS: real Imu PTY stop/cancel, final evidence, new-session isolation, disconnect\n";
  return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
