#include "d2/backend.hpp"
#include <pty.h>
#include <termios.h>
#include <iostream>

namespace {
void check(bool ok,const char* message) {if(!ok)throw std::runtime_error(message);}
std::array<uint8_t,64> packet(uint64_t device_us) {
    std::array<uint8_t,64> wire{};wire[0]=0xa5;
    for(int i=0;i<5;++i)wire[1+i]=uint8_t(device_us>>(8*i));
    const float values[13]={1,0,0,0,.1f,.2f,.3f,0,0,1,0,0,0};
    std::memcpy(wire.data()+11,values,sizeof values);wire[63]=atom_imu::crc8(wire.data(),63);
    return wire;
}
struct Pty {
    int master=-1,slave=-1;
    Pty() {
        check(openpty(&master,&slave,nullptr,nullptr,nullptr)==0,"openpty");
        termios settings{};check(tcgetattr(slave,&settings)==0,"tcgetattr");
        cfmakeraw(&settings);settings.c_cc[VMIN]=0;settings.c_cc[VTIME]=0;
        check(tcsetattr(slave,TCSANOW,&settings)==0,"tcsetattr");
        check(fcntl(slave,F_SETFL,O_NONBLOCK)==0,"nonblocking PTY");
    }
    ~Pty(){if(master>=0)::close(master);if(slave>=0)::close(slave);}
    void send(const std::array<uint8_t,64>& wire,size_t begin=0,size_t size=64) {
        check(::write(master,wire.data()+begin,size)==ssize_t(size),"PTY frame write");
    }
};
atom_imu::ReadResult receive(atom_imu::Reader& reader,int fd) {
    for(int i=0;i<20;++i) {
        auto result=reader.read_once(fd,5);
        if(result.status!=atom_imu::ReadStatus::idle)return result;
    }
    throw std::runtime_error("Reader did not deliver PTY event");
}
std::array<d2::Mapping,d2::N> mappings() {
    std::array<d2::Mapping,d2::N> map{};
    for(auto& m:map){m.hard_lower=-3;m.hard_upper=3;m.max_velocity=10;}
    return map;
}
void joints(d2::Snapshot& s,int64_t now,uint32_t mode=2) {
    for(auto& j:s.joints)j={0,0,0,25,now,0,mode};
}
}
int main() {try {
    using atom_imu::ReadStatus;
    Pty p;atom_imu::Reader reader;d2::Snapshot snapshot;const auto map=mappings();
    auto wire=packet(1000000);p.send(wire,0,10);
    check(reader.read_once(p.slave,5).status==ReadStatus::idle,"partial frame escaped");
    p.send(wire,10,54);auto sample=receive(reader,p.slave);
    check(sample.status==ReadStatus::sample,"split PTY sample missing");
    sample.value.sample=atom_imu::transform(sample.value.sample,atom_imu::mount_quaternion({0,0,0}));
    d2::copy_imu_sample(snapshot,sample.value,true);
    const auto now=d2::now_ns();joints(snapshot,now);
    check(d2::health_fault(snapshot,map,now,36,120)==0,"production snapshot rejected");
    check(snapshot.imu_device_us==1000000&&snapshot.imu_sequence==1&&snapshot.imu_receipt_ns>=snapshot.imu_stamp,"metadata lost copying reader to D2");

    wire=packet(1001000);wire[63]^=1;p.send(wire);
    check(reader.read_once(p.slave,5).status==ReadStatus::idle,"bad CRC refreshed candidate");
    p.send(packet(1000000));
    check(reader.read_once(p.slave,5).status==ReadStatus::idle,"duplicate refreshed candidate");
    check(reader.stats().crc_errors>0&&reader.stats().duplicates>0,"rejection counts missing");
    const auto expired=snapshot.imu_stamp+d2::FEEDBACK_TIMEOUT_NS+1;joints(snapshot,expired);
    check(d2::health_fault(snapshot,map,expired,36,120)==5,"silence/bad data did not expire original sample");
    joints(snapshot,expired,0);
    check(!d2::stopped_startup_error(snapshot,map,expired,120,1).empty(),"pre-enable accepted stale sample");

    auto receipt_stale=snapshot;receipt_stale.imu_stamp=expired;receipt_stale.imu_receipt_ns=expired-d2::FEEDBACK_TIMEOUT_NS-1;
    joints(receipt_stale,expired);
    check(d2::health_fault(receipt_stale,map,expired,36,120)==5,"fresh mapped time hid stale reception");
    joints(receipt_stale,expired,0);
    check(!d2::stopped_startup_error(receipt_stale,map,expired,120,1).empty(),"pre-enable ignored receipt age");

    p.send(packet(100));const auto reset=receive(reader,p.slave);
    check(reset.status==ReadStatus::clock_reset,"device reset did not become terminal status");
    d2::copy_imu_sample(snapshot,sample.value,false);joints(snapshot,now);
    check(d2::health_fault(snapshot,map,now,36,120)==5,"hard reset accepted with fresh cached sample");
    check(reader.read_once(p.slave,0).status==ReadStatus::clock_reset,"reset silently auto-recovered");
    reader.reset();p.send(packet(200));
    check(receive(reader,p.slave).status==ReadStatus::sample,"explicit diagnostic reset cannot recover");
    ::close(p.master);p.master=-1;
    check(receive(reader,p.slave).status==ReadStatus::disconnected,"PTY hangup not terminal");
    std::cout<<"PASS: real PTY Reader -> D2 snapshot, dual-age runtime/pre-enable checks, bad/duplicate frames, reset/disconnect\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
