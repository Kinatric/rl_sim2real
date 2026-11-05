#include "d2/transport_timing.hpp"
#include "d2/realtime.hpp"
#include "d2/async_csv.hpp"
#include "d2/config.hpp"
#include <iostream>
#include <fstream>
#include <mutex>
#include <unistd.h>

void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
int main(int argc,char** argv) {
    using namespace d2;
    check(argc==2,"config argument missing");
    constexpr int64_t real=1'000'000'000'000LL,mono=10'000'000'000LL;
    KernelTimestampMapper mapper;int64_t stamp=0;
    check(mapper.map(real-8'000'000,real,mono,stamp)&&stamp==mono-8'000'000,"queued frame lost its 8ms age");
    check(!mapper.map(real-20'000'001,real,mono,stamp),"old kernel frame accepted");
    check(!mapper.map(0,real,mono,stamp),"missing timestamp accepted");
    check(!mapper.map(real+1,real,mono,stamp),"future timestamp accepted");
    check(!mapper.map(real+1'000'000'000,real+1'000'000'000,mono+1'000'000,stamp),"forward clock step accepted");
    check(!mapper.map(real+1'001'000'000,real+1'001'000'000,mono+2'000'000,stamp),"forward-step quarantine missing");
    KernelTimestampMapper backwards;
    check(backwards.map(real,real,mono,stamp),"timestamp baseline rejected");
    check(!backwards.map(real-1'000'000'000,real-1'000'000'000,mono+1'000'000,stamp),"backward clock step accepted");
    check(backwards.map(real-979'000'000,real-979'000'000,mono+22'000'000,stamp),"clock did not recover after 20ms quarantine");
    check(!fatal_can_error(CAN_ERR_FLAG|CAN_ERR_ACK|CAN_ERR_PROT),"recoverable diagnostic became permanent transport fault");
    check(fatal_can_error(CAN_ERR_FLAG|CAN_ERR_BUSOFF)&&fatal_can_error(CAN_ERR_FLAG|CAN_ERR_TX_TIMEOUT),"unavailable CAN not fatal");
    uint64_t skipped=0;
    check(next_motor_deadline(0,1'000'000,5'000'000,skipped)==5'000'000&&skipped==0,"normal 200Hz period");
    check(next_motor_deadline(0,8'000'000,5'000'000,skipped)==10'000'000&&skipped==1,"200Hz catches up stale slot");
    skipped=0;
    check(next_motor_deadline(0,7'000'000,2'000'000,skipped)==8'000'000&&skipped==3,"500Hz catches up stale slots");
    check(next_motor_deadline(8'000'000,10'000'000,2'000'000,skipped)==12'000'000&&skipped==4,"deadline equal to now must skip");
    PriorityMutex pi;{std::lock_guard<PriorityMutex> guard(pi);}
    std::atomic<int> startup{-1};check(!wait_receiver_start(startup),"receiver startup failure hidden");
    startup=1;check(wait_receiver_start(startup),"receiver startup success missing");

    const auto dir=std::filesystem::temp_directory_path()/std::filesystem::path("d2-rt-test-"+std::to_string(getpid()));
    std::filesystem::create_directory(dir);
    auto yaml=YAML::LoadFile(argv[1]);
    for(int hz:{200,500}) {
        yaml["command_hz"]=hz;const auto path=dir/(std::to_string(hz)+".yaml");
        {std::ofstream f(path);f<<yaml;}
        const auto cfg=Config::load(path,false,true,true);
        check(cfg.command_hz==hz&&cfg.motor_period_ns()==1'000'000'000/hz,"motor rate configuration ignored");
    }
    yaml["command_hz"]=1000;{std::ofstream f(dir/"unsupported.yaml");f<<yaml;}
    bool rejected=false;try{Config::load(dir/"unsupported.yaml",false,true,true);}catch(...){rejected=true;}
    check(rejected,"unvalidated 1kHz accepted");

    struct Blocking {std::atomic<bool> entered{false},release{false};};
    auto block=std::make_shared<Blocking>();
    AsyncCsv<int,2> csv(dir/"bounded.csv",[](std::ostream& f){f<<"n\n";},[block](std::ostream& f,const int& n){
        block->entered=true;
        while(!block->release)std::this_thread::sleep_for(std::chrono::milliseconds(1));
        f<<n<<'\n';
    });
    csv.push(1);
    for(int i=0;i<1000&&!block->entered;++i)std::this_thread::sleep_for(std::chrono::milliseconds(1));
    if(!block->entered){block->release=true;throw std::runtime_error("writer did not start");}
    const auto began=std::chrono::steady_clock::now();
    const bool a=csv.push(2),b=csv.push(3),full=csv.push(4);
    const auto elapsed=std::chrono::steady_clock::now()-began;
    block->release=true;
    check(a&&b&&!full&&csv.dropped()==1,"full log queue not counted");
    check(elapsed<std::chrono::milliseconds(20),"logger blocked producer");
    check(csv.close(),"logger failed to drain");
    AsyncCsv<int> invalid(dir/"bounded.csv"/"invalid.csv",[](std::ostream&){},[](std::ostream&,const int&){});
    check(!invalid.push(1)&&invalid.dropped()==1&&invalid.failed(),"log open failure escaped into control");
    std::filesystem::remove_all(dir);
    std::cout<<"PASS: kernel frame age, clock steps, CAN classification, 200/500Hz missed slots, PI startup, bounded logger\n";
}
