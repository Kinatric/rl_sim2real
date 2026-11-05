#include "d2/backend.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <limits>
#include <unistd.h>

void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
template<class F> void rejects(F f,const char* message){bool rejected=false;try{f();}catch(const std::exception&){rejected=true;}check(rejected,message);}
struct TemporaryDirectory {
    std::filesystem::path path;
    TemporaryDirectory(){auto name=(std::filesystem::temp_directory_path()/"d2-no-imu-XXXXXX").string();check(mkdtemp(name.data()),"temp directory failed");path=name;}
    ~TemporaryDirectory(){std::error_code ignored;std::filesystem::remove_all(path,ignored);}
    std::filesystem::path write(const char* name,const YAML::Node& yaml){const auto file=path/name;std::ofstream stream(file);stream<<yaml;stream.close();check(bool(stream),"fixture write failed");return file;}
};
int main(int argc,char** argv){try {
    check(argc==3,"stand and RL configurations required");
    TemporaryDirectory tmp;
    auto yaml=YAML::LoadFile(argv[1]);
    yaml.remove("imu");yaml["safety"].remove("tilt_limit_rad");yaml["safety"].remove("tilt_duration_ms");
    yaml["real_time"].remove("imu_cpu");yaml["real_time"].remove("imu_priority");
    const auto onsite=d2::Config::load(tmp.write("stand-no-imu.yaml",yaml),true,true);
    check(!onsite.imu_required&&onsite.imu_port.empty(),"stand depends on IMU config");
    rejects([&]{d2::Config::load(tmp.write("v3-stand-no-imu.yaml",yaml),true,true,false,false,true);},"v3 stand accepted missing IMU configuration");
    const auto v3_stand=d2::Config::load(argv[1],true,true,false,false,true);
    check(v3_stand.imu_required&&!v3_stand.imu_port.empty(),"v3 stand failed to require IMU");
    onsite.qualify_motion();
    auto formal=YAML::Clone(yaml);formal["commissioned"]=true;formal["safety"]["watchdog_verified"]=true;
    for(auto joint:formal["joints"]){joint["watchdog_verified"]=true;joint["feedback_tolerance_rad"]=0;joint["firmware"]="0x60006";}
    const auto qualified=d2::Config::load(tmp.write("stand-formal.yaml",formal),true);
    check(!qualified.imu_calibrated,"stand invented IMU calibration");qualified.qualify_motion();
    auto pending=qualified;pending.commissioned=false;
    rejects([&]{pending.qualify_motion();},"stand bypassed motor commissioning");
    pending=qualified;pending.watchdog_verified=false;
    rejects([&]{pending.qualify_motion();},"stand bypassed watchdog acceptance");
    auto missing=YAML::Clone(yaml);missing["joints"][0]["hard_lower_rad"]=YAML::Node();
    const auto draft=d2::Config::load(tmp.write("stand-missing-limit.yaml",missing),true,true);
    rejects([&]{draft.qualify_motion();},"stand accepted missing motor limit");
    auto rl_yaml=YAML::LoadFile(argv[2]);
    const auto rl=d2::Config::load(argv[2],false,true,true);
    check(rl.imu_required&&!rl.imu_port.empty(),"RL stopped requiring IMU");
    rl_yaml.remove("imu");
    rejects([&]{d2::Config::load(tmp.write("rl-no-imu.yaml",rl_yaml),false,true,true);},"RL accepted absent IMU configuration");

    constexpr int64_t now=1'000'000'000;
    d2::Snapshot stopped;
    for(size_t i=0;i<d2::N;++i){const auto& m=onsite.joints[i];stopped.joints[i]={.5*(m.soft_lower+m.soft_upper),0,0,30,now-1'000'000,0,0};}
    stopped.quaternion={std::numeric_limits<double>::quiet_NaN(),0,0,0};
    auto startup=[&](const d2::Snapshot& s,bool imu){return d2::stopped_startup_error(s,onsite.joints,now,120,.785,imu);};
    check(startup(stopped,false).empty(),"stand rejected absent IMU/invalid quaternion");
    check(!startup(stopped,true).empty(),"RL accepted absent startup IMU");
    auto bad=stopped;bad.transport_ok=false;
    check(!startup(bad,false).empty(),"stand ignored unavailable CAN before enable");
    bad=stopped;bad.joints[0].flags=1;check(!startup(bad,false).empty(),"stand ignored startup motor fault");
    bad=stopped;bad.joints[0].dq=1;check(!startup(bad,false).empty(),"stand ignored moving motor at startup");
    bad=stopped;bad.joints[0].q=onsite.joints[0].hard_upper+1;check(!startup(bad,false).empty(),"stand ignored startup position limit");

    auto live=stopped;for(auto& m:live.joints)m.mode=2;
    auto health=[&](const d2::Snapshot& s,bool imu){return d2::health_fault(s,onsite.joints,now,36,120,true,imu);};
    check(health(live,false)==0,"stand rejected absent runtime IMU");
    check(health(live,true)==5,"RL accepted absent runtime IMU");
    bad=live;bad.transport_ok=false;check(health(bad,false)==1,"stand ignored CAN fault");
    bad=live;bad.joints[0].stamp=now-d2::FEEDBACK_TIMEOUT_NS-1;check(health(bad,false)==2,"stand ignored stale motor feedback");
    bad=live;bad.joints[0].flags=1;check(health(bad,false)==3,"stand ignored motor fault");
    bad=live;bad.joints[0].mode=0;check(health(bad,false)==3,"stand ignored mode change");
    bad=live;bad.joints[0].q=onsite.joints[0].hard_upper+1;check(health(bad,false)==4,"stand ignored joint limit");
    bad=live;bad.joints[0].dq=onsite.joints[0].max_velocity+1;check(health(bad,false)==4,"stand ignored velocity limit");
    bad=live;bad.joints[0].tau=38;check(health(bad,false)==4,"stand ignored torque limit");
    bad=live;bad.joints[0].temperature=120;check(health(bad,false)==4,"stand ignored temperature limit");
    d2::SimBackend simulated(onsite);simulated.prepare();const auto sample=simulated.snapshot();
    check(!sample.imu_connected&&sample.imu_stamp==0&&sample.imu_receipt_ns==0,"stand simulation invented IMU measurements");
    check(simulated.stop()&&simulated.restore(),"stand cleanup failed");
    std::cout<<"PASS: stand without IMU config/feedback; motor safety/commissioning preserved; RL still requires IMU\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
