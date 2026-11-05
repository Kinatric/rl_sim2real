#include "d2/hardware_adapter.hpp"
#include <iostream>
#include <limits>
using namespace d2;
void check(bool value,const char* message) {if(!value)throw std::runtime_error(message);}
template<class F> void rejects(F action) {bool rejected=false;try {action();}catch(const std::invalid_argument&) {rejected=true;}check(rejected,"D2 accepted invalid shape/mode");}
class RecordingBackend:public Backend {
public:
    Snapshot snapshot() override {return sample;}
    void prepare(const std::function<bool()>& cancelled={}) override {if(cancelled&&cancelled())throw std::runtime_error("cancel");++prepares;}
    uint16_t send(const std::array<robstride::Command,N>& c) override {last=c;++writes;return accepted;}
    uint16_t send_selected(const std::array<robstride::Command,N>& c,uint16_t mask) override {last=c;selected=mask;++writes;return accepted&mask;}
    uint16_t request_stop(uint16_t mask) override {requested_stop|=mask;return mask;}
    double wire_position(size_t,double calibrated) const override {return calibrated+.25;}
    bool stop() override {++stops;return stopped;}
    bool restore() override {++restores;return restored;}
    std::string statistics() const override {return "recording";}
    Snapshot sample;std::array<robstride::Command,N> last{};
    uint16_t accepted=0x0fff,selected=0,requested_stop=0;int prepares=0,writes=0,stops=0,restores=0;bool stopped=true,restored=true;
};
int main(int argc,char** argv) {try {
    check(argc==2,"config required");auto config=Config::load(argv[1],false,true,true);
    const auto pending=Config::load(argv[1],false,false,true,true);
    check(pending.diagnostic_only&&!pending.commissioning_test&&!pending.incomplete_fields.empty()&&!pending.commissioned,"Diagnostic load granted commissioning");
    bool blocked=false;try{pending.qualify_motion();}catch(const std::runtime_error&){blocked=true;}
    check(blocked,"Diagnostic configuration permitted motion");
    // Non-unit gearing catches accidental double conversion and gain scaling.
    config.joints[0].ratio=2;
    auto backend=std::make_unique<RecordingBackend>();auto* record=backend.get();
    for(size_t i=0;i<N;++i)record->sample.joints[i]={.02*double(i),-.1,.3,119.9,123456+int64_t(i),uint32_t(i),2};
    record->sample.imu_stamp=987654;record->sample.quaternion={.5,.5,.5,.5};record->sample.gyro={1,2,3};record->sample.transport_ok=false;
    record->sample.imu_receipt_ns=987700;record->sample.imu_device_us=50000;record->sample.imu_sequence=7;record->sample.imu_connected=true;
    HardwareAdapter adapter(config,std::move(backend));robot_core::HardwareInterfaceBase& common=adapter;
    robot_core::RobotState state(N);common.read_state(state);
    for(size_t i=0;i<N;++i){const auto& a=state.actuators[i];const auto& s=record->sample.joints[i];
        check(a.position==s.q&&a.velocity==s.dq&&a.effort==s.tau&&a.temperature==s.temperature&&a.stamp_ns==s.stamp&&a.faults==s.flags&&a.driver_mode==s.mode,"Snapshot information lost");}
    check(!state.transport_ok&&state.imu.stamp_ns==987654&&state.imu.quaternion==record->sample.quaternion&&state.imu.angular_velocity==record->sample.gyro&&!state.imu.acceleration_valid,"IMU validity or transport state changed");
    Snapshot metadata;adapter.copy_imu_metadata(metadata);
    check(metadata.imu_receipt_ns==987700&&metadata.imu_device_us==50000&&metadata.imu_sequence==7&&metadata.imu_connected,"IMU metadata lost at common adapter boundary");
    record->sample.imu_connected=false;common.read_state(state);adapter.copy_imu_metadata(metadata);
    check(!state.imu.orientation_valid&&!state.imu.angular_velocity_valid&&!metadata.imu_connected,"Disconnected IMU remains valid in adapter");
    record->sample.imu_connected=true;
    record->sample.joints[0].q=std::numeric_limits<double>::quiet_NaN();common.read_state(state);
    check(!state.actuators[0].valid&&std::isnan(state.actuators[0].position)&&state.actuators[0].stamp_ns==123456,"Invalid feedback was hidden");
    robot_core::RobotCommand commands(N);robot_core::CommandResult result(N);
    for(size_t i=0;i<N;++i)commands[i]={robot_core::CommandMode::position_pd,.1,-.2,.3,25,.5};
    common.write_command(commands,result);
    for(size_t i=0;i<N;++i){auto expected=config.joints[i].to_motor({.1,-.2,25,.5,.3});
        auto expected_frame=robstride::control(config.joints[i].id,expected);
        auto actual_frame=robstride::control(config.joints[i].id,record->last[i]);
        check(expected_frame.id==actual_frame.id&&expected_frame.data==actual_frame.data,"RS06 encoding changed");}
    record->accepted=0x0ffd;common.write_command(commands,result);
    check(result.accepted[0]&&!result.accepted[1]&&result.accepted[11],"Send mask conversion");
    for(auto& c:commands)c={robot_core::CommandMode::passive_damping,0,0,0,0,3};
    common.write_command(commands,result);
    for(size_t i=0;i<N;++i){const auto expected=config.joints[i].passive_command(3);check(record->last[i].position==expected.position&&record->last[i].kp==0&&record->last[i].kd==expected.kd,"Passive command changed");}
    auto wide=commands;wide.resize(16);robot_core::CommandResult wide_result(16);
    rejects([&]{common.write_command(wide,wide_result);});commands[0].mode=robot_core::CommandMode::velocity;
    rejects([&]{common.write_command(commands,result);});robot_core::RobotState wide_state(16);rejects([&]{common.read_state(wide_state);});
    check(record->writes==3,"Rejected batch transmitted");
    common.prepare();check(record->prepares==1&&adapter.wire_position(0,1)==1.25,"Prepare or position alignment changed");
    record->stopped=false;record->restored=false;check(!common.stop()&&!common.restore(),"Stop/restore failures hidden");
    record->stopped=true;record->restored=true;check(common.stop()&&common.restore(),"Stop/restore success lost");
    check(record->stops==2&&record->restores==2&&common.statistics()=="recording","Lifecycle forwarding changed");
    StandCommands damping;
    record->accepted=0x0fff;
    for(auto& target:damping.joint)target={0,0,0,3,0};
    damping.joint[7].q=NAN; // Excluded entries must not be encoded/transmitted.
    const uint16_t selected=0x0fff&~(1U<<7)&~(1U<<8);
    check(adapter.send_damping(damping,selected)==selected&&record->selected==selected,"Selective damping mask lost");
    check(record->last[0].kp==0&&record->last[0].velocity==0&&record->last[0].torque==0&&record->last[0].kd==.75,"Selective damping SI conversion changed");
    check(adapter.request_stop((1U<<7)|(1U<<8))==((1U<<7)|(1U<<8))&&record->requested_stop==((1U<<7)|(1U<<8)),"Individual STOP mask lost");
    for(int field=0;field<3;++field) {
        auto unsafe=damping;
        if(field==0)unsafe.joint[0].kp=1;
        if(field==1)unsafe.joint[0].dq=.1;
        if(field==2)unsafe.joint[0].tau_ff=.1;
        bool rejected=false;try{adapter.send_damping(unsafe,selected);}catch(const std::runtime_error&){rejected=true;}
        check(rejected,"Fault damping accepted active control");
    }
    auto round_backend=std::make_unique<RecordingBackend>();auto* round_record=round_backend.get();
    round_record->sample.imu_stamp=100;round_record->sample.imu_receipt_ns=110;
    round_record->sample.imu_device_us=20;round_record->sample.imu_sequence=8;round_record->sample.imu_connected=true;
    round_record->sample.acceleration={.1,-.2,9.8};round_record->sample.acceleration_valid=true;
    ControlHardware control(config,std::move(round_backend));const auto round=control.snapshot();
    check(round.acceleration_valid&&round.acceleration==std::array<double,3>{.1,-.2,9.8},"ControlHardware dropped accelerometer");
    check(round.imu_stamp==100&&round.imu_receipt_ns==110&&round.imu_device_us==20&&round.imu_sequence==8&&round.imu_connected,"ControlHardware roundtrip dropped dual-time metadata");
    SimBackend software(config);const auto sample=software.snapshot();
    check(sample.imu_connected&&sample.acceleration_valid&&sample.acceleration==std::array<double,3>{0,0,9.80665},"Software IMU missing SI gravity/validity");
    auto no_imu=config;no_imu.imu_required=false;SimBackend without_imu(no_imu);
    check(!without_imu.snapshot().acceleration_valid,"Software fixture invented an unconfigured IMU");
    std::cout<<"PASS: D2 SI mapping, exact RS06 frames, feedback/fault timestamps, unsupported wheel mode, STOP/restore\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
