#include "d2/stand.hpp"
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <unistd.h>

void check(bool ok,const char* message) { if(!ok) throw std::runtime_error(message); }
template<class F> void rejects(F f,const char* message) {
    bool rejected=false; try {f();} catch(const std::exception&) {rejected=true;}
    check(rejected,message);
}

void check_nano_mapping(const d2::Config& legacy,const char* reference) {
    struct TemporaryMapping {
        std::filesystem::path path;
        TemporaryMapping() {
            auto name=(std::filesystem::temp_directory_path()/"d2-mapping-XXXXXX").string();
            const int fd=mkstemp(name.data());
            check(fd>=0,"Cannot create mapping fixture");close(fd);path=name;
        }
        ~TemporaryMapping() {std::error_code ignored;std::filesystem::remove(path,ignored);}
    } fixture;
    auto write_reference=[&](const d2::Config& config) {
        auto y=YAML::LoadFile(reference);
        for(size_t i=0;i<d2::N;++i) {
            y["joints"][i]["bus"]=config.joints[i].bus;
            y["joints"][i]["can_id"]=int(config.joints[i].id);
        }
        std::ofstream output(fixture.path);output<<y;output.close();
        check(bool(output),"Cannot write mapping fixture");
    };
    auto nano=legacy;
    const char* buses[]{"d2_fl","d2_fr","d2_rl","d2_rr"};
    for(size_t i=0;i<d2::N;++i) nano.joints[i].bus=buses[i/3];
    write_reference(nano);d2::verify_mapping(nano,fixture.path);
    rejects([&]{d2::verify_mapping(nano,reference);},"Nano accepted stale legacy viewer mapping");
    auto bad=nano;
    for(size_t i=0;i<3;++i) std::swap(bad.joints[i].bus,bad.joints[i+3].bus);
    write_reference(bad);
    rejects([&]{d2::verify_mapping(bad,fixture.path);},"Nano accepted swapped legs");
    bad=nano;for(size_t i=0;i<3;++i) bad.joints[i].bus="can2";
    write_reference(bad);
    rejects([&]{d2::verify_mapping(bad,fixture.path);},"Mixed legacy and Nano topology accepted");
    bad=nano;for(size_t i=3;i<6;++i) bad.joints[i].bus="d2_fl";
    write_reference(bad);
    rejects([&]{d2::verify_mapping(bad,fixture.path);},"Duplicate leg bus accepted");
    bad=nano;bad.joints[0].id=2;write_reference(bad);
    rejects([&]{d2::verify_mapping(bad,fixture.path);},"Wrong motor ID accepted");
    write_reference(nano);bad=nano;bad.joints[0].offset+=.01;
    rejects([&]{d2::verify_mapping(bad,fixture.path);},"Nano accepted mismatched calibration");
    std::cout<<"Legacy/Nano topology and calibration checks PASS\n";
}

int main(int argc,char** argv) {
    try {
        check(argc==4,"Need hardware, motion and mapping fixtures");
        const auto hardware=d2::Config::load(argv[1],true);
        auto motion=d2_sim::load_config(argv[2]);motion.lie.mode="legacy"; // Legacy timing/interrupt regression; adaptive has its own test.

        d2::verify_mapping(hardware,argv[3]);
        check_nano_mapping(hardware,argv[3]);
        d2::validate_stand_profile(hardware,motion);
        rejects([&]{d2::Config::load(argv[1]);},"Policy runtime accepted stand-only limits");
        auto bad=hardware; bad.joints[0].direction*=-1;
        rejects([&]{d2::verify_mapping(bad,argv[3]);},"Stale mapping not rejected");
        bad=hardware;bad.transition_torque_limit_nm=8;
        rejects([&]{d2::validate_stand_profile(bad,motion);},"Stale 8 Nm hardware limit not rejected");
        bad=hardware;bad.joints[2].soft_lower=-2.626;
        rejects([&]{d2::validate_stand_profile(bad,motion);},"Rest pose outside soft limits accepted");
        bad=hardware;bad.commissioned=false;bad.simulation=false;
        rejects([&]{bad.qualify_motion();},"Uncommissioned hardware accepted");
        bad.commissioning_test=true;bad.qualify_motion();
        rejects([&]{d2::Config::load(argv[1],false,true);},"Test waiver accepted by policy runtime");
        auto stopped=d2::Snapshot{};
        for(size_t i=0;i<d2::N;++i) stopped.joints[i]={motion.rest[i],0,0,30,1'000'000'000,0,0};
        stopped.imu_stamp=1'000'000'000;stopped.imu_receipt_ns=stopped.imu_stamp;stopped.imu_connected=true;
        auto startup=[&]{return d2::stopped_startup_error(stopped,hardware.joints,1'005'000'000,50,.7853981634);};
        check(startup().empty(),"Valid stopped posture rejected");
        stopped.joints[0].mode=2;check(!startup().empty(),"Already enabled motor accepted");stopped.joints[0].mode=0;
        stopped.joints[0].q=2;check(!startup().empty(),"Unsafe startup angle accepted");stopped.joints[0].q=motion.rest[0];
        stopped.imu_stamp=1;check(!startup().empty(),"Stale startup IMU accepted");stopped.imu_stamp=1'000'000'000;
        stopped.imu_receipt_ns=1;check(!startup().empty(),"Stale startup receipt accepted");stopped.imu_receipt_ns=1'000'000'000;
        stopped.imu_connected=false;check(!startup().empty(),"Disconnected startup IMU accepted");stopped.imu_connected=true;
        stopped.quaternion={0,1,0,0};check(!startup().empty(),"Upside-down startup accepted");
        stopped.quaternion={0,0,0,0};check(!startup().empty(),"Zero startup quaternion accepted");

        FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::Factory>("Passive"));
        // Regression for the reported stopped FL calf q=-2.724056 rad. This
        // is a feedback boundary, not a request to command outside soft limits.
        const auto test_path=std::filesystem::path(argv[1]).parent_path()/"hardware_stand_test.yaml";
        const auto onsite=d2::Config::load(test_path,true,true);
        rejects([&]{d2::Config::load(test_path,true,false);},"Feedback tolerance escaped --test");
        d2::validate_stand_profile(onsite,motion);
        stopped.quaternion={1,0,0,0};
        for(size_t i=2;i<d2::N;i+=3) stopped.joints[i].q=-2.724056;
        check(d2::stopped_startup_error(stopped,onsite.joints,1'005'000'000,50,.7853981634).empty(),"Reported starting pose rejected");
        check(!d2::stopped_startup_error(stopped,hardware.joints,1'005'000'000,50,.7853981634).empty(),"Default feedback limits changed");
        auto live=stopped;for(auto& s:live.joints) s.mode=2;
        check(d2::health_fault(live,onsite.joints,1'005'000'000,36,50)==0,"Reported pose rejected after enable");
        live.joints[2].q=onsite.joints[2].hard_lower-onsite.joints[2].feedback_tolerance-.000001;
        check(d2::health_fault(live,onsite.joints,1'005'000'000,36,50)==4,"Feedback beyond tolerance accepted");
        stopped.joints[2].q=live.joints[2].q;
        check(!d2::stopped_startup_error(stopped,onsite.joints,1'005'000'000,50,.7853981634).empty(),"Unsafe pre-enable feedback accepted");
        stopped.joints[2].q=-2.724056;live=stopped;
        d2_sim::Context edge;edge.config=motion;
        for(size_t i=0;i<d2::N;++i) edge.q[i]=live.joints[i].q;
        d2_sim::reset(edge,0);edge.now=1;edge.key='0';d2_sim::tick(edge);
        auto initial=d2::stand_commands(onsite,edge,live);
        check(initial.joint[2].q==live.joints[2].q,"Boundary start produced a target jump");
        rejects([&]{d2::stand_commands(hardware,edge,live);},"Normal runtime allowed boundary exception");
        edge.target[2]=edge.from[2]-.001;
        rejects([&]{d2::stand_commands(onsite,edge,live);},"Outward boundary target accepted");
        d2_sim::tick(edge);
        live.joints[2].q=-2.715;
        auto inward=d2::stand_commands(onsite,edge,live);
        check(inward.joint[2].q>=live.joints[2].q,"Boundary return pulled joint outward");
        live.joints[2].q=-2.705;
        inward=d2::stand_commands(onsite,edge,live);
        check(inward.joint[2].q>=onsite.joints[2].soft_lower,"Target left soft interval after entering it");
        for(int step=1;step<=600;++step) {
            edge.now=1+step*.005;d2_sim::tick(edge);
            const auto command=d2::stand_commands(onsite,edge,live);
            for(size_t i=0;i<d2::N;++i) {
                if(live.joints[i].q<onsite.joints[i].soft_lower)
                    check(command.joint[i].q>=live.joints[i].q,"Transition moved farther outside bounds");
                live.joints[i].q=command.joint[i].q;edge.q[i]=command.joint[i].q;
            }
        }
        check(edge.state()=="Stand","Boundary transition never reached Stand");
        edge.target[2]=-2.724056;
        rejects([&]{d2::stand_commands(onsite,edge,live);},"Stand accepted outside soft target");
        std::cout<<"Reported calf boundary: startup, runtime, inward trajectory and strict-limit regression PASS\n";
        d2_sim::Context c;c.config=motion;c.q=motion.rest;d2_sim::reset(c,0);
        d2::Snapshot measured;
        for(size_t i=0;i<d2::N;++i) measured.joints[i].q=c.q[i];
        auto at=[&](double t,char key=0){c.now=t;c.key=key;d2_sim::tick(c);};
        at(.5,'0');check(c.state()=="Passive","Settle guard missing");
        at(1,'0');check(c.state()=="Prepare","Prepare missing");
        at(2);check(c.state()=="GetUp","GetUp missing");
        at(2.2,'0');check(c.began==2,"Repeated 0 restarted rise");
        for(int n=0;n<=400;++n) {
            at(2+n*.005);
            for(size_t i=0;i<d2::N;++i) measured.joints[i].q=c.target[i];
            const auto commands=d2::stand_commands(hardware,c,measured);
            for(size_t i=0;i<d2::N;++i) {
                const auto& m=hardware.joints[i];const auto& command=commands.motor[i];
                check(std::abs(m.joint_position(command.position)-c.target[i])<1e-10,"Joint/motor conversion drift");
                check(command.kp==60&&command.kd==1.5,"RS06-side PD gains changed");
                const auto frame=robstride::control(m.id,command);
                check(frame.extended&&(frame.id>>24)==1&&(frame.id&255)==m.id,"Wrong motor control encoding");
                const unsigned packed=(unsigned(frame.data[0])<<8)|frame.data[1];
                const double decoded=double(packed)/65535*(2*robstride::P_MAX)-robstride::P_MAX;
                check(std::abs(decoded-command.position)<2*robstride::P_MAX/65535+1e-12,"RS06 position packing mismatch");
            }
        }
        check(c.state()=="Stand","Stand missing");
        at(4.1,'1');check(c.state()=="Stand"&&c.unavailable_policy_requests==1,"Key 1 changed mode");
        c.q=motion.stand;at(5,'9');check(c.state()=="GetDown"&&c.target==c.q,"9 not from measured pose");
        at(5.7);c.q=c.target;auto actual=c.q;at(5.8,'0');
        check(c.state()=="GetUp"&&c.target==actual,"Interrupted lie-down restart discontinuity");
        at(5.9,'P');check(c.state()=="Passive"&&c.kp==0&&c.kd==3,"P did not damp");

        // Compare joint PD and motor PD signs on all 12 calibrated mappings,
        // including repeated IDs on different buses and a saturated target.
        at(6,'0');at(7);at(9);
        for(size_t i=0;i<d2::N;++i) {
            measured.joints[i].q=motion.stand[i]-.01;
            measured.joints[i].dq=(i%2 ? -.1 : .1);
        }
        const auto sent=d2::stand_commands(hardware,c,measured);
        for(size_t i=0;i<d2::N;++i) {
            const auto& m=hardware.joints[i];const auto& x=sent.motor[i];const auto& s=measured.joints[i];
            const double motor_tau=x.kp*(x.position-m.motor_position(s.q))+x.kd*(x.velocity-m.motor_velocity(s.dq))+x.torque;
            const double joint_tau=c.kp*(c.target[i]-s.q)-c.kd*s.dq;
            check(std::abs(m.joint_torque(motor_tau)-joint_tau)<1e-10,"Direction changed PD force sign");
        }
        measured.joints[2].q=-2.7;measured.joints[2].dq=0;
        const auto saturated=d2::stand_commands(hardware,c,measured);
        check(std::abs(saturated.joint[2].kp*(saturated.joint[2].q+2.7)-36)<1e-9,"36 Nm limiter not applied");
        measured.joints[1].stamp=1;
        check(d2::health_fault(measured,hardware.joints,100000000,36,50)!=0,"Stale feedback not rejected");
        std::cout<<"D2 stand mapping, FSM, RS06 encoding and safety checks PASS\n";
        return 0;
    } catch(const std::exception& e) {std::cerr<<e.what()<<'\n';return 1;}
}
