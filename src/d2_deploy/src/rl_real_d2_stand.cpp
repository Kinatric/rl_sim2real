// No-policy D2 hardware entry. Shares the exact FSM and YAML with MuJoCo.
#include "d2/hardware_adapter.hpp"
#include "d2/battery_session.hpp"
#include "d2/select_exit.hpp"
#include "d2/fault_hold.hpp"
#include "d2/realtime.hpp"
#include "d2/runtime.hpp"
#include "d2/stand.hpp"
#include "d2/stand_log.hpp"
#include "d2_terminal.hpp"
#include "d2/joystick.hpp"
#include "d2/terminal_input.hpp"
#include "d2/ros_interface.hpp"
#include "d2/launch_report.hpp"
#include <csignal>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <termios.h>

namespace {
volatile std::sig_atomic_t interrupted=0;
void signal_stop(int) { interrupted=1; }
struct Options {
    d2::gamepad::Options input;
    std::filesystem::path config,motion,mapping,output;
    bool simulate=false,simulate_rt=false,check=false,fast=false,test=false,ros=false;
    double duration=0;
    std::string fault;
    std::vector<std::pair<double,char>> events;
};
Options parse(const std::vector<std::string>& args) {
    Options o;
    for(size_t i=1;i<args.size();++i) {
        const std::string a=args[i];
        auto value=[&]{ if(++i>=args.size()) throw std::runtime_error("Missing value: "+a); return args[i]; };
        if(a=="--config") o.config=value();
        else if(a=="--motion-config") o.motion=value();
        else if(a=="--mapping-config") o.mapping=value();
        else if(a=="--ros") o.ros=true;
        else if(a=="--simulate") o.simulate=true;
        else if(a=="--simulate-rt") o.simulate_rt=true;
        else if(a=="--test") o.test=true;
        else if(a=="--input") o.input.source=value();
        else if(a=="--joystick-device") o.input.device=value();
        else if(a=="--joystick-profile") o.input.profile=value();
        else if(a=="--headless") o.input.headless=true;
        else if(a=="--check-config") o.check=true;
        else if(a=="--fast") o.fast=true;
        else if(a=="--duration-s") o.duration=std::stod(value());
        else if(a=="--fault") o.fault=value();
        else if(a=="--output") o.output=value();
        else if(a=="--events") {
            std::istringstream in(value()); std::string part;
            while(std::getline(in,part,',')) {
                const auto p=part.find(':');
                if(p==std::string::npos||p+2!=part.size()) throw std::runtime_error("Events: seconds:key,seconds:key");
                o.events.emplace_back(std::stod(part.substr(0,p)),part.back());
            }
        } else if(a=="--help") {
            std::cout<<"rl_real_d2_stand --config FILE --motion-config FILE --mapping-config FILE\n"
                       "  [--check-config] [--duration-s N] [--test (supervised hardware, runtime checks)]\n"
                       "Optional asynchronous CSV: --output FILE (hardware or simulation)\n"
                       "Software-only: --simulate [--simulate-rt (configured CPU/FIFO/mlock) | --fast] [--events 1:0,9:9] [--fault NAME]\n"
                       "Input: --input keyboard|joystick [--joystick-profile xbox|literadio4] [--joystick-device PATH] [--headless]\n"
                       "ROS launch: --ros (enables cmd_vel and feedback); N / plain X release: navigation toggle\n"
                       "Gamepad: A stand / B lie / RB+Up RL / LB+X damping; release controls at startup\n"
                       "LiteRadio 4: SD stand/lie, SE+SF RL (RL mode), axis[3]=32767 damping; SA on/off via launcher\n"
                       "Terminal: 0 stand / 1 policy unavailable / 9 lie / P damping / x or Ctrl+C exit\n";
            std::exit(0);
        } else throw std::runtime_error("Unknown argument: "+a);
    }
    if(o.config.empty()||o.motion.empty()||o.mapping.empty()) throw std::runtime_error("All three configuration paths are required");
    if(o.test&&o.simulate) throw std::runtime_error("Choose hardware --test or software --simulate");
    if(o.simulate_rt&&!o.simulate)throw std::runtime_error("--simulate-rt requires --simulate; no hardware backend is selected");
    if(o.simulate_rt&&o.fast)throw std::runtime_error("--simulate-rt requires real monotonic time; --fast is unsupported");
    if(!std::isfinite(o.duration)||o.duration<0) throw std::runtime_error("Invalid duration");
    if(!o.simulate&&(o.fast||!o.events.empty()||!o.fault.empty()))
        throw std::runtime_error("Automatic events, fault injection and fast time are software-test only");
    if(o.fast&&o.duration<=0) throw std::runtime_error("--fast requires a bounded duration");
    for(auto e:o.events) if(!std::isfinite(e.first)||e.first<0) throw std::runtime_error("Invalid event time");
    o.input.validate(o.fast,!o.events.empty());
    std::stable_sort(o.events.begin(),o.events.end());
    return o;
}
void sleep_until(int64_t ns) {
    timespec t{ns/1'000'000'000,ns%1'000'000'000};
    while(!interrupted&&clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr)==EINTR) {}
}
bool readiness(const d2::Config& c,const d2_terminal::Sink& sink) {
    for(const auto& missing:c.incomplete_fields)sink("WARNING","missing "+missing);
    if(c.simulation) return c.incomplete_fields.empty();
    if(c.commissioning_test) {
        sink("INFO",c.imu_required?"supervised test: live motor and IMU checks enabled":"supervised test: live motor limits and CAN timeout checks enabled; IMU unused");
        return c.incomplete_fields.empty();
    }
    for(const auto& flag:std::array<std::pair<const char*,bool>,2>{{
        {"commissioned",c.commissioned},{"safety.watchdog_verified",c.watchdog_verified}}})
        if(!flag.second)sink("WARNING",std::string("pending ")+flag.first);
    return c.incomplete_fields.empty()&&c.commissioned&&c.watchdog_verified;
}
}

int main(int argc,char** argv) {
    std::unique_ptr<d2_terminal::Display> output;
    std::unique_ptr<d2::RosInterface> ros;
    std::unique_ptr<d2::StandLog> log;
    std::unique_ptr<d2::ControlHardware> backend;
    std::unique_ptr<d2::BatterySession> battery;
    std::unique_ptr<d2::SelectExit> select_exit;
    bool hardware=false;
    try {
        std::cout<<std::unitbuf;
        std::signal(SIGINT,signal_stop); std::signal(SIGTERM,signal_stop); std::signal(SIGHUP,signal_stop);
        select_exit=std::make_unique<d2::SelectExit>();
        const auto o=parse(d2::non_ros_arguments(argc,argv));
        output=std::make_unique<d2_terminal::Display>();const auto sink=[&](const char* level,const std::string& message) {
            output->event(level,message);if(ros)ros->event(level,message);
        };
        const auto motion=d2_sim::load_config(o.motion);
        if(motion.lie.v3()&&!o.simulate&&(!motion.lie.v3_settings.simulation_qualified||!motion.lie.v3_settings.brake_calibrated||motion.lie.v3_settings.probe_progress>=0))throw std::runtime_error("v3 requires a qualified non-probe braking profile");
        const auto config=d2::Config::load(o.config,true,o.test,false,false,motion.lie.v3());
        const auto motor_period=config.motor_period_ns();
        const double motor_dt=double(motor_period)/1e9;
        d2::verify_mapping(config,o.mapping);
        d2::validate_stand_profile(config,motion);
        if(config.simulation!=o.simulate) throw std::runtime_error("Software backend requires both simulation:true and --simulate");
        hardware=!o.simulate;
        std::ostringstream details;
        details<<"stand-only / NO POLICY / "<<(hardware?"HARDWARE":"software interface test (not MuJoCo)")
                 <<"; prepare="<<motion.prepare_seconds<<" s, rise(S-curve)="<<motion.rise_seconds
                 <<" s, lie="<<motion.lie_seconds<<"+"<<motion.lie_hold_seconds<<"+"<<motion.lie_release_seconds
                 <<" s (descent/hold/unload); Kp="<<motion.kp<<", Kd="<<motion.kd
                 <<", torque cap="<<motion.torque_limit<<" Nm";
        if(motion.stand_up.adaptive()){details.str("");details<<"stand-only / "<<(hardware?"HARDWARE":"software interface test")<<"; prepare/rise/return=adaptive Ruckig; stand Kp="<<motion.kp<<", Kd="<<motion.kd;}
        sink("INFO",details.str());
        sink("NOTE","Persistent overload budget removed; torque, temperature, motor-fault and communication checks remain enabled");
        if(o.simulate_rt)sink("INFO","Software backend with configured motor CPU/FIFO/mlock; no CAN/IMU opened");
        sink("INFO",config.imu_required?"v3 stand: IMU orientation/gyro/acceleration required":"IMU unused: stand-only does not open the IMU serial port or check body tilt");
        const bool ready=readiness(config,sink);
        sink("INFO",std::string(o.test?"test_configuration_ready=":"hardware_motion_ready=")+std::to_string(ready));
        if(config.require_joystick&&!o.input.enabled()) throw std::runtime_error("Configuration requires --input joystick");
        if(o.check) {d2::write_exit_report(ready?0:2,"configuration ready="+std::to_string(ready));return ready?0:2;}
        if(!ready) throw std::runtime_error("Commissioning incomplete; no CAN/IMU opened, no motor enabled. See --check-config");
        config.qualify_motion();
        d2::TerminalInput terminal(!o.input.headless,hardware);
        if(o.ros)ros=std::make_unique<d2::RosInterface>(argc,argv,o.simulate,false,o.input.enabled(),config.battery);
        battery=std::make_unique<d2::BatterySession>(config.battery,ros.get(),sink);
        if(config.battery.enabled&&(!motion.smooth_lie_down||o.fast))throw std::runtime_error("Battery protection requires smooth_lie_down and real monotonic time");
        std::unique_ptr<d2::gamepad::Reader> joystick;
        if(o.input.enabled()) {
            joystick=std::make_unique<d2::gamepad::Reader>(o.input.device_path(),motion.velocity,o.input.profile);
            sink("INFO",o.input.profile=="literadio4"?"LiteRadio 4: SD=0, damping off, SE/SF released; stick position does not block startup (10 s timeout)":"Gamepad "+joystick->name()+"; release buttons and center sticks/D-pad (10 s timeout)");
            joystick->wait_ready([&]{return interrupted!=0||select_exit->requested();});
            sink("INFO",o.input.profile=="literadio4"?"LiteRadio 4 initialized; battery/hardware checks pending; wait for Ready for SD":"Gamepad input initialized; battery/hardware checks pending; wait for Ready for A");
        }
        bool input_failed=false;
        battery->wait_ready([&]{return interrupted!=0||select_exit->requested()||(joystick&&joystick->fault());});
        if(!o.output.empty())log=std::make_unique<d2::StandLog>(o.output);
        if(o.simulate) backend=std::make_unique<d2::ControlHardware>(config,std::make_unique<d2::SimBackend>(config,o.fault,&motion.rest));
        else backend=std::make_unique<d2::ControlHardware>(config,std::make_unique<d2::RealBackend>(config,sink));
        std::unique_ptr<d2::RealtimeGuard> realtime;
        if(hardware||o.simulate_rt) realtime=std::make_unique<d2::RealtimeGuard>(config.motor_cpu,config.motor_priority);
        backend->prepare([&]{battery->require_start_ready();return interrupted!=0||select_exit->requested()||(joystick&&joystick->fault())||(ros&&!ros->healthy());});
        battery->require_start_ready();battery->arm();
        if(joystick) joystick->begin_control([&]{return interrupted!=0||select_exit->requested();});
        auto snapshot=backend->snapshot();
        d2_sim::Context c; c.config=motion;c.log_sink=sink;
        d2::configure_lie_limits(c,config);
        for(size_t i=0;i<d2::N;++i) c.q[i]=snapshot.joints[i].q;
        FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::Factory>("Passive"),sink);
        d2_sim::reset(c,0);
        struct NoPolicy {int warm_frames=0;} no_policy;
        auto input_key=[&](char key) {
            if(!battery->allow_key(key)||!select_exit->allow_key(key))return;
            if(select_exit->active()&&(key=='P'||key=='p'))throw std::runtime_error("Select lie-down interrupted by manual damping");
            if(battery->latched()&&(key=='P'||key=='p'))throw std::runtime_error("Battery lie-down interrupted by manual damping");
            if(key=='N'||key=='n') {sink("WARNING","Navigation unavailable in stand-only mode");return;}
            if((c.key=='P'||c.key=='p')&&key!='P'&&key!='p')return;
            if(c.config.lie.adaptive()&&c.lie.locked()&&key!='P'&&key!='p'&&!(key=='0'&&d2_sim::can_reverse_to_stand(c)))return;
            c.key=d2::gamepad::choose(c.key,key=='p'?'P':key);
        };
        if(!o.input.headless) sink("INFO","terminal: 0 prepare+stand / 1 unavailable / 9 lie / P damping / x, Esc or Ctrl+C exit");
        sink("NOTE","damping settle >= 1 s before 0");
        d2::StandLogRow row;bool log_warned=false;
        const auto began=d2::now_ns(); auto next=began;
        int64_t max_late=0; size_t index=0,steps=0;uint64_t skipped=0;
        uint16_t failed_send_mask=0;
        bool startup_ready_announced=false;
        try {
        while(!interrupted) {
            if(ros&&!ros->healthy())throw std::runtime_error("ROS worker stopped");
            auto now=d2::now_ns();
            const double elapsed=o.fast?steps*motor_dt:double(now-began)/1e9;
            if(o.duration>0&&elapsed+1e-9>=o.duration) break;
            const auto lateness=o.fast?0:std::max<int64_t>(0,now-next);
            max_late=std::max(max_late,lateness);
            row.motor_period_ns=motor_period;row.wake_lateness_ns=lateness;
            if(!o.fast&&now-next>d2::DEADLINE_NS) throw std::runtime_error("Stand motor loop missed 10 ms deadline");
            snapshot=backend->snapshot(); now=d2::now_ns();
            row.feedback_age_ns=d2::maximum_feedback_age(snapshot,now);
            const auto health=d2::health_fault(snapshot,config.joints,now,motion.torque_limit,config.temperature_limit_c,true,config.imu_required);
            if(health) throw std::runtime_error("D2 feedback safety fault "+std::to_string(health));
            for(const auto& joint:snapshot.joints)
                if(std::abs(joint.tau)>std::min(motion.torque_limit,d2::peak_torque_limit(joint.dq))+1)
                    throw std::runtime_error("Stand feedback torque exceeds envelope");
            for(size_t i=0;i<d2::N;++i) {c.q[i]=snapshot.joints[i].q;c.dq[i]=snapshot.joints[i].dq;}
            c.now=elapsed;
            if(motion.lie.v3()){
                c.has_imu=true;c.feedback_fresh=d2::imu_fresh(snapshot,now);c.imu_quaternion=snapshot.quaternion;c.imu_gyro=snapshot.gyro;
                c.imu_acceleration=snapshot.acceleration;c.imu_acceleration_valid=snapshot.acceleration_valid;
                c.gyro_norm=std::sqrt(snapshot.gyro[0]*snapshot.gyro[0]+snapshot.gyro[1]*snapshot.gyro[1]+snapshot.gyro[2]*snapshot.gyro[2]);
                c.tilt=std::acos(std::clamp(1-2*(snapshot.quaternion[1]*snapshot.quaternion[1]+snapshot.quaternion[2]*snapshot.quaternion[2]),-1.,1.));
            }
            battery->poll(d2::now_ns());
            d2::gamepad::View input;
            if(joystick)input=joystick->take(c.state());
            const bool report_timeout=input.failure==d2::gamepad::Failure::report_timeout;
            if(report_timeout)select_exit->request_input_timeout();
            if(battery->begin(c,d2::now_ns())&&c.state()!="Passive"&&c.state()!="GetDown") {
                c.key='9';
            }
            if(select_exit->begin(c,config.battery,d2::now_ns())&&c.state()!="Passive"&&c.state()!="GetDown") {
                c.key='9';
            }
            const bool select_done_before=select_exit->advance(c,d2::now_ns());
            if(battery->advance(c,d2::now_ns())||select_done_before)break;
            if(joystick) {
                if(input.error&&!report_timeout) {
                    if(battery->latched())throw std::runtime_error(input.error);
                    input_failed=true;
                    sink("ERROR",std::string(input.error)+"; damping, STOP and exit; manual restart required");break;
                }
            }
            char events[64]{};const auto count=terminal.read(events,sizeof events);
            if(count<0){if(battery->latched())throw std::runtime_error("terminal disconnected during battery lie-down");input_failed=true;sink("ERROR","terminal disconnected");break;}
            bool quit=false,damp=input.key=='P';
            for(ssize_t k=0;k<count;++k) { quit|=events[k]=='x'||events[k]==27; damp|=events[k]=='p'||events[k]=='P'; }
            if(quit) break;
            if(damp)input_key('P');
            else if(joystick) {if(input.key)input_key(input.key);}
            else for(ssize_t k=0;k<count;++k)input_key(events[k]);
            while(index<o.events.size()&&o.events[index].first<=elapsed+1e-9) {
                const char key=o.events[index++].second;
                if(key=='x') { quit=true;break; }
                input_key(key);
            }
            if(quit) break;
            d2_sim::tick(c);
            const bool select_done=select_exit->advance(c,d2::now_ns());
            if(battery->advance(c,d2::now_ns())||select_done)break;
            const auto commands=d2::stand_commands(config,c,snapshot);
            if(o.simulate&&o.fault=="slow_control"&&steps==40)std::this_thread::sleep_for(std::chrono::milliseconds(12));
            if(o.simulate&&o.fault=="stale_before_send"&&steps==40)std::this_thread::sleep_for(std::chrono::milliseconds(2));
            const auto send_now=d2::now_ns();
            if(!o.fast&&send_now-next>d2::DEADLINE_NS)throw std::runtime_error("Stand motor loop execution missed 10 ms deadline");
            const auto send_health=d2::health_fault(snapshot,config.joints,send_now,motion.torque_limit,config.temperature_limit_c,true,config.imu_required);
            if(send_health)throw std::runtime_error("D2 feedback safety fault "+std::to_string(send_health));
            row.feedback_age_ns=d2::maximum_feedback_age(snapshot,send_now);
            const auto accepted=backend->send(commands,c.state()=="Passive");
            if(accepted!=0x0fff){failed_send_mask=0x0fff&~accepted;throw std::runtime_error("D2 CAN command send failed");}
            if(!startup_ready_announced&&c.now+1e-9>=c.ready_at) {
                startup_ready_announced=true;
                if(joystick&&c.state()=="Passive"&&!select_exit->active()&&!battery->latched())
                    sink("INFO",o.input.profile=="literadio4"?"Ready for SD: SD 0->32767 stands; SD 32767->0 lies; SE+SF unavailable in stand-only mode; axis[3]=32767 damping; SA off exits via launcher":"Ready for A: release A, then press A to stand; startup checks and 1 s settling complete. B lie / LB+X damping");
            }
            for(size_t i=0;i<d2::N;++i) {
                const auto& t=commands.joint[i];c.output_target[i]=t.q;c.output_velocity[i]=t.dq;
                c.output_kp[i]=t.kp;c.output_kd[i]=t.kd;
            }
            c.output_reference_velocity=c.reference_velocity;c.output_reference_acceleration=c.reference_acceleration;c.output_target_valid=true;
            c.lie.acknowledge_output(c.output_kp,c.output_kd,c.config.passive_kd);
            if(c.lie.completed)c.battery_lie.completed=true;
            output->publish(c,no_policy,{},{});
            if(ros)ros->publish(snapshot,c.state(),send_now,c.now>=c.ready_at);
            if(log) {
            row.time=elapsed;row.state=c.state();row.kp=c.kp;row.kd=c.kd;row.requests=c.unavailable_policy_requests;
            row.lie_phase=c.lie.phase;row.lie_duration=c.lie.duration;
            row.stand=d2_sim::stand_log(c);row.lie_support=c.lie.support.log;row.lie_estimate=c.lie.estimate;row.lie_v3=c.lie.phase_log();
                row.battery=battery->status(d2::now_ns());
                row.q=c.q;row.target=c.target;row.sent=commands;row.feedback=snapshot;
                for(size_t i=0;i<d2::N;++i)row.wire[i]=backend->wire_position(i,commands.motor[i].position);
                if(!log->push(row)&&!log_warned){sink("WARNING","CSV unavailable or full; counting dropped rows, control continues");log_warned=true;}
            }
            ++steps;
            if(!o.fast){next=d2::next_motor_deadline(next,d2::now_ns(),motor_period,skipped);sleep_until(next);}
        }
        } catch(const std::exception& e) {
            d2_sim::end_lie(c,d2::LieResult::aborted,e.what());
            row.protection_reason=e.what();row.stand=d2_sim::stand_log(c);row.lie_support=c.lie.support.log;row.lie_estimate=c.lie.estimate;row.lie_v3=c.lie.phase_log();
            row.time=c.now;row.state=c.state();row.lie_phase=c.lie.phase;
            if(log)log->push(row);
            if(!battery->latched()&&!select_exit->active())throw;
            battery->fault_hold();c.key='P';d2_sim::tick(c);
            sink("ERROR",e.what());
            const auto reason=d2::hold_healthy_motors(config,*backend,failed_send_mask,snapshot,d2::now_ns(),
                [&]{return interrupted||select_exit->requested()||(joystick&&joystick->fault())||
                    (o.simulate&&o.duration>0&&double(d2::now_ns()-began)/1e9>=o.duration);},sink,
                [&](const d2::Snapshot& measured,const d2::StandCommands& commands,int64_t now,int64_t late,uint16_t,uint16_t) {
                    battery->poll(now);row.battery=battery->status(now);
                    row.time=double(now-began)/1e9;row.state="Passive";row.kp=0;row.kd=d2::PASSIVE_KD;
                    row.feedback=measured;row.sent=commands;row.wake_lateness_ns=late;
                    row.feedback_age_ns=d2::maximum_feedback_age(measured,now);
                    for(size_t i=0;i<d2::N;++i){row.q[i]=measured.joints[i].q;row.target[i]=measured.joints[i].q;}
                    if(log)log->push(row);
                    d2_terminal::Frame frame;frame.phase=d2_terminal::Phase::Passive;frame.now=row.time;output->publish(frame);
                    if(ros&&ros->healthy())ros->publish(measured,"Passive",now,false,{},{},false,false,e.what());
                },sleep_until);
            throw std::runtime_error(std::string(e.what())+"; Passive fault hold ended: "+reason);
        }
        // Normal exit: fresh-feedback damping, confirmed STOP, then restoration.
        d2_sim::end_lie(c,input_failed?d2::LieResult::aborted:d2::LieResult::cancelled,
            input_failed?"input disconnected":"manual stop or requested runtime duration");
        row.lie_v3=c.lie.phase_log();
        c.key='P'; d2_sim::tick(c);
        for(int n=0;n<config.command_hz/10;++n) {
            snapshot=backend->snapshot();
            if(d2::health_fault(snapshot,config.joints,d2::now_ns(),motion.torque_limit,config.temperature_limit_c,true,config.imu_required)) break;
            if(backend->send(d2::stand_commands(config,c,snapshot),c.state()=="Passive")!=0x0fff) break;
            std::this_thread::sleep_for(std::chrono::nanoseconds(motor_period));
        }
        const bool stopped=backend->stop();
        const bool restored=stopped&&backend->restore();
        battery->finishing(stopped&&restored);battery->poll(d2::now_ns());row.battery=battery->status(d2::now_ns());
        if(log)log->push(row);
        const bool logged=!log||log->close();
        std::ostringstream result;
        result<<"stopped="<<stopped<<" parameters_restored="<<restored<<' '<<backend->statistics()
                 <<" max_lateness_ms="<<std::max<int64_t>(0,max_late)/1e6
                 <<" motor_period_ns="<<motor_period<<" cycles="<<steps<<" skipped_cycles="<<skipped
                 <<" log_dropped="<<(log?log->dropped():0)<<" log_ok="<<logged<<battery->report()<<select_exit->report();
        sink(stopped&&restored?"INFO":"ERROR",result.str());
        const int code=stopped&&restored&&!input_failed&&(!select_exit->active()||select_exit->completed())?0:1;
        if(ros)ros->stopped(code?result.str():"");
        d2::write_exit_report(code,result.str());
        return code;
    } catch(const std::exception& e) {
        std::string report=std::string("fatal: ")+e.what();
        if(battery)report+=battery->report();
        if(select_exit)report+=select_exit->report();
        if(output)output->event("ERROR",std::string("fatal: ")+e.what());else std::cerr<<"[D2] fatal: "<<e.what()<<'\n';
        // Do not generate new motion from stale or invalid feedback on a fault.
        if(backend) {
            try { const bool stopped=backend->stop(); const bool restored=stopped&&backend->restore();
                report+="; fault cleanup stopped="+std::to_string(stopped)+" parameters_restored="+std::to_string(restored);
                if(output)output->event("ERROR",report);
            } catch(const std::exception& cleanup) {report+="; STOP cleanup failed: "+std::string(cleanup.what());if(output)output->event("ERROR",report);}
        }
        if(ros){ros->event("ERROR",report);ros->stopped(report);}
        d2::write_exit_report(1,report);
        return 1;
    }
}
