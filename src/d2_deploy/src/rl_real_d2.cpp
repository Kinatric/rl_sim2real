// Current D2 hardware RL entry; loads the selected policy.onnx at startup.
#include "d2/hardware_adapter.hpp"
#include "d2/feedback_damping.hpp"
#include "d2/battery_session.hpp"
#include "d2/select_exit.hpp"
#include "d2/fault_hold.hpp"
#include "d2_terminal.hpp"
#include "d2/joystick.hpp"
#include "d2/terminal_input.hpp"
#include "d2/ros_interface.hpp"
#include "d2/launch_report.hpp"
#include "d2/realtime.hpp"
#include "d2/async_policy31500.hpp"
#include "d2/rl31500_log.hpp"
#include "d2/stand.hpp"
#include <csignal>
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <termios.h>

namespace {
volatile std::sig_atomic_t interrupted=0;
void signal_stop(int signum) { interrupted=signum; }
struct Options {
    d2::gamepad::Options input;
    std::filesystem::path config,motion,mapping,output,bundle;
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
        else if(a=="--policy-bundle") o.bundle=value();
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
            std::cout<<"rl_real_d2 --config FILE --motion-config FILE --mapping-config FILE\n"
                       "  [--check-config] [--duration-s N] [--test (supervised hardware, runtime checks)]\n"
                       "Software-only: --simulate [--simulate-rt (configured CPU/FIFO/mlock)] [--events 1:0,9:9] [--output FILE] [--fault NAME]\n"
                       "Input: --input keyboard|joystick [--joystick-profile xbox|literadio4] [--joystick-device PATH] [--headless]\n"
                       "ROS launch: --ros (enables cmd_vel and feedback); N / plain X release: navigation toggle\n"
                       "Gamepad: A stand / B lie / RB+Up RL / LB+X damping; release controls at startup\n"
                       "LiteRadio 4: SD stand/lie, SE+SF RL (RL mode), axis[3]=32767 damping; SA on/off via launcher\n"
                       "Terminal: 0 stand / 1 RL / 9 lie / P damping / x or Ctrl+C exit\n";
            std::exit(0);
        } else throw std::runtime_error("Unknown argument: "+a);
    }
    if(o.config.empty()||o.motion.empty()||o.mapping.empty()) throw std::runtime_error("All three configuration paths are required");
    if(o.test&&o.simulate) throw std::runtime_error("Choose hardware --test or software --simulate");
    if(o.simulate_rt&&!o.simulate)throw std::runtime_error("--simulate-rt requires --simulate; no hardware backend is selected");
    if(!std::isfinite(o.duration)||o.duration<0) throw std::runtime_error("Invalid duration");
    if(!o.simulate&&(o.fast||!o.events.empty()||!o.fault.empty()))
        throw std::runtime_error("Automatic events and fault injection are software-test only");
    if(o.fast)throw std::runtime_error("Async policy tests require real monotonic time; --fast is unsupported");
    if(o.bundle.empty())throw std::runtime_error("--policy-bundle is required");
    for(auto e:o.events) if(!std::isfinite(e.first)||e.first<0) throw std::runtime_error("Invalid event time");
    o.input.validate(o.fast,!o.events.empty());
    std::stable_sort(o.events.begin(),o.events.end());
    return o;
}
void sleep_until(int64_t ns) {
    timespec t{ns/1'000'000'000,ns%1'000'000'000};
    while(!interrupted&&clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr)==EINTR) {}
}
bool readiness(const d2::Config& c, const d2_terminal::Sink& sink) {
    for(const auto& missing:c.incomplete_fields) sink("WARNING","missing "+missing);
    if(c.simulation) return c.incomplete_fields.empty();
    if(c.commissioning_test) {
        sink("INFO","supervised test: historical approval records waived; CAN/IMU freshness, timeout checks remain enabled");
        return c.incomplete_fields.empty();
    }
    for(const auto& flag:std::array<std::pair<const char*,bool>,3>{{
        {"commissioned",c.commissioned},{"imu.calibrated",c.imu_calibrated},
        {"safety.watchdog_verified",c.watchdog_verified}}})
        if(!flag.second) sink("WARNING",std::string("pending ")+flag.first);
    return c.incomplete_fields.empty()&&c.commissioned&&c.imu_calibrated&&c.watchdog_verified;
}
}

int main(int argc,char** argv) {
    std::unique_ptr<d2_terminal::Display> output;
    std::unique_ptr<d2::RosInterface> ros;
    std::unique_ptr<d2::ControlHardware> backend;
    std::unique_ptr<d2::BatterySession> battery;
    std::unique_ptr<d2::SelectExit> select_exit;
    bool hardware=false;
    std::unique_ptr<d2::RLLog> log;d2::RLLogRow row;
    try {
        std::cout<<std::unitbuf;
        std::signal(SIGINT,signal_stop); std::signal(SIGTERM,signal_stop);std::signal(SIGHUP,signal_stop);std::signal(SIGPIPE,signal_stop);
        select_exit=std::make_unique<d2::SelectExit>();
        const auto o=parse(d2::non_ros_arguments(argc,argv));
        output=std::make_unique<d2_terminal::Display>();
        const auto sink=[&](const char* level,const std::string& message) {
            output->event(level,message);if(ros)ros->event(level,message);
        };
        const auto config=d2::Config::load(o.config,false,o.test||o.simulate,true,o.check);
        const auto motion=d2_sim::load_config(o.motion);
        if(motion.lie.v3()&&!o.simulate&&(!motion.lie.v3_settings.simulation_qualified||!motion.lie.v3_settings.brake_calibrated||motion.lie.v3_settings.probe_progress>=0))throw std::runtime_error("v3 requires a qualified non-probe braking profile");
        const auto motor_period=config.motor_period_ns();
        const double motor_dt=double(motor_period)/1e9;
        d2::verify_mapping(config,o.mapping);
        d2::validate_stand_profile(config,motion);
        if(config.simulation!=o.simulate) throw std::runtime_error("Software backend requires both simulation:true and --simulate");
        hardware=!o.simulate;
        std::ostringstream details;
        details<<"D2 RL / "<<(hardware?"HARDWARE":"software interface test (not MuJoCo)")
               <<"; prepare="<<motion.prepare_seconds<<" s, rise(S-curve)="<<motion.rise_seconds
               <<" s, lie="<<motion.lie_seconds<<"+"<<motion.lie_hold_seconds<<"+"<<motion.lie_release_seconds
               <<" s (descent/hold/unload); Kp="<<motion.kp<<", Kd="<<motion.kd
               <<", torque cap="<<motion.torque_limit<<" Nm"
               <<", velocity_mode="<<motion.velocity.mode<<", stop_budget="
               <<(motion.velocity.mode=="ruckig"?motion.velocity.stop_timeout_seconds:motion.velocity.deceleration_seconds)<<" s"
               <<", motor temperature stop >= "<<config.temperature_limit_c<<" C (all 12 motors)";
        if(motion.stand_up.adaptive()){details.str("");details<<"D2 RL / "<<(hardware?"HARDWARE":"software interface test")<<"; prepare/rise/return=adaptive Ruckig; stand Kp="<<motion.kp<<", Kd="<<motion.kd<<"; velocity_mode="<<motion.velocity.mode;}
        sink("INFO",details.str());
        std::ostringstream imu_details;
        imu_details<<"IMU gyro_sign (sensor XYZ)="<<config.gyro_sign[0]<<","<<config.gyro_sign[1]<<","<<config.gyro_sign[2]
                   <<"; correction before mount rotation; CSV wx/wy/wz are body rates";
        sink("INFO",imu_details.str());
        if(o.simulate_rt)sink("INFO","Software backend with configured motor CPU/FIFO/mlock and policy CPU/SCHED_OTHER; no CAN/IMU opened");
        sink("NOTE","Persistent overload budget removed; torque, temperature, motor-fault and communication checks remain enabled.");
        const bool ready=readiness(config,sink);
        sink("INFO",std::string(o.test?"test_configuration_ready=":"hardware_motion_ready=")+(ready?"1":"0"));
        d2_sim::Context validation_context;validation_context.config=motion;validation_context.log_sink=sink;d2_sim::Policy validation_policy;
        d2::RL31500 validate_profile(config,validation_context,validation_policy);
        sink("NOTE","hardware acceptance: PENDING; configured runtime stop switches apply");
        if(motion.policy_sha256.empty()&&!std::filesystem::exists(o.bundle/"policy.json")&&!std::filesystem::is_symlink(o.bundle/"policy.json"))
            throw std::runtime_error("Legacy shared motion config must select policy_sha256");
        auto inference=d2::load_policy(o.bundle,sink,motion.policy_sha256);
        if(config.require_joystick&&!o.input.enabled()) throw std::runtime_error("Configuration requires --input joystick");
        if(o.check) {d2::write_exit_report(ready?0:2,"configuration ready="+std::to_string(ready));return ready?0:2;}
        if(!ready) throw std::runtime_error("Commissioning incomplete; no CAN/IMU opened, no motor enabled. See --check-config");
        config.qualify_motion();
        d2::TerminalInput terminal(!o.input.headless,hardware);
        if(o.ros)ros=std::make_unique<d2::RosInterface>(argc,argv,o.simulate,true,o.input.enabled(),config.battery);
        battery=std::make_unique<d2::BatterySession>(config.battery,ros.get(),sink);
        if(config.battery.enabled&&!motion.smooth_lie_down)throw std::runtime_error("Battery protection requires smooth_lie_down");
        std::unique_ptr<d2::gamepad::Reader> joystick;
        if(o.input.enabled()) {
            joystick=std::make_unique<d2::gamepad::Reader>(o.input.device_path(),motion.velocity,o.input.profile);
            sink("INFO",o.input.profile=="literadio4"?"LiteRadio 4: SD=0, damping off, SE/SF released; stick position does not block startup (10 s timeout)":"Gamepad "+joystick->name()+"; release buttons and center sticks/D-pad (10 s timeout)");
            joystick->wait_ready([&]{return interrupted!=0||select_exit->requested();});
            sink("INFO",o.input.profile=="literadio4"?"LiteRadio 4 initialized; battery/hardware checks pending; wait for Ready for SD":"Gamepad input initialized; battery/hardware checks pending; wait for Ready for A");
        }
        bool input_failed=false;
        battery->wait_ready([&]{return interrupted!=0||select_exit->requested()||(joystick&&joystick->fault());});
        auto csv_path=o.output.empty()?std::filesystem::path("/home/navbot/deployment-logs/d2-real-rl31500")/(std::to_string(d2::now_ns())+".csv"):o.output;
        log=std::make_unique<d2::RLLog>(csv_path);sink("INFO","CSV "+csv_path.string());
        d2_sim::Policy policy;policy.log_sink=sink;
        d2::AsyncPolicy31500 async(policy,inference,(hardware||o.simulate_rt)?config.policy_cpu:-1,o.fault);

        if(o.simulate) backend=std::make_unique<d2::ControlHardware>(config,std::make_unique<d2::SimBackend>(config,o.fault,&motion.rest));
        else backend=std::make_unique<d2::ControlHardware>(config,std::make_unique<d2::RealBackend>(config,sink));
        std::unique_ptr<d2::RealtimeGuard> realtime;
        if(hardware||o.simulate_rt) realtime=std::make_unique<d2::RealtimeGuard>(config.motor_cpu,config.motor_priority);
        backend->prepare([&]{battery->require_start_ready();return interrupted!=0||select_exit->requested()||(joystick&&joystick->fault())||(ros&&!ros->healthy());});
        battery->require_start_ready();battery->arm();
        if(joystick) joystick->begin_control([&]{return interrupted!=0||select_exit->requested();});
        auto snapshot=backend->snapshot();
        d2_sim::Context c; c.config=motion;c.log_sink=sink;
        for(size_t i=0;i<d2::N;++i) c.q[i]=snapshot.joints[i].q;
        FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::PolicyFactory>(policy),sink);
        d2_sim::reset(c,0);
        d2::RL31500 controller(config,c,policy);
        controller.input.joystick_enabled=bool(joystick);
        auto& navigation=controller.input.navigation;
        auto input_key=[&](char key,int64_t now) {
            if(!battery->allow_key(key)||!select_exit->allow_key(key))return;
            if(select_exit->active()&&(key=='P'||key=='p'))throw std::runtime_error("Select lie-down interrupted by manual damping");
            if(battery->latched()&&(key=='P'||key=='p'))throw std::runtime_error("Battery lie-down interrupted by manual damping");
            if((key=='N'||key=='n')&&!ros) {sink("WARNING","Navigation requires the ROS launch entry");return;}
            controller.key(key,now,bool(ros));
            if(key=='N'||key=='n')sink("INFO",std::string("Navigation mode: ")+
                (navigation.enabled()?"ON; braking before accepting fresh /cmd_vel":"OFF; braking then neutral gate"));
        };
        if(!o.input.headless) sink("INFO","terminal: 0 prepare+stand / 1 RL / 9 lie / P damping / x, Esc or Ctrl+C exit");
        sink("NOTE","damping settle >= 1 s before 0");
        sink("INFO","Velocity order x/y/yaw (m/s, m/s, rad/s): req=input request; applied=policy input, not measured speed.");
        const auto began=d2::now_ns(); auto next=began;
        int64_t max_late=0; size_t index=0,steps=0;uint64_t skipped=0;bool log_warned=false;
        uint16_t failed_send_mask=0;
        bool startup_ready_announced=false;
        const auto damp_after_fault=[&](const std::string& error) {
            if(battery->latched())battery->fault_hold();
            d2_sim::end_lie(c,d2::LieResult::aborted,error);
            // Publish the cause before entering the unbounded fault-hold loop.
            // Capture the failing sample before Passive resets the lie state.
            sink("ERROR",error);
            row.state=c.state();row.lie_phase=c.lie.phase;
            row.lie_requested_at=c.lie.requested_at;row.lie_began=c.lie.began;
            row.lie_duration=c.lie.duration;row.lie_plan_us=c.lie.planning_us;row.lie_release_at=c.lie.release_at;
            row.stand=d2_sim::stand_log(c);row.lie_support=c.lie.support.log;row.lie_estimate=c.lie.estimate;row.lie_v3=c.lie.phase_log();
            row.reason=error;
            row.stop_reason="fault";row.input_gate="fault";row.velocity_phase.fill("idle");row.command_acceleration.fill(0);row.velocity_planning_us.fill(0);
            row.transmitted=false;row.transmitted_mask=0;log->push(row);
            navigation.disable();controller.ramp.clear();c.velocity_command.fill(0);
            async.shutdown();policy.sample_hook=[](double,bool){};policy.clear_hook={};
            controller.key('P');d2_sim::tick(c); // Reuse the existing Passive FSM state.
            policy.external_ready=false;policy.fault=true;policy.action.fill(0);
            if(error.find("feedback safety code 3")!=std::string::npos)
                sink("ERROR","raw motor fault sources: "+backend->statistics());
            const auto end_reason=d2::hold_healthy_motors(config,*backend,failed_send_mask,row.feedback,row.feedback_checked_ns,
                [&]{return interrupted||select_exit->requested()||(joystick&&joystick->fault())||
                    (o.duration>0&&(!battery->latched()||o.simulate)&&double(d2::now_ns()-began)/1e9>=o.duration);},sink,
                [&](const d2::Snapshot& measured,const d2::StandCommands& commands,int64_t send_now,int64_t late,uint16_t accepted,uint16_t selected) {
                battery->poll(send_now);if(battery->latched())battery->fault_hold();row.battery=battery->status(d2::now_ns());
                row.time=double(send_now-began)/1e9;row.state="Passive";row.reason=error;
                row.feedback=measured;row.feedback_checked_ns=send_now;
                row.feedback_age_ns=d2::maximum_feedback_age(measured,send_now);
                row.imu_receipt_age_ns=send_now-measured.imu_receipt_ns;row.imu_sample_age_ns=send_now-measured.imu_stamp;
                row.wake_lateness_ns=late;
                row.requested.fill(0);row.applied.fill(0);row.action.fill(0);row.raw.fill(0);row.policy_target.fill(0);
                row.sent=commands;row.latency=row.age=row.end_to_end=0;
                row.transmitted=accepted!=0;row.transmitted_mask=accepted;row.damping_mask=selected;
                for(size_t i=0;i<d2::N;++i)row.wire[i]=(accepted&(1U<<i))?backend->wire_position(i,commands.motor[i].position):0;
                if(!log->push(row)&&!log_warned) {
                    sink("WARNING","CSV unavailable or full during fault damping; control continues");log_warned=true;
                }
                d2_terminal::Frame frame;frame.phase=d2_terminal::Phase::Passive;frame.now=row.time;output->publish(frame);
                if(ros&&ros->healthy())ros->publish(measured,"Passive",send_now,false,row.requested,row.applied,false,false,error);
                },sleep_until);
            throw std::runtime_error(error+"; Passive fault hold ended: "+end_reason);
        };
        try {
        while(!interrupted) {
            if(ros&&!ros->healthy())throw std::runtime_error("ROS worker stopped");
            if(o.simulate&&o.fault=="ros_worker_stop"&&steps==40)throw std::runtime_error("ROS worker stopped (software injection)");
            auto now=d2::now_ns();
            const double elapsed=o.fast?steps*motor_dt:double(now-began)/1e9;
            if(o.duration>0&&elapsed+1e-9>=o.duration) break;
            const auto lateness=o.fast?0:std::max<int64_t>(0,now-next);
            max_late=std::max(max_late,lateness);
            row.motor_period_ns=motor_period;row.wake_lateness_ns=lateness;
            if(!o.fast&&now-next>d2::DEADLINE_NS) throw std::runtime_error("RL motor loop missed 10 ms deadline");
            snapshot=backend->snapshot(); now=d2::now_ns();
            row.feedback_age_ns=d2::maximum_feedback_age(snapshot,now);
            row.imu_receipt_age_ns=now-snapshot.imu_receipt_ns;row.imu_sample_age_ns=now-snapshot.imu_stamp;
            row.time=elapsed;row.feedback=snapshot;row.feedback_checked_ns=now;row.state=c.state();row.transmitted=false;row.transmitted_mask=0;
            const auto health=d2::feedback_error(snapshot,config,now);
            if(!health.empty())throw std::runtime_error(health);
            for(const auto& joint:snapshot.joints)
                if(std::abs(joint.tau)>std::min(motion.torque_limit,d2::peak_torque_limit(joint.dq))+1)
                    throw std::runtime_error("RL feedback torque exceeds envelope");
            for(size_t i=0;i<d2::N;++i) {c.q[i]=snapshot.joints[i].q;c.dq[i]=snapshot.joints[i].dq;}
            c.now=elapsed;
            battery->poll(d2::now_ns());
            d2::gamepad::View input;
            if(joystick)input=joystick->take(c.state());
            const bool report_timeout=input.failure==d2::gamepad::Failure::report_timeout;
            if(report_timeout)select_exit->request_input_timeout();
            if(battery->begin(c,d2::now_ns())) {
                navigation.disable();
                if(c.state()!="Passive"&&c.state()!="GetDown")controller.key('9',d2::now_ns(),false);
            }
            if(select_exit->begin(c,config.battery,d2::now_ns())) {
                navigation.disable();
                if(c.state()!="Passive"&&c.state()!="GetDown")controller.key('9',d2::now_ns(),false);
            }
            const bool select_done_before=select_exit->advance(c,d2::now_ns());
            if(battery->advance(c,d2::now_ns())||select_done_before)break;
            if(joystick) {
                if(input.error&&!report_timeout) {
                    if(battery->latched())throw std::runtime_error(input.error);
                    controller.ramp.clear();input_failed=true;row.reason=input.error;
                    sink("ERROR",std::string(input.error)+"; damping, STOP and exit; manual restart required");break;
                }
            }
            char events[64]{};const auto count=terminal.read(events,sizeof events);
            if(count<0) {if(battery->latched())throw std::runtime_error("terminal disconnected during battery lie-down");input_failed=true;row.reason="terminal disconnected";sink("ERROR",row.reason);break;}
            bool quit=false,damp=input.key=='P';
            for(ssize_t k=0;k<count;++k){quit|=events[k]=='x'||events[k]==27;damp|=events[k]=='P'||events[k]=='p';}
            if(quit){row.reason="terminal exit";break;}
            d2::VelocityInput external;
            if(ros&&ros->take_velocity(external))navigation.receive(external);
            // Input readers can publish after the feedback clock read. Timestamp
            // validation must use a clock captured after acquiring their inputs.
            now=d2::now_ns();
            if(damp)input_key('P',now);
            else if(joystick) {if(input.key)input_key(input.key,now);}
            else for(ssize_t k=0;k<count;++k)input_key(events[k],now);
            while(index<o.events.size()&&o.events[index].first<=elapsed+1e-9){
                char key=o.events[index++].second;if(key=='x'){quit=true;break;}input_key(key,now);
            }
            if(quit)break;
            if(!battery->latched()&&!select_exit->active()&&controller.input.update(c.state(),now,input.sample.manual()))
                sink("WARNING","/cmd_vel timeout (300 ms); returning to stand; toggle N/X to re-enable navigation");
            async.observed_ns=std::min(snapshot.imu_stamp,snapshot.imu_receipt_ns);
            for(auto& joint:snapshot.joints)async.observed_ns=std::min(async.observed_ns,joint.stamp);
            controller.update(snapshot,now);
            const bool select_done=select_exit->advance(c,d2::now_ns());
            if(battery->advance(c,d2::now_ns())||select_done)break;
            if(o.simulate&&o.fault=="invalid_command"&&steps==40)controller.sent.joint[0].kd=NAN;
            const auto& commands=controller.sent;
            row.time=elapsed;row.state=c.state();row.feedback=snapshot;row.raw=c.target;row.action=policy.action;row.policy_target=policy.target;
            row.lie_phase=c.lie.phase;row.lie_requested_at=c.lie.requested_at;row.lie_began=c.lie.began;
            row.lie_duration=c.lie.duration;row.lie_plan_us=c.lie.planning_us;row.lie_release_at=c.lie.release_at;
            row.target_acceleration=c.target_acceleration;
            row.stand=d2_sim::stand_log(c);row.lie_support=c.lie.support.log;row.lie_estimate=c.lie.estimate;row.lie_v3=c.lie.phase_log();
            row.battery=battery->status(d2::now_ns());
            row.requested=controller.ramp.requested;row.applied=controller.ramp.applied;row.sent=commands;
            row.input_source=controller.input.source();row.input_stamp=controller.input.input_stamp;
            row.input_gate=controller.input.gate();row.stop_reason=select_exit->active()?(select_exit->input_timeout()?"input_timeout":"select_lie_exit"):controller.input.stop_reason;
            row.velocity_mode=controller.ramp.settings.mode;
            row.command_acceleration=controller.ramp.command_acceleration;
            for(size_t i=0;i<3;++i) {
                row.velocity_phase[i]=d2::phase_name(controller.ramp.axes[i].phase);
                const auto& path=controller.ramp.trajectories[i];
                row.velocity_planning_us[i]=path.calculation_us;row.velocity_fallback[i]=path.fallback_reason;
                row.velocity_fallback_count[i]=path.fallbacks;row.velocity_clamps[i]=path.clamps;
            }
            row.joystick_reader_stamp=input.sample.stamp;row.joystick_event_stamp=input.sample.last_event_ns;
            row.epoch=async.session();row.sequence=async.result_sequence();row.latency=policy.latency_ms;
            row.age=async.action_age_ns/1e6;row.end_to_end=async.end_to_end_ns/1e6;row.reason=async.failure;row.transmitted=false;
            for(size_t i=0;i<d2::N;++i)row.wire[i]=backend->wire_position(i,commands.motor[i].position);
            if(o.simulate&&o.fault=="slow_control"&&steps==40)std::this_thread::sleep_for(std::chrono::milliseconds(12));
            if(o.simulate&&o.fault=="stale_before_send"&&steps==40)std::this_thread::sleep_for(std::chrono::milliseconds(2));
            const auto send_now=d2::now_ns();
            if(!o.fast&&send_now-next>d2::DEADLINE_NS)throw std::runtime_error("RL motor loop execution missed 10 ms deadline");
            row.feedback_checked_ns=send_now;
            const auto send_health=d2::feedback_error(snapshot,config,send_now);
            if(!send_health.empty())throw std::runtime_error(send_health);
            row.feedback_age_ns=d2::maximum_feedback_age(snapshot,send_now);
            row.imu_receipt_age_ns=send_now-snapshot.imu_receipt_ns;row.imu_sample_age_ns=send_now-snapshot.imu_stamp;
            const auto accepted=backend->send(commands,c.state()=="Passive");
            if(accepted!=0x0fff){failed_send_mask=0x0fff&~accepted;throw std::runtime_error("D2 CAN command send failed");}
            controller.commit_sent();row.transmitted=true;row.transmitted_mask=0x0fff;
            row.lie_phase=c.lie.phase;row.lie_v3=c.lie.phase_log();
            if(!startup_ready_announced&&c.now+1e-9>=c.ready_at) {
                startup_ready_announced=true;
                if(joystick&&c.state()=="Passive"&&!select_exit->active()&&!battery->latched()&&async.failure.empty())
                    sink("INFO",o.input.profile=="literadio4"?"Ready for SD: SD 0->32767 stands; SD 32767->0 lies; SE+SF enters RL after Stand; axis[3]=32767 damping; SA off exits via launcher":"Ready for A: release A, then press A to stand; startup checks and 1 s settling complete. B lie / RB+Up RL / LB+X damping");
            }
            if(!log->push(row)&&!log_warned){sink("WARNING","CSV unavailable or full; counting dropped rows, control continues");log_warned=true;}
            output->publish(c,policy,row.requested,row.applied,false,controller.ramp.destination);
            if(ros)ros->publish(snapshot,c.state(),send_now,c.now>=c.ready_at&&async.failure.empty(),
                row.requested,row.applied,navigation.enabled(),navigation.timed_out(),async.failure);
            ++steps;
            if(!o.fast){next=d2::next_motor_deadline(next,d2::now_ns(),motor_period,skipped);sleep_until(next);}
        }
        } catch(const std::exception& e) {damp_after_fault(e.what());}
        // Normal exit: fresh-feedback damping, confirmed STOP, then restoration.
        d2_sim::end_lie(c,input_failed?d2::LieResult::aborted:d2::LieResult::cancelled,
            input_failed?"input disconnected":"manual stop or requested runtime duration");
        row.lie_v3=c.lie.phase_log();
        controller.key('P');
        for(int n=0;n<config.command_hz/10;++n) {
            snapshot=backend->snapshot();
            if(!d2::feedback_error(snapshot,config,d2::now_ns()).empty()) break;
            c.now+=motor_dt;controller.update(snapshot,d2::now_ns());
            if(backend->send(controller.sent,c.state()=="Passive")!=0x0fff) break;
            std::this_thread::sleep_for(std::chrono::nanoseconds(motor_period));
        }
        const bool stopped=backend->stop();
        const bool restored=stopped&&backend->restore();
        battery->finishing(stopped&&restored);battery->poll(d2::now_ns());row.battery=battery->status(d2::now_ns());
        async.shutdown();row.transmitted=false;row.transmitted_mask=0;
        row.requested.fill(0);row.applied.fill(0);row.velocity_phase.fill("idle");row.command_acceleration.fill(0);row.velocity_planning_us.fill(0);
        row.stop_reason=input_failed?"input_fault":interrupted?"signal_exit":select_exit->active()?(select_exit->input_timeout()?"input_timeout":"select_exit"):"exit";
        if(row.reason.empty())row.reason=interrupted?"signal exit":"normal exit";
        log->push(row);
        const bool logged=log->close();
        std::ostringstream result;
        result<<"stopped="<<stopped<<" parameters_restored="<<restored<<' '<<backend->statistics()
              <<" max_lateness_ms="<<std::max<int64_t>(0,max_late)/1e6
              <<" motor_period_ns="<<motor_period<<" cycles="<<steps<<" skipped_cycles="<<skipped
              <<" log_dropped="<<log->dropped()<<" log_ok="<<logged<<battery->report()<<select_exit->report();
        if(!async.failure.empty()) result<<"; policy fault: "<<async.failure;
        sink(stopped&&restored?"INFO":"ERROR",result.str());
        const int exit_code=stopped&&restored&&!input_failed&&(!select_exit->active()||select_exit->completed())?0:1;
        if(ros)ros->stopped(exit_code?result.str():async.failure);
        d2::write_exit_report(exit_code,result.str());
        return exit_code;
    } catch(const std::exception& e) {
        std::string report=std::string("fatal: ")+e.what();
        if(battery)report+=battery->report();
        if(select_exit)report+=select_exit->report();
        if(output)output->event("ERROR",std::string("fatal: ")+e.what());
        else std::cerr<<"[D2] fatal: "<<e.what()<<'\n';
        if(ros)ros->event("ERROR",report);
        if(log){row.reason=e.what();row.transmitted=false;row.transmitted_mask=0;log->push(row);}
        // Do not generate new motion from stale or invalid feedback on a fault.
        if(backend) {
            try { const bool stopped=backend->stop(); const bool restored=stopped&&backend->restore();
                report+=std::string("; fault cleanup stopped=")+(stopped?"1":"0")+" parameters_restored="+(restored?"1":"0");
                if(output)output->event("ERROR",std::string("fault cleanup stopped=")+(stopped?"1":"0")+" parameters_restored="+(restored?"1":"0")+"; reason: "+e.what());
                if(output)output->event("INFO","fault transport statistics: "+backend->statistics());
            } catch(const std::exception& cleanup) { report+=std::string("; STOP cleanup failed: ")+cleanup.what();if(output)output->event("ERROR",std::string("STOP cleanup failed: ")+cleanup.what()+"; original fault: "+e.what()); }
        }
        if(ros) {ros->event("ERROR",report);ros->stopped(report);}
        d2::write_exit_report(1,report);
        return 1;
    }
}
