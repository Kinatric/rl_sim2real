// Independent, hardware-free D2 simulator. Reuses the project's full MuJoCo UI.
#include "d2_stand_config.hpp"
#include "d2_terminal.hpp"
#include "d2_sim_policy.hpp"
#include "sim_support.hpp"
#include "d2/policy_contract.hpp"
#include "d2/rl31500.hpp"
#include "d2/joystick.hpp"
#include "simulate.h"
#include "glfw_adapter.h"
#include <yaml-cpp/yaml.h>
#include <mujoco/mujoco.h>
#include <chrono>
#include <csignal>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <thread>
#include <sstream>
#include <deque>
#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

namespace fs = std::filesystem;
using namespace d2_sim;
namespace {
volatile std::sig_atomic_t interrupted = 0;
void on_signal(int) { interrupted = 1; }
void require(bool ok, const std::string& message) {
    if(!ok) throw std::runtime_error(message);
}
struct Terminal {
    termios saved{}; int flags=-1; bool changed=false;
    Terminal() {
        flags=fcntl(STDIN_FILENO,F_GETFL);
        if(isatty(STDIN_FILENO) && tcgetattr(STDIN_FILENO,&saved)==0) {
            auto raw=saved; raw.c_lflag &= ~(ICANON|ECHO); // retain ISIG for Ctrl+C
            raw.c_cc[VMIN]=0; raw.c_cc[VTIME]=0;
            changed=tcsetattr(STDIN_FILENO,TCSANOW,&raw)==0;
        }
        if(flags>=0) fcntl(STDIN_FILENO,F_SETFL,flags|O_NONBLOCK);
    }
    ~Terminal() {
        if(changed) tcsetattr(STDIN_FILENO,TCSANOW,&saved);
        if(flags>=0) fcntl(STDIN_FILENO,F_SETFL,flags);
    }
};

struct Options {
    fs::path config=fs::path(PROJECT_ROOT)/"src/d2_deploy/config/d2_mujoco.yaml";
    fs::path scene=fs::path(PROJECT_ROOT)/"src/d2_sim/models/scene_flat.xml";
    fs::path bundle=fs::path(PROJECT_ROOT)/"policy/d2_active";
    fs::path motor=fs::path(PROJECT_ROOT)/"src/d2_sim/config/motor.yaml";
    fs::path output;
    std::string velocity_mode,lie_mode; // Optional startup-only test/CLI overrides.
    fs::path hardware_config=fs::path(PROJECT_ROOT)/"src/d2_deploy/config/hardware_rl31500.yaml";
    d2::gamepad::Options input;
    struct VelocityEvent {double time;std::array<double,3> value;};
    std::vector<VelocityEvent> velocity_events;
    double friction=1.;
    int delay_steps=4, cycles=3;
    bool headless=false, automatic=false, check=false, initial_stand=false;
    double duration=0;
    std::vector<std::pair<double,char>> events;
};
Options options(int argc,char** argv) {
    Options o;
    for(int i=1;i<argc;++i){
        std::string a=argv[i];
        auto value=[&](){require(i+1<argc,"Missing value for "+a);return std::string(argv[++i]);};
        if(a=="--headless")o.headless=true;
        else if(a=="--check-model")o.check=true;
        else if(a=="--auto-cycle")o.automatic=true;
        else if(a=="--initial-stand")o.initial_stand=true;
        else if(a=="--config")o.config=value();
        else if(a=="--velocity-mode")o.velocity_mode=value();
        else if(a=="--lie-mode")o.lie_mode=value();
        else if(a=="--hardware-config")o.hardware_config=value();
        else if(a=="--input")o.input.source=value();
        else if(a=="--joystick-device")o.input.device=value();
        else if(a=="--joystick-profile")o.input.profile=value();
        else if(a=="--friction")o.friction=std::stod(value());
        else if(a=="--velocity-events") {
            std::istringstream list(value());std::string entry;
            while(std::getline(list,entry,',')) {
                std::replace(entry.begin(),entry.end(),':',' ');
                std::istringstream fields(entry);Options::VelocityEvent event{};std::string extra;
                require(bool(fields>>event.time>>event.value[0]>>event.value[1]>>event.value[2])&&!(fields>>extra),
                    "Velocity events: time:vx:vy:yaw,time:vx:vy:yaw");
                require(std::isfinite(event.time)&&event.time>=0,"Invalid velocity event time");
                for(double v:event.value)require(std::isfinite(v),"Non-finite velocity event");
                o.velocity_events.push_back(event);
            }
        }
        else if(a=="--scene")o.scene=value();
        else if(a=="--terrain") {
            const auto terrain=value();
            require(terrain=="flat"||terrain=="course","Terrain must be flat or course");
            o.scene=fs::path(PROJECT_ROOT)/("src/d2_sim/models/scene_"+terrain+".xml");
        }
        else if(a=="--policy-bundle")o.bundle=value();
        else if(a=="--motor-config")o.motor=value();
        else if(a=="--output")o.output=value();
        else if(a=="--delay-steps")o.delay_steps=std::stoi(value());
        else if(a=="--cycles")o.cycles=std::stoi(value());
        else if(a=="--duration")o.duration=std::stod(value());
        else if(a=="--events"){
            std::istringstream in(value());std::string token;
            while(std::getline(in,token,',')){
                auto p=token.find(':');
                require(p!=std::string::npos&&p+2==token.size(),"Events: seconds:key,seconds:key");
                require(std::string("019pPwWsSaAdDqQeEnN ").find(token.back())!=std::string::npos,"Unsupported event key");
                o.events.emplace_back(std::stod(token.substr(0,p)),token.back());
            }
        }else if(a=="--help"||a=="-h"){
            std::cout<<"rl_sim_mujoco_d2 [--headless] [--check-model] [--scene XML] [--config YAML] [--velocity-mode linear|ruckig]\n"
              <<"  [--policy-bundle DIR] [--motor-config YAML] [--duration SECONDS] [--output CSV]\n"
              <<"  [--auto-cycle --cycles 3] [--events 1.1:0,5:1,70:9] [--delay-steps 0..4]\n"
              <<"  [--input keyboard|joystick] [--joystick-profile xbox|literadio4] [--joystick-device PATH] [--friction 0.6]\n"
              <<"  [--velocity-events 7:2:0:0,10:0:0:0] (synthetic sticks, same input processor)\n"
              <<"  [--terrain flat|course] (or --scene XML; last scene option wins)\n"
              <<"  [--lie-mode adaptive_ruckig|legacy] (startup-only comparison)\n"
              <<"Terminal: 0 stand, 1 RL, 9 lie, P damping; WASD/QE velocity, space zero.\n"
              <<"Window: mouse camera, space pause, Backspace reset, right arrow single-step.\n"
              <<"--initial-stand is diagnostic only. No hardware connections.\n";
            std::exit(0);
        }else throw std::runtime_error("Unknown argument: "+a);
    }
    o.input.validate(false,!o.events.empty()||!o.velocity_events.empty()||o.automatic);
    require(std::isfinite(o.friction)&&o.friction>0,"Invalid friction");
    std::stable_sort(o.velocity_events.begin(),o.velocity_events.end(),[](const auto& a,const auto& b){return a.time<b.time;});
    require(o.delay_steps>=0&&o.delay_steps<=4,"Delay must be 0..4 physics steps");
    require(o.cycles>0&&o.cycles<=100&&std::isfinite(o.duration)&&o.duration>=0,"Invalid duration/cycles");
    require(!(o.automatic&&!o.events.empty()),"Choose --auto-cycle or --events");
    for(auto event:o.events)require(std::isfinite(event.first)&&event.first>=0,"Invalid event time");
    std::stable_sort(o.events.begin(),o.events.end(),[](const auto& a,const auto& b){return a.first<b.first;});
    require(!o.headless||o.check||o.automatic||o.duration>0,"Headless requires --duration or --auto-cycle");
    return o;
}
struct Engine {
    Options o; Context c; Policy policy; TargetDelay delay; MotorModel motor;
    bool advancing=false;
    std::unique_ptr<d2::RL31500> controller;
    std::unique_ptr<d2::gamepad::Reader> joystick;
    std::deque<std::array<d2::Target,N>> command_delay;
    std::array<d2::Target,N> delayed_commands{};
    d2::ManualVelocity manual;
    size_t velocity_index=0;int64_t reader_stamp=0;
    long target_clips=0,gain_clips=0;
    std::array<double,3> command_limits{};
    long physics_steps=0;
    std::chrono::steady_clock::time_point started=std::chrono::steady_clock::now();
    d2_terminal::Display& display;
    std::string protection_reason;
    long speed_clips=0,torque_clips=0; Pose delayed_target{},torque_cap{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> model{nullptr,mj_deleteModel};
    std::unique_ptr<mjData,decltype(&mj_deleteData)> data{nullptr,mj_deleteData};
    std::array<int,N> qa{},va{},act{},jid{}; std::array<int,4> feet{};
    int base=0,baseq=0,basev=0,ground=0; size_t event_index=0;
    std::deque<char> keys;
    std::ofstream csv; double last_control=-1; int cycle=-1;
    static Engine* current;
    explicit Engine(Options opt,d2_terminal::Display& output):o(std::move(opt)),motor(o.motor),display(output) {
        c.log_sink=display.sink();policy.log_sink=c.log_sink;
        c.config=load_config(o.config);
        if(!o.velocity_mode.empty())c.config.velocity.mode=o.velocity_mode;
        if(!o.lie_mode.empty())c.config.lie.mode=o.lie_mode;
        c.config.velocity.validate();
        c.config.lie.validate();
        require(mj_version()==mjVERSION_HEADER,"MuJoCo header/runtime version mismatch");
        require(std::string(mj_versionString())=="3.3.7","Expected MuJoCo 3.3.7");
        require(std::string(OrtGetApiBase()->GetVersionString())=="1.22.0","Expected ONNX Runtime 1.22.0");
        if(c.config.policy_sha256.empty()&&!fs::exists(o.bundle/"policy.json")&&!fs::is_symlink(o.bundle/"policy.json"))
            throw std::runtime_error("Legacy shared motion config must select policy_sha256");
        policy.load(o.bundle,c.config.policy_sha256);require(policy.ready(),"D2 policy load failed: "+policy.unavailable);
        if(!policy.spec().recurrent())
            (void)d2::PolicyContract::load(fs::path(PROJECT_ROOT)/"src/d2_deploy/config/d2_policy_contract.yaml");
        command_limits=d2::COMMAND_VELOCITY_LIMITS;
        display.event("INFO",std::string("MuJoCo ")+mj_versionString()+"; ONNX Runtime "+OrtGetApiBase()->GetVersionString());
        char error[2048]{}; model.reset(mj_loadXML(o.scene.c_str(),nullptr,error,sizeof(error)));
        require(bool(model),std::string("Model load: ")+error);
        auto*m=model.get();
        if(policy.spec().recurrent()){
            require(std::abs(c.config.dt-.005)<1e-12,"v4 native physics requires 5 ms steps");
            require(std::abs(motor.armature-.012)<1e-12&&std::abs(motor.friction-.01)<1e-12,"v4 motor contract mismatch");
            display.event("INFO","v4 native dynamics: numerical velocity clipping OFF; external forces forbidden");
        }
        require(m->nq==19&&m->nv==18&&m->nu==12,"D2 requires free base + 12 hinge joints and 12 motors");
        base=mj_name2id(m,mjOBJ_BODY,"base"); int free=mj_name2id(m,mjOBJ_JOINT,"base_free");
        require(base>0&&free>=0&&m->jnt_type[free]==mjJNT_FREE,"Missing free base");
        baseq=m->jnt_qposadr[free]; basev=m->jnt_dofadr[free];
        ground=mj_name2id(m,mjOBJ_GEOM,"ground"); require(ground>=0,"Missing ground");
        for(int i=0;i<N;++i) {
            jid[i]=mj_name2id(m,mjOBJ_JOINT,names[i]);
            require(jid[i]>=0&&m->jnt_type[jid[i]]==mjJNT_HINGE,std::string("Missing hinge ")+names[i]);
            qa[i]=m->jnt_qposadr[jid[i]]; va[i]=m->jnt_dofadr[jid[i]];
            std::string motor=names[i]; motor.replace(motor.find("_joint"),6,"_motor");
            act[i]=mj_name2id(m,mjOBJ_ACTUATOR,motor.c_str());
            require(act[i]>=0&&m->actuator_trntype[act[i]]==mjTRN_JOINT&&m->actuator_trnid[2*act[i]]==jid[i],"Actuator mapping mismatch: "+motor);
            require(m->actuator_gear[6*act[i]]==1 && m->actuator_ctrllimited[act[i]] &&
                m->actuator_ctrlrange[2*act[i]]>=-36 && m->actuator_ctrlrange[2*act[i]+1]<=36 &&
                m->actuator_ctrlrange[2*act[i]]<=-c.config.torque_limit &&
                m->actuator_ctrlrange[2*act[i]+1]>=c.config.torque_limit,
                "Expected gear=1 and actuator range covering configured torque within +/-36 Nm: "+motor);
            for(double q:{c.config.rest[i],c.config.stand[i]})
                require(!m->jnt_limited[jid[i]] || (q>=m->jnt_range[2*jid[i]]&&q<=m->jnt_range[2*jid[i]+1]),std::string("Pose outside joint limits: ")+names[i]);
            display.event("INFO",std::string(names[i])+" qpos="+std::to_string(qa[i])+" dof="+std::to_string(va[i])+" actuator="+std::to_string(act[i]));
            m->dof_armature[va[i]]=this->motor.armature;m->dof_frictionloss[va[i]]=this->motor.friction;
            m->actuator_forcelimited[act[i]]=1;
            m->actuator_forcerange[2*act[i]]=-36;m->actuator_forcerange[2*act[i]+1]=36;
        }
        for(int i=0;i<4;++i) {
            std::string name=std::string(names[3*i]).substr(0,2)+"_foot_collision";
            feet[i]=mj_name2id(m,mjOBJ_GEOM,name.c_str()); require(feet[i]>=0,"Missing foot collision");
        }
        m->opt.timestep=c.config.dt;
        for(int g=0;g<m->ngeom;++g)m->geom_friction[3*g]=o.friction;
        require(m->opt.gravity[2]<0 && !(m->opt.disableflags & mjDSBL_CONTACT),"Gravity and contacts must be enabled");
        data.reset(mj_makeData(m)); require(bool(data),"mj_makeData failed");
        double mass=0;for(int b=1;b<m->nbody;++b)mass+=m->body_mass[b];
        require(std::abs(mass-16.1086)<1e-5,"D2 simulation requires training mass 16.1086 kg");
        display.event("INFO","total mass="+std::to_string(mass)+" kg; motor armature=.012, delay="+std::to_string(o.delay_steps)+" steps");
        display.event("INFO","Contact: cone="+std::string(m->opt.cone==mjCONE_ELLIPTIC?"elliptic":"pyramidal")+
                      ", impratio="+std::to_string(m->opt.impratio)+", noslip_iterations="+std::to_string(m->opt.noslip_iterations));
        delay.steps=o.delay_steps;
        const auto hardware=d2::Config::load(o.hardware_config,false,true,true);
        controller=std::make_unique<d2::RL31500>(hardware,c,policy);
        controller->input.joystick_enabled=o.input.enabled()||!o.velocity_events.empty();
        if(o.input.enabled()&&!o.check) {
            joystick=std::make_unique<d2::gamepad::Reader>(o.input.device_path(),c.config.velocity,o.input.profile);
            joystick->wait_ready([]{return interrupted!=0;});
            joystick->begin_control([]{return interrupted!=0;});
        }
        FSMManager::GetInstance().RegisterFactory(std::make_shared<PolicyFactory>(policy),c.log_sink);
        initialize();
        if(o.automatic) {
            const double rise=c.config.prepare_seconds+c.config.rise_seconds;
            const double period=rise+c.config.lie_total_seconds()+8;
            for(int i=0;i<o.cycles;++i) {
                o.events.emplace_back(1+i*period,'0');
                o.events.emplace_back(1+i*period+rise+5,'9');
            }
            o.duration=1+o.cycles*period;
        }
        if(!o.output.empty()) {
            if(o.output.has_parent_path()) fs::create_directories(o.output.parent_path());
            csv.open(o.output); require(bool(csv),"Cannot create CSV");
            csv<<"time,state,cycle,kp,kd,base_height,tilt_deg,base_speed,angular_speed,support_force,FL_contact,FR_contact,RL_contact,RR_contact,limit_violation,policy_requests,torque_limit_nm,cmd_vx,cmd_vy,cmd_wz,body_vx,body_vy,body_wz,inference_ms,inferences,speed_clips,torque_clips";
            for(int i=0;i<N;++i) for(const char* suffix:{"_q","_target","_dq","_tau","_delayed_target","_action","_torque_cap"}) csv<<','<<names[i]<<suffix;
            csv<<",requested_vx,requested_vy,requested_wz,protection_reason";
            for(int i=0;i<N;++i)for(const char* suffix:{"_sent_target","_sent_kp","_sent_kd"})csv<<','<<names[i]<<suffix;
            csv<<",base_x,base_y,base_yaw";
            for(const char* leg:{"FL","FR","RL","RR"})for(const char* suffix:{"_foot_x","_foot_y","_foot_z","_contact_slip"})csv<<','<<leg<<suffix;
            csv<<",input_source,input_stamp_ns,input_gate,stop_reason,velocity_phase_x,velocity_phase_y,velocity_phase_yaw,nonfoot_contacts,target_clips,gain_clips";
            csv<<",velocity_mode,cmd_ax,cmd_ay,cmd_aw,velocity_plan_us_x,velocity_plan_us_y,velocity_plan_us_yaw,velocity_fallback_x,velocity_fallback_y,velocity_fallback_yaw,velocity_fallback_count_x,velocity_fallback_count_y,velocity_fallback_count_yaw,velocity_clamps_x,velocity_clamps_y,velocity_clamps_yaw";
            csv<<",lie_phase,lie_requested_at,lie_began,lie_duration,lie_plan_us,lie_release_at";
            for(int i=0;i<N;++i)for(const char* suffix:{"_command_q","_command_dq","_command_ddq","_command_kp","_command_kd"})csv<<','<<names[i]<<suffix;
            csv<<'\n'<<std::setprecision(10);
        }
        current=this; mjcb_control=&Engine::control_callback;
    }
    ~Engine() { mjcb_control=nullptr; current=nullptr; }
    void observe() {
        for(int i=0;i<N;++i) c.q[i]=data->qpos[qa[i]];
        c.now=data->time;
    }
    void initialize() {
        auto*m=model.get(); auto*d=data.get();
        // Temporarily disable callbacks; qpos is written only here, at spawn/reset.
        auto cb=mjcb_control; mjcb_control=nullptr;
        mj_resetData(m,d);
        for(int i=0;i<N;++i) d->qpos[qa[i]]=o.initial_stand?c.config.stand[i]:c.config.rest[i];
        d->qpos[baseq+2]=0; d->qpos[baseq+3]=1;
        mj_forward(m,d);
        double bottom=1e9;
        for(int g=0;g<m->ngeom;++g) {
            if(m->geom_bodyid[g]==0 || !(m->geom_contype[g]||m->geom_conaffinity[g])) continue;
            auto*s=m->geom_size+3*g; auto*r=d->geom_xmat+9*g; double extent=0;
            switch(m->geom_type[g]) {
                case mjGEOM_SPHERE: extent=s[0]; break;
                case mjGEOM_BOX: for(int j=0;j<3;++j) extent+=std::abs(r[6+j])*s[j]; break;
                case mjGEOM_CYLINDER: extent=s[0]*std::hypot(r[6],r[7])+s[1]*std::abs(r[8]); break;
                case mjGEOM_CAPSULE: extent=s[0]+s[1]*std::abs(r[8]); break;
                default: throw std::runtime_error("Unsupported collision shape for spawn height");
            }
            bottom=std::min(bottom,d->geom_xpos[3*g+2]-extent);
        }
        require(bottom<1e8,"No collision shapes");
        d->qpos[baseq+2]=.002-bottom;
        mj_forward(m,d); observe(); reset(c,d->time);
        if(o.initial_stand){c.fsm.SetInitialState("Stand");c.fsm.Run();display.event("WARNING","DIAGNOSTIC initial Stand: does not validate rest-to-stand startup");}
        protection_reason.clear();controller->reset();
        velocity_index=0;manual={};reader_stamp=0;target_clips=gain_clips=0;
        std::array<d2::Target,N> initial{};
        for(int i=0;i<N;++i)initial[i]={c.q[i],0,c.kp,c.kd,0};
        command_delay.assign(o.delay_steps+1,initial);delayed_commands=initial;
        keys.clear(); last_control=-1; event_index=0; cycle=-1;
        policy.clear(d->time);delay.clear(c.q);delayed_target=c.q;torque_cap.fill(0);speed_clips=torque_clips=0;
        mjcb_control=cb;
        display.event("INFO","Spawn height="+std::to_string(d->qpos[baseq+2])+" m; damping settle >=1 s");
    }
    void key(char k) {
        if(k=='P'||k=='p'){keys.clear();keys.push_front('P');}
        else if(keys.empty()||keys.front()!='P')keys.push_back(k);
    }
    void input() { char k; while(::read(STDIN_FILENO,&k,1)==1) key(k); }
    void show(bool paused=false) {
        display.publish(c,policy,controller->ramp.requested,controller->ramp.applied,paused,controller->ramp.destination);
    }
    static void control_callback(const mjModel*,mjData* d) {
        // Diagnostics run forward dynamics on a copy; never advance live control there.
        if(current&&current->data.get()==d&&current->advancing)current->control();
    }
    void control() {
        auto*d=data.get(); observe();
        // Called by mj_step, paused forward, and UI single-step alike. No wall-clock timers.
        if(d->time+1e-9<last_control) {
            reset(c,d->time); keys.clear();controller->reset();manual={};velocity_index=0;
            std::array<d2::Target,N> initial{};
            for(int i=0;i<N;++i)initial[i]={c.q[i],0,c.kp,c.kd,0};
            command_delay.assign(o.delay_steps+1,initial);delayed_commands=initial;
            policy.clear(d->time);delay.clear(c.q);event_index=0;
            while(event_index<o.events.size()&&o.events[event_index].first<d->time) ++event_index;
        }
        if(std::abs(d->time-last_control)<1e-9)return;
        last_control=d->time;
        while(event_index<o.events.size()&&o.events[event_index].first<=d->time+1e-9) {
            char k=o.events[event_index++].second; key(k);
            if(o.automatic && k=='0') ++cycle;
        }
        const int64_t stamp=int64_t(std::llround(d->time*1e9))+1;
        if(joystick) {
            auto view=joystick->take(c.state());require(!view.error,view.error?view.error:"");
            if(view.key)key(view.key);
            if(view.sample.stamp!=reader_stamp) {
                reader_stamp=view.sample.stamp;manual={view.sample.velocity,stamp,view.sample.ready,view.sample.neutral};
            }
        } else if(!o.velocity_events.empty()) {
            while(velocity_index<o.velocity_events.size()&&o.velocity_events[velocity_index].time<=d->time+1e-9)
                manual.velocity=o.velocity_events[velocity_index++].value;
            manual.stamp=stamp;manual.ready=true;manual.neutral=manual.velocity==std::array<double,3>{};
        }
        char action=0;
        for(char k:keys)action=d2::gamepad::choose(action,k=='p'?'P':k);
        if(action)controller->key(action,stamp);
        for(char k:keys)if(!d2::gamepad::priority(k)&&k!='p'&&action!='P')controller->key(k,stamp);
        keys.clear();
        controller->input.update(c.state(),stamp,manual);
        const auto motion=base_kinematics(model.get(),d,base);
        d2::Snapshot snapshot;snapshot.imu_connected=true;snapshot.imu_stamp=snapshot.imu_receipt_ns=stamp;
        for(int i=0;i<4;++i)snapshot.quaternion[i]=d->qpos[baseq+3+i];
        for(int i=0;i<3;++i)snapshot.gyro[i]=motion.velocity[i];
        for(int i=0;i<N;++i)snapshot.joints[i]={c.q[i],d->qvel[va[i]],d->ctrl[act[i]],25,stamp,0,2};
        const auto previous=c.state();
        try {controller->update(snapshot,stamp);}
        catch(const std::exception& e){protection_reason=e.what();record();throw;}
        for(int i=0;i<N;++i) {
            const auto& t=controller->sent.joint[i];
            if(std::abs(t.q-c.target[i])>1e-9)++target_clips;
            if(t.kp+1e-9<c.kp||t.kd+1e-9<c.kd)++gain_clips;
        }
        if(previous!=c.state()&&(c.state()=="Passive"||c.state()=="Warmup"||
           ((c.state()=="ReturnStand"||c.state()=="GetDown")&&!c.continuous_transition))) {
            command_delay.assign(o.delay_steps+1,controller->sent.joint);delay.clear(c.q);
        }
        command_delay.push_back(controller->sent.joint);
        while(command_delay.size()>size_t(o.delay_steps+1))command_delay.pop_front();
        delayed_commands=command_delay.front();
        for(int i=0;i<N;++i) {
            const auto& t=delayed_commands[i];delayed_target[i]=t.q;
            const double tau=t.kp*(t.q-c.q[i])+t.kd*(t.dq-d->qvel[va[i]])+t.tau_ff;
            const double limit=std::min(c.config.torque_limit,motor.envelope(d->qvel[va[i]]));
            torque_cap[i]=limit;
            if(std::abs(tau)>limit+1e-9)++torque_clips;
            d->ctrl[act[i]]=std::clamp(tau,-limit,limit);
        }
    }
    void step() {
        if(policy.spec().recurrent()) {
            for(int i=0;i<model->nbody*6;++i)require(data->xfrc_applied[i]==0,"v4 native forbids external body wrench");
            for(int i=0;i<model->nv;++i)require(data->qfrc_applied[i]==0,"v4 native forbids extra joint force");
        }
        double before=data->time; advancing=true;
        mj_step(model.get(),data.get()); advancing=false;
        finish_step(before);
    }
    void finish_step(double before) {
        require(data->time>before,"MuJoCo reset simulation after numerical instability");
        for(int i=0;i<model->nq;++i) require(std::isfinite(data->qpos[i]),"Non-finite qpos");
        for(int i=0;i<model->nv;++i) require(std::isfinite(data->qvel[i]),"Non-finite qvel");
        // Same explicit speed guard as training's MuJoCo deployment runtime.
        for(int i=0;i<N;++i) if(!policy.spec().recurrent()&&std::abs(data->qvel[va[i]])>motor.speed_guard) {
            ++speed_clips;data->qvel[va[i]]=std::clamp(data->qvel[va[i]],-motor.speed_guard,motor.speed_guard);
        }
        record();
        ++physics_steps;
    }
    void record() {
        if(!csv) return;
        auto*m=model.get(); auto*d=data.get();
        std::array<int,4> contact{}; std::array<double,4> slip{}; double support=0,violation=0;int nonfoot_contacts=0;
        for(int j=0;j<d->ncon;++j) {
            auto&con=d->contact[j]; int other=-1;
            // Terrain is static world geometry too; count support on obstacles
            // as well as on the original ground plane.
            if(m->geom_bodyid[con.geom[0]]==0 && m->geom_bodyid[con.geom[1]]!=0) other=con.geom[1];
            else if(m->geom_bodyid[con.geom[1]]==0 && m->geom_bodyid[con.geom[0]]!=0) other=con.geom[0];
            if(other<0) continue;
            mjtNum f[6]; mj_contactForce(m,d,j,f); support+=std::max(0.,double(f[0]));
            if(f[0]>1.&&std::find(feet.begin(),feet.end(),other)==feet.end())++nonfoot_contacts;
            for(int k=0;k<4;++k) if(other==feet[k]&&f[0]>.1) {
                contact[k]=1;
                // Velocity of the robot material point at contact; a rolling sphere
                // can move its center without tangential contact slip.
                mjtNum jac[3*18]{}, velocity[3]{};
                mj_jac(m,d,jac,nullptr,con.pos,m->geom_bodyid[other]);
                mju_mulMatVec(velocity,jac,d->qvel,3,m->nv);
                const double along_normal=mju_dot3(velocity,con.frame);
                slip[k]=std::max(slip[k],std::sqrt(std::max(0.,double(mju_dot3(velocity,velocity))-along_normal*along_normal)));
            }
        }
        for(int i=0;i<N;++i) if(m->jnt_limited[jid[i]]) violation=std::max({violation,
            m->jnt_range[2*jid[i]]-d->qpos[qa[i]],d->qpos[qa[i]]-m->jnt_range[2*jid[i]+1]});
        const double tilt=std::acos(std::clamp(double(d->xmat[9*base+8]),-1.,1.))*180/std::acos(-1.);
        mjtNum velocity[6]; mj_objectVelocity(m,d,mjOBJ_BODY,base,velocity,0);
        auto norm=[](const mjtNum*p){return std::sqrt(p[0]*p[0]+p[1]*p[1]+p[2]*p[2]);};
        csv<<d->time<<','<<c.state()<<','<<cycle<<','<<c.kp<<','<<c.kd<<','<<d->qpos[baseq+2]<<','<<tilt
           <<','<<norm(velocity+3)<<','<<norm(velocity)<<','<<support;
        for(int v:contact) csv<<','<<v;
        const auto motion=base_kinematics(m,d,base);
        csv<<','<<violation<<','<<policy.requests<<','<<c.config.torque_limit;
        for(double v:c.velocity_command)csv<<','<<v;
        csv<<','<<motion.velocity[3]<<','<<motion.velocity[4]<<','<<motion.velocity[2]<<','<<policy.latency_ms
           <<','<<policy.inferences<<','<<speed_clips<<','<<torque_clips;
        for(int i=0;i<N;++i) csv<<','<<d->qpos[qa[i]]<<','<<c.target[i]<<','<<d->qvel[va[i]]<<','<<d->ctrl[act[i]]
                                  <<','<<delayed_target[i]<<','<<policy.action[i]<<','<<torque_cap[i];
        for(int i=0;i<3;++i)csv<<','<<controller->ramp.requested[i];
        csv<<','<<protection_reason;
        for(int i=0;i<N;++i)csv<<','<<(delayed_target[i])
            <<','<<delayed_commands[i].kp<<','<<delayed_commands[i].kd;
        csv<<','<<d->qpos[baseq]<<','<<d->qpos[baseq+1]<<','<<std::atan2(d->xmat[9*base+3],d->xmat[9*base]);
        for(int k=0;k<4;++k) {
            for(int axis=0;axis<3;++axis)csv<<','<<d->geom_xpos[3*feet[k]+axis];
            csv<<','<<slip[k];
        }
        const auto& input=controller->input;
        csv<<','<<input.source()<<','<<input.input_stamp<<','<<input.gate()<<','<<input.stop_reason;
        for(const auto& a:controller->ramp.axes)csv<<','<<d2::phase_name(a.phase);
        csv<<','<<nonfoot_contacts<<','<<target_clips<<','<<gain_clips;
        const auto& ramp=controller->ramp;csv<<','<<ramp.settings.mode;
        for(double a:ramp.command_acceleration)csv<<','<<a;
        for(const auto& p:ramp.trajectories)csv<<','<<p.calculation_us;
        for(const auto& p:ramp.trajectories)csv<<','<<p.fallback_reason;
        for(const auto& p:ramp.trajectories)csv<<','<<p.fallbacks;
        for(const auto& p:ramp.trajectories)csv<<','<<p.clamps;
        csv<<','<<c.lie.phase<<','<<c.lie.requested_at<<','<<c.lie.began<<','<<c.lie.duration<<','<<c.lie.planning_us<<','<<c.lie.release_at;
        for(int i=0;i<N;++i) {
            const auto& t=controller->sent.joint[i];
            csv<<','<<t.q<<','<<t.dq<<','<<c.target_acceleration[i]<<','<<t.kp<<','<<t.kd;
        }
        csv<<'\n';
        if(static_cast<long long>(std::llround(d->time/c.config.dt))%50==0) csv.flush();
    }
};
Engine* Engine::current=nullptr;
class D2Adapter : public mujoco::GlfwAdapter {
public:
    explicit D2Adapter(Engine& engine):engine_(engine) {
        // Hide collision primitives even in a scene that still gives them opaque colors.
        auto* model=engine_.model.get();
        int hidden=0;
        for(int g=0;g<model->ngeom;++g) {
            if(model->geom_group[g]!=3) continue;
            model->geom_rgba[4*g+3]=0;
            ++hidden;
        }
        engine_.display.event("INFO","Viewer: hiding "+std::to_string(hidden)+
            " collision geoms; physical contacts remain enabled.");
    }
    mujoco::Simulate* sim=nullptr;
    void PollEvents() override {
        const double before=engine_.data->time;
        engine_.advancing=true;
        GlfwAdapter::PollEvents();
        engine_.advancing=false;
        // Keep collision display disabled after UI checkboxes or group shortcuts.
        if(sim) sim->opt.geomgroup[3]=0;
        // The upstream UI handles paused single-step inside PollEvents.
        if(engine_.data->time>before+1e-9) {engine_.finish_step(before);if(engine_.csv)engine_.csv.flush();}
        // RenderLoop calls Sync itself: intercept reset before that Sync consumes it.
        // Both this function and the physics loop run under Simulate::mtx.
        if(sim && sim->pending_.reset) {
            engine_.initialize(); sim->pending_.reset=false; sim->scrub_index=0;
            sim->pending_.ui_update_simulation=true;
            sim->pending_.ui_update_joint=true; sim->pending_.ui_update_ctrl=true;
            sim->speed_changed=true;
        }
    }
private:
    Engine& engine_;
};
} // namespace

#ifndef D2_SIM_TESTING
int main(int argc,char**argv) {
    std::unique_ptr<d2_terminal::Display> output;
    try {
        std::cout << std::unitbuf;
        auto opt=options(argc,argv);
        output=std::make_unique<d2_terminal::Display>();
        Engine e(std::move(opt),*output);
        const bool terrain=mj_name2id(e.model.get(),mjOBJ_GEOM,"d2_terrain_platform")>=0;
        output->event("INFO","Scene: "+e.o.scene.string());
        if(terrain)output->event("INFO","Course: center flat 3x3 m; +X 5 cm stairs, +Y 7.9 degree ramp, -Y 1-5 cm rough blocks, -X stepping blocks. Terrain traversal is not policy-qualified.");
        std::signal(SIGINT,on_signal); std::signal(SIGTERM,on_signal);
        if(e.o.check) { output->event("INFO","D2 model/config check PASS"); return 0; }
        output->event("INFO","D2 pure simulation | 0: stand, 1: RL, 9: lie, P: damping; WASD/QE: command");
        output->event("INFO","Velocity order x/y/yaw (m/s, m/s, rad/s): req=keyboard request; applied=policy input, not measured speed.");
        std::ostringstream details;
        details<<"prepare="<<e.c.config.prepare_seconds<<" s, rise(S-curve)="<<e.c.config.rise_seconds
               <<" s, lie="<<e.c.config.lie_seconds<<"+"<<e.c.config.lie_hold_seconds<<"+"<<e.c.config.lie_release_seconds
               <<" s (descent/hold/unload); Kp="<<e.c.config.kp
               <<", Kd="<<e.c.config.kd<<", torque cap="<<e.c.config.torque_limit<<" Nm";
        output->event("INFO",details.str());
        Terminal terminal;
        auto finished=[&](){return interrupted || (e.o.duration>0 && e.data->time+1e-9>=e.o.duration);};
        if(e.o.headless) {
            while(!finished()) {
                e.input();e.step();e.show();
                if(e.joystick)std::this_thread::sleep_for(std::chrono::duration<double>(e.c.config.dt));
            }
        } else {
            mjvCamera cam; mjv_defaultCamera(&cam);
            cam.type=mjCAMERA_FREE; cam.distance=terrain?6.5:1.6; cam.azimuth=135; cam.elevation=terrain?-40:-25;
            cam.lookat[0]=0; cam.lookat[1]=terrain?.3:0; cam.lookat[2]=.2;
            mjvOption opt; mjv_defaultOption(&opt); opt.geomgroup[3]=0; // show URDF meshes, hide collision primitives
            mjvPerturb pert; mjv_defaultPerturb(&pert);
            auto adapter=std::make_unique<D2Adapter>(e); auto* adapter_ptr=adapter.get();
            auto sim=std::make_unique<mujoco::Simulate>(std::move(adapter),&cam,&opt,&pert,false);
            adapter_ptr->sim=sim.get(); sim->refresh_rate=30;
            std::exception_ptr failure;
            std::thread physics([&](){
                try {
                    sim->Load(e.model.get(),e.data.get(),e.o.scene.c_str());
                    {
                        std::unique_lock lock(sim->mtx);
                        // RenderLoop initializes options; set display groups after loading.
                        // Collision geometry stays active for physics while hidden in the viewer.
                        sim->opt.geomgroup[2]=1;
                        sim->opt.geomgroup[3]=0;
                        // Model loading auto-aligns the camera; restore a useful full-robot view.
                        cam.type=mjCAMERA_FREE; cam.distance=terrain?6.5:1.6; cam.azimuth=135; cam.elevation=terrain?-40:-25;
                        cam.lookat[0]=0; cam.lookat[1]=terrain?.3:0; cam.lookat[2]=.15;
                    }
                    auto next=std::chrono::steady_clock::now();
                    while(!sim->exitrequest.load()) {
                        {
                            std::unique_lock lock(sim->mtx);
                            if(finished()) break;
                            sim->Sync();
                            if(sim->droploadrequest.exchange(0)||sim->uiloadrequest.exchange(0))
                                output->event("WARNING","Use --scene at startup to change model. Reload ignored.");
                            e.input();
                            if(sim->speed_changed) next=std::chrono::steady_clock::now();
                            if(sim->run && std::chrono::steady_clock::now()>=next) {
                                const double speed=sim->percentRealTime[sim->real_time_index]/100.;
                                e.step(); sim->AddToHistory();
                                auto now=std::chrono::steady_clock::now();
                                if(sim->speed_changed || now-next>std::chrono::milliseconds(100)) next=now;
                                sim->speed_changed=false; sim->measured_slowdown=1/speed;
                                next+=std::chrono::duration_cast<std::chrono::steady_clock::duration>(std::chrono::duration<double>(e.c.config.dt/speed));
                            } else if(!sim->run) {
                                mj_forward(e.model.get(),e.data.get());
                                next=std::chrono::steady_clock::now()+std::chrono::milliseconds(5);
                            }
                            e.show(!sim->run);
                            sim->Sync();
                        }
                        std::this_thread::sleep_for(std::chrono::milliseconds(1));
                    }
                } catch(...) { failure=std::current_exception(); }
                sim->exitrequest.store(1);
            });
            try { sim->RenderLoop(); }
            catch(...) { sim->exitrequest.store(1); physics.join(); throw; }
            sim->exitrequest.store(1); physics.join();
            if(failure) std::rethrow_exception(failure);
        }
        const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-e.started).count();
        output->event("INFO","physics_steps="+std::to_string(e.physics_steps)+" wall_seconds="+std::to_string(wall)+
            " realtime_factor="+std::to_string(e.physics_steps*e.c.config.dt/std::max(wall,1e-9)));
        output->event("INFO","Exit at simulation t="+std::to_string(e.data->time)+"; resources released.");
        return 0;
    } catch(const std::exception&e) {
        if(output) output->event("ERROR",std::string("D2 simulation: ")+e.what());
        else std::cerr<<"D2 simulation: "<<e.what()<<'\n';
        return 1;
    }
}

#endif // D2_SIM_TESTING
