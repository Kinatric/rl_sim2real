// Native integration regression: exactly the Engine, controller, FSM, history
// and bounded_target used by the shipped pure simulator. No hardware is opened.
#define D2_SIM_TESTING
#ifdef D2_REGRESSION_ENGINE
#include D2_REGRESSION_ENGINE
#else
#include "../src/rl_sim_mujoco_d2.cpp"
#endif

struct Result {
    std::array<double,3> command{};
    std::string operation,error,final_state,mode;
    double command_budget=0,planning_us_max=0;
    unsigned long fallback_count=0;
    double friction=1,release=13,stop=-1,stop_confirmed=-1,command_zero=-1,policy_zero=-1,settled_seconds=0;
    double travel=0,tilt=0,min_height=1e9,violation=0,peak_torque=0,pre_tilt=0;
    int delay=0,nonfoot_steps=0,pre_nonfoot_steps=0;
    long speed_clips=0,torque_clips=0,target_clips=0,gain_clips=0;
    bool passed=false,command_pass=false,history_pass=true,transition_pass=true;
};

Result run_case(Engine& e,std::array<double,3> v,const std::string& operation,
                double friction,int lag,double release) {
    Result r;r.mode=e.c.config.velocity.mode;
    r.command_budget=r.mode=="ruckig"?e.c.config.velocity.stop_timeout_seconds:e.c.config.velocity.deceleration_seconds;
    r.command=v;r.operation=operation;r.friction=friction;r.delay=lag;r.release=release;
    e.o.delay_steps=lag;e.delay.steps=lag;e.o.friction=friction;
    for(int g=0;g<e.model->ngeom;++g)e.model->geom_friction[3*g]=friction;
    e.o.events={{1.1,'0'},{5.,'1'}};
    e.o.velocity_events={{7.,v}};
    std::array<double,3> after{};
    if(operation=="reverse")for(int i=0;i<3;++i)after[i]=-v[i];
    if(operation=="stand"||operation=="lie")e.o.events.emplace_back(release,operation=="stand"?'0':'9');
    else e.o.velocity_events.push_back({release,after});
    // Keep the stick held in A/B cases to check that it cannot restart motion.
    e.controller->input.joystick_enabled=true;e.initialize();
    const double end=release+(operation=="lie"?8.:operation=="stand"?4.5:operation=="reverse"?5.5:3.);
    double x0=0,y0=0,stable_since=-1,transition=-1,target_since=-1;
    bool released=false;long inferences=0;
    try {
        while(e.data->time+1e-9<end) {
            const double t=e.data->time;
            bool at_target=t>=7.;
            for(int i=0;i<3;++i)at_target&=std::abs(e.controller->ramp.applied[i]-v[i])<1e-9&&std::abs(e.controller->ramp.command_acceleration[i])<1e-9;
            if(!released){if(at_target){if(target_since<0)target_since=t;}else target_since=-1;}
            if(t+1e-9>=release&&!released) {
                released=true;x0=e.data->qpos[e.baseq];y0=e.data->qpos[e.baseq+1];
                require(e.c.state()=="RL","Not in RL at release/reversal request");
                for(int i=0;i<3;++i)require(std::abs(e.controller->ramp.applied[i]-v[i])<1e-9,"Pre-release command did not reach full range");
                r.settled_seconds=target_since<0?0:t-target_since;
                require(r.settled_seconds+1e-9>=1.,"Pre-release command must settle at target for at least 1 second");
            }
            const auto old_history=e.policy.history.values;
            inferences=e.policy.inferences;e.step();
            auto*d=e.data.get();auto*m=e.model.get();
            const double qx=d->qpos[e.baseq+4],qy=d->qpos[e.baseq+5];
            const double tilt=std::acos(std::clamp(1-2*(qx*qx+qy*qy),-1.,1.))*180/std::acos(-1.);
            int nonfoot=0;
            for(int j=0;j<d->ncon;++j) {
                const auto& contact=d->contact[j];int other=-1;
                if(m->geom_bodyid[contact.geom[0]]==0&&m->geom_bodyid[contact.geom[1]]!=0)other=contact.geom[1];
                else if(m->geom_bodyid[contact.geom[1]]==0&&m->geom_bodyid[contact.geom[0]]!=0)other=contact.geom[0];
                if(other>=0&&std::find(e.feet.begin(),e.feet.end(),other)==e.feet.end()) {
                    mjtNum force[6];mj_contactForce(m,d,j,force);if(force[0]>1.)++nonfoot;
                }
            }
            if(!released) {
                if(t>=7.){r.pre_tilt=std::max(r.pre_tilt,tilt);r.pre_nonfoot_steps+=nonfoot>0;}
                continue;
            }
            const auto& ramp=e.controller->ramp;
            for(const auto& path:ramp.trajectories)r.planning_us_max=std::max(r.planning_us_max,path.calculation_us);
            unsigned long fallback_count=0;for(const auto& path:ramp.trajectories)fallback_count+=path.fallbacks;
            r.fallback_count=std::max(r.fallback_count,fallback_count);
            if(r.command_zero<0&&ramp.zero())r.command_zero=std::max(0.,t-release);
            if(r.policy_zero<0&&e.policy.inferences>inferences&&
               e.policy.observation[6]==0&&e.policy.observation[7]==0&&e.policy.observation[8]==0)
                r.policy_zero=std::max(0.,t-release);
            // Latest frame enters history without wiping its nine predecessors.
            if(e.policy.inferences>inferences&&d2::policy_state(e.c.state())) {
                for(int axis=0;axis<3;++axis)r.history_pass&=std::abs(e.policy.history.values[60+27+axis]-e.policy.observation[6+axis])<1e-6;
                int offset=0;
                for(int width:{3,3,3,12,12,12}) {
                    for(int j=0;j<9*width;++j)r.history_pass&=e.policy.history.values[offset+j]==old_history[offset+j+width];
                    offset+=10*width;
                }
            }
            if(transition<0&&!d2::policy_state(e.c.state()))transition=t;
            if(operation=="stand"||operation=="lie") {
                const double hold=operation=="lie"&&e.c.config.lie.adaptive()?e.c.config.lie.stable_seconds:1.;
                if(transition>=0&&r.command_zero>=0)r.transition_pass&=transition-release-r.command_zero>=hold-1e-8;
                if(r.command_zero>=0)r.transition_pass&=ramp.zero();
            }
            r.travel=std::max(r.travel,std::hypot(d->qpos[e.baseq]-x0,d->qpos[e.baseq+1]-y0));
            r.tilt=std::max(r.tilt,tilt);
            // Deliberate GetDown/Passive body contact is part of lying down;
            // the same locomotion screening still applies through ReturnStand.
            const bool locomotion=e.c.state()!="GetDown"&&e.c.state()!="Passive";
            if(locomotion){r.nonfoot_steps+=nonfoot>0;r.min_height=std::min(r.min_height,double(d->qpos[e.baseq+2]));}
            for(int i=0;i<N;++i) {
                r.violation=std::max({r.violation,m->jnt_range[2*e.jid[i]]-d->qpos[e.qa[i]],d->qpos[e.qa[i]]-m->jnt_range[2*e.jid[i]+1]});
                r.peak_torque=std::max(r.peak_torque,std::abs(d->ctrl[e.act[i]]));
                require(std::abs(d->ctrl[e.act[i]])<=e.torque_cap[i]+1e-6,"Applied torque exceeded envelope");
            }
            const auto velocity=base_kinematics(m,d,e.base).velocity;
            const bool stopped=std::hypot(velocity[3],velocity[4])<.1&&std::abs(velocity[2])<.15;
            if(stopped){if(stable_since<0)stable_since=d->time;
                if(r.stop<0&&d->time-stable_since+1e-9>=.3){r.stop=std::max(0.,stable_since-release);r.stop_confirmed=d->time-release;}
            }else stable_since=-1;
        }
    }catch(const std::exception& error){r.error=error.what();}
    r.final_state=e.c.state();r.speed_clips=e.speed_clips;r.torque_clips=e.torque_clips;
    r.target_clips=e.target_clips;r.gain_clips=e.gain_clips;
    r.command_pass=r.command_zero>=0&&r.command_zero<=r.command_budget+e.c.config.dt+1e-8&&r.policy_zero>=0&&r.policy_zero<=r.command_zero+e.c.config.dt+.020+1e-8&&r.history_pass;
    if(operation=="stand")r.transition_pass&=r.final_state=="Stand";
    if(operation=="lie")r.transition_pass&=r.final_state=="Passive";
    if(operation=="reverse")for(int i=0;i<3;++i)r.transition_pass&=std::abs(e.controller->ramp.applied[i]+v[i])<1e-9;
    r.passed=r.error.empty()&&r.command_pass&&r.transition_pass&&r.tilt<=45&&r.min_height>=.18&&
        r.violation<=.05&&r.speed_clips==0&&r.nonfoot_steps==0&&r.pre_nonfoot_steps==0&&r.pre_tilt<=45&&
        (operation=="reverse"||(r.stop>=0&&r.stop+.3<=3.+1e-8));
    return r;
}

void write_result(std::ostream& f,const Result& r) {
    f<<"{\"command\":["<<r.command[0]<<','<<r.command[1]<<','<<r.command[2]<<"],\"operation\":"<<std::quoted(r.operation)
     <<",\"friction\":"<<r.friction<<",\"delay_steps\":"<<r.delay<<",\"release_s\":"<<r.release
     <<",\"passed\":"<<r.passed<<",\"command_pass\":"<<r.command_pass<<",\"history_pass\":"<<r.history_pass
     <<",\"transition_pass\":"<<r.transition_pass<<",\"command_zero_s\":"<<r.command_zero<<",\"policy_zero_s\":"<<r.policy_zero
     <<",\"stop_s\":"<<r.stop<<",\"stop_confirmed_s\":"<<r.stop_confirmed<<",\"settled_before_release_s\":"<<r.settled_seconds
     <<",\"travel_m\":"<<r.travel<<",\"tilt_deg\":"<<r.tilt<<",\"min_height_m\":"<<r.min_height
     <<",\"joint_violation_rad\":"<<r.violation<<",\"peak_torque_nm\":"<<r.peak_torque
     <<",\"nonfoot_contact_steps\":"<<r.nonfoot_steps<<",\"pre_nonfoot_contact_steps\":"<<r.pre_nonfoot_steps
     <<",\"pre_tilt_deg\":"<<r.pre_tilt<<",\"speed_clips\":"<<r.speed_clips<<",\"torque_clips\":"<<r.torque_clips
     <<",\"target_clips\":"<<r.target_clips<<",\"gain_clips\":"<<r.gain_clips
     <<",\"mode\":"<<std::quoted(r.mode)<<",\"command_budget_s\":"<<r.command_budget
     <<",\"planning_us_max\":"<<r.planning_us_max<<",\"fallback_count\":"<<r.fallback_count
     <<",\"final_state\":"<<std::quoted(r.final_state)<<",\"error\":"<<std::quoted(r.error)<<'}';
}
#ifndef D2_VELOCITY_REGRESSION_TESTING
int main(int argc,char** argv){try {
    require(argc>=2,"velocity_regression OUTPUT.json [--quick|--common] [--velocity-mode linear|ruckig] [--config YAML] [--release-time 13]");
    bool quick=false,common=false;Options o;o.headless=true;double release_time=13.;
    for(int i=2;i<argc;++i) {
        const std::string arg=argv[i];
        if(arg=="--quick")quick=true;
        else if(arg=="--common")common=true;
        else if(arg=="--velocity-mode"&&i+1<argc)o.velocity_mode=argv[++i];
        else if(arg=="--config"&&i+1<argc)o.config=argv[++i];
        else if(arg=="--release-time"&&i+1<argc)release_time=std::stod(argv[++i]);
        else throw std::runtime_error("Unknown velocity_regression option: "+arg);
    }
    require(std::isfinite(release_time)&&release_time>=8.,"Invalid release time");
    d2_terminal::Display display;Engine e(o,display);
    std::vector<std::array<double,3>> commands{{2,0,0},{-2,0,0},{0,1,0},{0,-1,0},{0,0,2},{0,0,-2},{1,.5,1},{-1,-.5,-1},{-1.5,0,0}};
    for(int signs=0;signs<8;++signs)commands.push_back({signs&1?2.:-2.,signs&2?1.:-1.,signs&4?2.:-2.});
    if(common)commands={{1,0,0},{-1,0,0},{0,.5,0},{0,-.5,0},{0,0,1},{0,0,-1},{.5,.25,.5},{-.5,-.25,-.5}};
    if(quick)commands={{2,0,0},{-2,0,0},{2,1,2}};
    const fs::path output=argv[1];
    if(output.has_parent_path())fs::create_directories(output.parent_path());
    std::ofstream f(output);require(bool(f),"Cannot open regression report");
    f<<std::boolalpha<<std::setprecision(12)<<"{\"model_sha256\":"<<std::quoted(e.policy.sha256)
     <<",\"velocity_mode\":"<<std::quoted(e.c.config.velocity.mode)<<",\"mujoco\":\"3.3.7\",\"shared_native_controller\":true,\"cases\":[\n";
    int count=0,passed=0,software=0;
    for(const auto& command:commands)for(const auto& operation:{"release","reverse","stand","lie"})
      for(double friction:quick?std::vector<double>{1.}:std::vector<double>{.6,1.})
      for(int delay:quick?std::vector<int>{4}:std::vector<int>{0,2,4})
      for(double phase:quick?std::vector<double>{0.}:(common?std::vector<double>{0.,.16}:std::vector<double>{0.,.16,.32})) {
        const auto r=run_case(e,command,operation,friction,delay,release_time+phase);
        if(count)f<<",\n";write_result(f,r);f.flush();++count;passed+=r.passed;software+=r.command_pass&&r.transition_pass;
        if(count%36==0)std::cout<<"REGRESSION_PROGRESS cases="<<count<<" passed="<<passed<<" command_and_transition="<<software<<std::endl;
      }
    f<<"\n],\"total\":"<<count<<",\"passed\":"<<passed<<",\"command_and_transition_passed\":"<<software
     <<",\"matrix_passed\":"<<(count==passed)<<",\"real_robot_full_range_accepted\":false}\n";
    std::cout<<"REGRESSION_RESULT cases="<<count<<" passed="<<passed<<" command_and_transition="<<software<<std::endl;
    return count==passed?0:1;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 2;}}
#endif
