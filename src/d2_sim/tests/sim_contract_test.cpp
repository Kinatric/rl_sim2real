#define D2_SIM_TESTING
#include "../src/rl_sim_mujoco_d2.cpp"

int main(){try {
    d2_terminal::Display display;
    Options opts;opts.headless=true;
    Engine e(opts,display);
    const auto root=fs::path(PROJECT_ROOT);
    // Startup-only joystick configuration: omitted means the legacy linear
    // mapping; malformed vectors and out-of-range/nonfinite expo are rejected.
    {
        char temporary[]="/tmp/d2-expo-config.XXXXXX";
        const int fd=mkstemp(temporary);require(fd>=0,"Cannot create config fixture");close(fd);
        auto y=YAML::LoadFile(opts.config.string());
        try {
            y["velocity_control"].remove("joystick_expo");
            {std::ofstream out(temporary);out<<y;}
            require(load_config(temporary).velocity.joystick_expo==std::array<double,3>{},"Omitted expo must default to zero");
            for(const char* values:{"[0.5, 0.5]","[-0.1, 0, 0]","[0, 1.1, 0]","[0, 0, .nan]"}) {
                y["velocity_control"]["joystick_expo"]=YAML::Load(values);
                {std::ofstream out(temporary);out<<y;}
                bool rejected=false;try{load_config(temporary);}catch(const std::exception&){rejected=true;}
                require(rejected,"Malformed joystick expo configuration accepted");
            }
            y["velocity_control"]["joystick_expo"]=YAML::Load("[0.5, 0.5, 0.5]");
            {std::ofstream out(temporary);out<<y;}
            require(load_config(temporary).velocity.joystick_expo==std::array<double,3>{.5,.5,.5},"Configured expo lost");
        }catch(...){unlink(temporary);throw;}
        unlink(temporary);
    }
    char error[1024]{};
    std::unique_ptr<mjModel,decltype(&mj_deleteModel)> reference{
      mj_loadXML((root/"src/d2_sim/tests/fixtures/training_d2.xml").c_str(),nullptr,error,sizeof(error)),mj_deleteModel};
    require(bool(reference),error);
    require(e.model->nbody==reference->nbody,"Visual meshes changed body topology");
    for(int b=1;b<reference->nbody;++b){
        int actual=mj_name2id(e.model.get(),mjOBJ_BODY,mj_id2name(reference.get(),mjOBJ_BODY,b));
        require(actual>0,"Missing training body");
        require(std::abs(e.model->body_mass[actual]-reference->body_mass[b])<1e-12,"Body mass changed");
        for(int j=0;j<3;++j){
            require(std::abs(e.model->body_inertia[3*actual+j]-reference->body_inertia[3*b+j])<1e-12,"Body inertia changed");
            require(std::abs(e.model->body_ipos[3*actual+j]-reference->body_ipos[3*b+j])<1e-12,"Center of mass changed");
        }
    }
    for(int j=0;j<reference->njnt;++j){
        const char* name=mj_id2name(reference.get(),mjOBJ_JOINT,j);
        require(name!=nullptr,"Training joints must be named");
        int actual=mj_name2id(e.model.get(),mjOBJ_JOINT,name);
        require(actual>=0&&e.model->jnt_type[actual]==reference->jnt_type[j]&&
                e.model->jnt_limited[actual]==reference->jnt_limited[j],"Training joint changed");
        for(int k=0;k<2;++k)require(e.model->jnt_range[2*actual+k]==reference->jnt_range[2*j+k],"Joint range changed");
        for(int k=0;k<3;++k){
            require(e.model->jnt_pos[3*actual+k]==reference->jnt_pos[3*j+k],"Joint position changed");
            require(e.model->jnt_axis[3*actual+k]==reference->jnt_axis[3*j+k],"Joint axis changed");
        }
    }
    for(int g=0;g<reference->ngeom;++g){
        const char* name=mj_id2name(reference.get(),mjOBJ_GEOM,g);
        require(name!=nullptr,"Training collisions must be named");
        int actual=mj_name2id(e.model.get(),mjOBJ_GEOM,name);
        require(actual>=0&&e.model->geom_type[actual]==reference->geom_type[g]&&
                e.model->geom_contype[actual]==reference->geom_contype[g]&&
                e.model->geom_conaffinity[actual]==reference->geom_conaffinity[g],"Collision topology changed");
        for(int k=0;k<3;++k){
            require(e.model->geom_pos[3*actual+k]==reference->geom_pos[3*g+k],"Collision position changed");
            require(e.model->geom_size[3*actual+k]==reference->geom_size[3*g+k],"Collision size changed");
        }
        for(int k=0;k<4;++k)require(e.model->geom_quat[4*actual+k]==reference->geom_quat[4*g+k],"Collision orientation changed");
    }
    // Rotate the base relative to world: returned gyro must still use robot axes.
    auto*d=e.data.get();auto*m=e.model.get();
    d->qpos[e.baseq+3]=std::sqrt(.5);d->qpos[e.baseq+4]=0;d->qpos[e.baseq+5]=0;d->qpos[e.baseq+6]=std::sqrt(.5);
    // MuJoCo free-joint angular velocity is in the body frame.
    d->qvel[e.basev+3]=.4;d->qvel[e.basev+4]=-.7;d->qvel[e.basev+5]=1.2;
    mj_forward(m,d);
    auto motion=base_kinematics(m,d,e.base);
    for(int j=0;j<3;++j)require(std::abs(motion.velocity[j]-d->qvel[e.basev+3+j])<1e-10,"Angular velocity frame mismatch");
    require(std::abs(motion.gravity[0])<1e-12&&std::abs(motion.gravity[1])<1e-12&&std::abs(motion.gravity[2]+1)<1e-12,"Projected gravity mismatch");
    d->qpos[e.baseq+3]=std::sqrt(.5);d->qpos[e.baseq+4]=std::sqrt(.5);d->qpos[e.baseq+5]=0;d->qpos[e.baseq+6]=0;
    mj_forward(m,d);motion=base_kinematics(m,d,e.base);
    require(std::abs(motion.gravity[0])<1e-12&&std::abs(motion.gravity[1]+1)<1e-12&&std::abs(motion.gravity[2])<1e-12,"Roll projection mismatch");
    History history;
    for(int frame=0;frame<10;++frame){Observation obs{};for(int j=0;j<45;++j)obs[j]=100*frame+j;history.push(obs);}
    int offset=0,term=0;
    for(int dim:{3,3,3,12,12,12}){
        for(int f=0;f<10;++f)for(int j=0;j<dim;++j)require(history.values[offset+f*dim+j]==100*f+term+j,"History order mismatch");
        offset+=10*dim;term+=dim;
    }
    TargetDelay delay;Pose value{};delay.clear(value);
    for(int k=1;k<=6;++k){value.fill(k);auto out=delay.push(value);require(out[0]==std::max(0,k-4),"Delay does not equal four physics steps");}
    require(std::abs(e.motor.envelope(0)-36)<1e-12&&e.motor.envelope(60)==0,"Torque envelope endpoints");
    require(std::abs(e.motor.envelope(-40.840704)-20)<1e-12,"Torque envelope interpolation");
    require(e.policy.sha256==e.c.config.policy_sha256,"Active model identity mismatch");
    Policy wrong;wrong.load(root/"policy/d2_active",std::string(64,'0'));
    require(!wrong.ready(),"Wrong model hash accepted");
    e.initialize();
    e.c.fsm.SetInitialState("Stand");e.c.fsm.Run();e.key('1');
    const auto initial=e.policy.inferences;
    for(int i=0;i<80;++i)e.step();
    require(e.policy.inferences-initial==20,"Policy clock must be 50 Hz through warmup/blend");
    const auto count=e.policy.inferences;const auto values=e.policy.history.values;const auto time=e.data->time;
    for(int i=0;i<10;++i)mj_forward(e.model.get(),e.data.get());
    require(e.policy.inferences==count&&e.policy.history.values==values&&e.data->time==time,"Paused forward advanced policy");
    e.initialize();
    require(e.data->time==0&&e.c.state()=="Passive"&&e.keys.empty(),"Reset did not reset physics/FSM/input");
    for(float x:e.policy.history.values)require(x==0,"Reset kept policy history");
    for(double x:e.policy.action)require(x==0,"Reset kept policy action");
    for(const auto& target:e.delay.queue)require(target==e.c.q,"Reset kept target delay history");
    std::cout<<"SIM_CONTRACT_PASS"<<'\n';return 0;
}catch(const std::exception& ex){std::cerr<<ex.what()<<'\n';return 1;}}
