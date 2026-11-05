// Dynamics acceptance using the production simulator and shared controller.
// Model perturbations exist only in this test process; no hardware is opened.
#define D2_SIM_TESTING
#include "../src/rl_sim_mujoco_d2.cpp"

struct LieCase {
    std::string name;
    std::array<double,3> velocity{};
    double request=10,friction=1,mass=1,stand_delta=0,roll=0;
    int delay=4;
    bool rl=true,repeat=false,legacy=false;
};
int main(int argc,char** argv) {try {
    require(argc>=2,"adaptive_lie_regression OUTPUT_DIRECTORY [MOTION_CONFIG]");
    const fs::path out=argv[1];fs::create_directories(out);
    std::vector<LieCase> cases;
    for(int lag:{0,4}) {
        LieCase idle;idle.name="idle-d"+std::to_string(lag);idle.delay=lag;cases.push_back(idle);
        idle.rl=false;idle.name="stand-d"+std::to_string(lag);cases.push_back(idle);
        for(double height:{-.2,.2}) {auto item=idle;item.stand_delta=height;
            item.name=(height<0?"high":"low")+std::string("-d")+std::to_string(lag);cases.push_back(item);}
        for(int axis=0;axis<3;++axis)for(int sign:{-1,1})for(int phase=0;phase<3;++phase) {
            LieCase item;item.velocity[axis]=sign*(axis==1?.3:axis==2?.6:.5);
            item.request+=phase*.08;item.delay=lag;
            item.name="axis"+std::to_string(axis)+"-s"+std::to_string(sign)+"-p"+std::to_string(phase)+"-d"+std::to_string(lag);
            cases.push_back(item);
        }
    }
    for(double mass:{.85,1.2})for(double friction:{.6,1.2}) {
        LieCase item;item.mass=mass;item.friction=friction;item.velocity={.5,.1,.2};
        item.name="mass"+std::to_string(mass)+"-mu"+std::to_string(friction);cases.push_back(item);
    }
    LieCase tilt;tilt.name="roll-3deg";tilt.roll=3*std::acos(-1.)/180;cases.push_back(tilt);
    LieCase repeat;repeat.name="repeat-cycle";repeat.repeat=true;cases.push_back(repeat);
    for(bool rl:{false,true}) {LieCase item;item.rl=rl;item.legacy=true;
        item.name=rl?"legacy-rl":"legacy-stand";cases.push_back(item);}
    d2_terminal::Display display;
    std::ofstream report(out/"summary.json");report<<std::setprecision(12)<<std::boolalpha<<"{\"cases\":[\n";
    int passed=0,qualified=0;
    for(size_t index=0;index<cases.size();++index) {
        const auto& item=cases[index];Options o;o.headless=true;o.output=out/(item.name+".csv");
        if(argc>2)o.config=argv[2];
        o.delay_steps=item.delay;o.friction=item.friction;
        o.lie_mode=item.legacy?"legacy":"adaptive_ruckig";
        o.events={{1.1,'0'}};if(item.rl)o.events.emplace_back(5.,'1');
        o.events.emplace_back(item.request,'9');
        if(!item.legacy) {o.events.emplace_back(item.request+.3,'9');o.events.emplace_back(item.request+.4,'0');o.events.emplace_back(item.request+.5,'1');}
        if(item.repeat){o.events.emplace_back(16.,'0');o.events.emplace_back(21.,'1');o.events.emplace_back(25.,'9');}
        o.velocity_events={{7.,item.velocity}};
        Engine e(o,display);
        if(item.stand_delta!=0)for(int leg=0;leg<4;++leg) {
            e.c.config.stand[3*leg+1]+=item.stand_delta/2;
            e.c.config.stand[3*leg+2]-=item.stand_delta;
        }
        if(item.mass!=1) {
            for(int b=1;b<e.model->nbody;++b){e.model->body_mass[b]*=item.mass;for(int j=0;j<3;++j)e.model->body_inertia[3*b+j]*=item.mass;}
            mj_setConst(e.model.get(),e.data.get());e.initialize();
        }
        double entry=-1,complete=-1,release=-1,violation=0,max_torque=0,max_tilt=0,height=0,upward=0,entry_height=0;
        double max_plan=0,duration=0,continuity=0,max_error=0;int completed_count=0;
        bool perturbed=false,returned=false,stable_idle=false;long clips_at_entry=0;std::string error;
        auto previous_a=Pose{};bool had_trajectory=false;
        try {
            const double end=item.repeat?32.:item.request+8;
            while(e.data->time+1e-9<end) {
                const double t=e.data->time;
                if(item.roll!=0&&!perturbed&&t>=item.request-.1) {
                    // One bounded orientation perturbation before B, then normal dynamics.
                    mjtNum rot[4]{std::cos(item.roll/2),std::sin(item.roll/2),0,0},q[4];
                    mju_mulQuat(q,e.data->qpos+e.baseq+3,rot);mju_copy4(e.data->qpos+e.baseq+3,q);
                    perturbed=true;
                }
                const auto before=e.controller->sent;const auto old_state=e.c.state();const bool was_complete=e.c.lie.completed;
                if(t+1e-9>=item.request&&height==0) {
                    height=e.data->qpos[e.baseq+2];stable_idle=item.velocity==std::array<double,3>{}&&item.roll==0;
                    for(int j=0;j<12;++j)stable_idle&=std::abs(e.data->qvel[e.va[j]])<=e.c.config.lie.stable_speed;
                }
                e.step();if(t+1e-9<item.request)continue;
                auto*d=e.data.get();auto*m=e.model.get();const auto& settings=e.c.config.lie;
                const double tilt=std::acos(std::clamp(1-2*(d->qpos[e.baseq+4]*d->qpos[e.baseq+4]+d->qpos[e.baseq+5]*d->qpos[e.baseq+5]),-1.,1.))*180/std::acos(-1.);
                returned|=e.c.state()=="ReturnStand";max_tilt=std::max(max_tilt,tilt);
                // Skip the second intentional get-up when measuring lie-down limits.
                const bool lie_window=!item.repeat||t<15.||t>=25.;
                for(int j=0;j<12;++j)if(lie_window) {
                    violation=std::max({violation,m->jnt_range[2*e.jid[j]]-d->qpos[e.qa[j]],d->qpos[e.qa[j]]-m->jnt_range[2*e.jid[j]+1]});
                    max_torque=std::max(max_torque,std::abs(d->ctrl[e.act[j]]));
                    require(std::abs(d->ctrl[e.act[j]])<=e.torque_cap[j]+1e-6,"torque envelope");
                }
                if(e.c.state()=="GetDown"&&old_state!="GetDown") {
                    if(entry<0){entry=t;entry_height=d->qpos[e.baseq+2];}
                    clips_at_entry=e.target_clips;
                    if(!item.legacy)for(int j=0;j<12;++j) {
                        const auto& a=before.joint[j];const auto& b=e.controller->sent.joint[j];
                        continuity=std::max({continuity,std::abs(a.q-b.q),std::abs(a.dq-b.dq),std::abs(a.kp-b.kp),std::abs(a.kd-b.kd)});
                    }
                    previous_a.fill(0);had_trajectory=true;
                }
                if(entry>=0&&lie_window)upward=std::max(upward,double(d->qpos[e.baseq+2])-entry_height);
                if(!item.legacy&&e.c.state()=="GetDown") {
                    max_plan=std::max(max_plan,e.c.lie.planning_us);duration=e.c.lie.duration;
                    for(int j=0;j<12;++j) {
                        const auto& command=e.controller->sent.joint[j];
                        require(command.q>=e.c.lie_lower[j]-1e-9&&command.q<=e.c.lie_upper[j]+1e-9,"target bounds");
                        require(std::abs(command.dq)<=settings.velocity[j]+1e-8,"target speed");
                        require(std::abs(e.c.target_acceleration[j])<=settings.acceleration[j]+1e-8,"target acceleration");
                        if(had_trajectory)require(std::abs(e.c.target_acceleration[j]-previous_a[j])<=settings.jerk[j]*.005+1e-7,"target jerk");
                        max_error=std::max(max_error,std::abs(e.c.q[j]-command.q));
                    }
                    previous_a=e.c.target_acceleration;require(e.target_clips==clips_at_entry,"descent target clipped");
                    if(e.c.lie.release_at>=0)release=e.c.lie.release_at;
                }
                if(!was_complete&&e.c.lie.completed)++completed_count;
                if(e.c.state()=="Passive"&&old_state=="GetDown")complete=t;
            }
            if(!item.legacy) {
                require(!returned,"B passed through ReturnStand");
                require(entry>=0&&complete>=0&&e.c.lie.completed,"did not complete verified lie");
                require(continuity<1e-9,"first command/gain discontinuity");
                require(!stable_idle||entry-item.request<=.15+1e-9,"stable B exceeded 150ms");
                require(complete-release>=e.c.config.lie.release_seconds-1e-8,"release ended early");
                require(violation<=.01,"actual joint violation exceeds 0.01rad");
                require(completed_count==(item.repeat?2:1),"repeat request/cycle completion count");
            }
        } catch(const std::exception& ex){error=ex.what();}
        if(!item.legacy){++qualified;passed+=error.empty();}
        if(index)report<<",\n";
        report<<"{\"name\":"<<std::quoted(item.name)<<",\"legacy\":"<<item.legacy<<",\"passed\":"<<error.empty()
            <<",\"error\":"<<std::quoted(error)<<",\"initial_height_m\":"<<height<<",\"entry_delay_s\":"<<(entry<0?-1:entry-item.request)
            <<",\"duration_s\":"<<duration<<",\"completed_s\":"<<complete<<",\"release_s\":"<<release
            <<",\"joint_violation_rad\":"<<violation<<",\"max_torque_nm\":"<<max_torque<<",\"tilt_deg\":"<<max_tilt
            <<",\"upward_m\":"<<upward<<",\"first_command_difference\":"<<continuity<<",\"max_plan_us\":"<<max_plan
            <<",\"max_tracking_error_rad\":"<<max_error<<",\"completions\":"<<completed_count<<",\"final_state\":"<<std::quoted(e.c.state())<<'}';report.flush();
        std::cout<<"LIE_CASE "<<item.name<<" entry="<<(entry<0?-1:entry-item.request)<<" violation="<<violation<<" error="<<error<<std::endl;
    }
    report<<"\n],\"passed\":"<<passed<<",\"qualified\":"<<qualified<<",\"real_robot_validated\":false}\n";
    return passed==qualified?0:1;
}catch(const std::exception& ex){std::cerr<<ex.what()<<'\n';return 2;}}
