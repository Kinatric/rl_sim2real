#include "d2/async_policy31500.hpp"
#include "d2/rl31500.hpp"
#include "d2/position_mapping.hpp"
#include <sstream>
using namespace d2;
void check(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
int main(int argc,char**argv){try{
    check(argc>=5,"bundle/config/motion/mapping required");
    auto cfg=Config::load(argv[2],false,true,true);auto motion=d2_sim::load_config(argv[3]);motion.lie.mode="legacy"; // Legacy timing/interrupt regression; adaptive has its own test.
verify_mapping(cfg,argv[4]);
    auto inference=load_policy(argv[1]);
    d2_sim::Pose q=d2_sim::policy_reference,dq{},a{};std::array<double,3> gyro{200,-200,2},gravity{0,0,-1},cmd{2,-1,2};
    dq.fill(200);a.fill(150);auto obs=d2_sim::make_observation(gyro,gravity,cmd,q,dq,a);
    check(obs[0]==25&&obs[1]==-25&&obs[21]==5&&obs[33]==100,"clip BEFORE scaling");
    check(d2_sim::action_target(a)[0]==.1+37.5,"no raw action [-1,1] clipping");
    d2_sim::History h;
    for(int frame=0;frame<12;++frame){obs.fill(frame);h.push(obs);}
    for(int offset:{0,30,60,90,210,330})check(h.values[offset]==2,"history oldest frame");
    for(size_t i=0;i<N;++i){
        const auto& m=cfg.joints[i];double angle=motion.stand[i];
        check(std::abs(m.joint_position(m.motor_position(angle))-angle)<1e-12,"mapping direction/offset roundtrip");
        bool aligned=false;
        for(int turn:{-1,0,1}){
            double raw=m.motor_position(angle)+turn*2*std::acos(-1.);
            try{StartupPosition p;p.initialize(m,raw,raw);
                check(std::abs(p.joint_position(m,raw)-angle)<1e-9,"startup +/-2pi q");
                check(std::abs(p.wire_position(m.motor_position(angle))-raw)<1e-9,"startup wire target");aligned=true;
            }catch(const std::runtime_error& e){if(std::string(e.what()).find("wire range")==std::string::npos)throw;}
        }check(aligned,"joint startup alignment");
        Sensor sensor{angle,-19,0,25,1,0,2};
        auto t=bounded_target(m,sensor,{100,0,60,1.5,0},36);
        check(t.q==m.soft_upper&&t.kp<60&&std::abs(t.kp/60-t.kd/1.5)<1e-12,"soft clamp and proportional gain limiting");
        check(std::abs(t.kp*(t.q-angle)+t.kd*19)<=36+1e-8,"torque envelope");
    }
    Snapshot s;s.imu_stamp=1;s.imu_receipt_ns=1;s.imu_connected=true;for(size_t i=0;i<N;++i)s.joints[i]={motion.stand[i],0,0,25,1,0,2};
    check(cfg.temperature_limit_c==120.0,"deployed D2 temperature threshold");
    for(size_t joint=0;joint<N;++joint) {
        for(double temperature:{50.0,119.9,120.0,120.1}) {
            auto hot=s;hot.joints[joint].temperature=temperature;
            const auto error=feedback_error(hot,cfg,1);
            check(error.empty()==(temperature<120.0),"temperature boundary for every joint");
            if(temperature>=120.0)
                check(error.find(cfg.joints[joint].name)!=std::string::npos &&
                      error.find("motor overtemperature")!=std::string::npos &&
                      error.find("120.000000 C")!=std::string::npos,"temperature diagnostic identifies joint and threshold");
            for(auto& sensor:hot.joints)sensor.mode=0;
            check(stopped_startup_error(hot,cfg.joints,1,cfg.temperature_limit_c,cfg.tilt_limit_rad).empty()==
                  (temperature<120.0),"temperature boundary before enabling");
        }
        for(double invalid:{std::numeric_limits<double>::quiet_NaN(),std::numeric_limits<double>::infinity()}) {
            auto bad_temperature=s;bad_temperature.joints[joint].temperature=invalid;
            check(!feedback_error(bad_temperature,cfg,1).empty(),"non-finite temperature rejected");
        }
    }
    auto motor_fault=s;motor_fault.joints[0].temperature=50;motor_fault.joints[0].flags=4;
    check(!feedback_error(motor_fault,cfg,1).empty(),"firmware fault stops even below software threshold");
    auto lower_limit=cfg;lower_limit.temperature_limit_c=50;
    auto fifty=s;fifty.joints[0].temperature=50;
    check(!feedback_error(fifty,lower_limit,1).empty(),"configured lower threshold remains effective");
    check(!health_fault(s,cfg.joints,1,36,50),"healthy snapshot");
    auto bad=s;bad.transport_ok=false;check(health_fault(bad,cfg.joints,1,36,50)==1,"CAN drop");
    bad=s;bad.imu_stamp=0;check(health_fault(bad,cfg.joints,1,36,50)==5,"IMU stale");
    bad=s;bad.joints[0].temperature=51;check(health_fault(bad,cfg.joints,1,36,50)==4,"overtemp");
    bad=s;bad.joints[0].dq=cfg.joints[0].max_velocity+.01;check(health_fault(bad,cfg.joints,1,36,50)==4,"speed guard");
    for(size_t joint=0;joint<N;++joint) {
        check(cfg.joints[joint].max_velocity==50,"deployed feedback speed threshold is 50 rad/s");
        for(double speed:{-50.01,-50.0,-21.264210,21.264210,50.0,50.01}) {
            auto measured=s;measured.joints[joint].dq=speed;
            const bool accepted=std::abs(speed)<=50;
            check(feedback_error(measured,cfg,1).empty()==accepted,"configured RL velocity boundary");
            check((health_fault(measured,cfg.joints,1,36,50)==0)==accepted,"shared velocity boundary");
        }
    }
    {
        d2_sim::Context context;context.config=motion;d2_sim::Policy policy;
        auto selected=cfg;for(auto& joint:selected.joints)joint.max_velocity=20;
        RL31500 supported_lower(selected,context,policy);
        for(double invalid:{0.0,-1.0,50.01,std::numeric_limits<double>::infinity(),std::numeric_limits<double>::quiet_NaN()}) {
            selected=cfg;selected.joints[2].max_velocity=invalid;bool rejected=false;
            try{RL31500 invalid_limit(selected,context,policy);}catch(const std::runtime_error&){rejected=true;}
            check(rejected,"invalid feedback speed threshold rejected");
        }
    }
    auto checks_on=cfg;checks_on.check_calf_feedback_limits=true;checks_on.check_body_tilt=true;
    auto checks_off=cfg;checks_off.check_calf_feedback_limits=false;checks_off.check_body_tilt=false;
    for(size_t calf:{2,5,8,11}) {
        bad=s;bad.joints[calf].q=-2.73594824046;
        check(feedback_error(bad,checks_on,1).empty(),"measured folded pose accepted with 0.02 calf tolerance even when checks are enabled");
        bad.joints[calf].q=cfg.joints[calf].hard_lower-cfg.joints[calf].feedback_tolerance-.005;
        check(!feedback_error(bad,checks_on,1).empty(),"enabled calf boundary rejects overrun");
        check(feedback_error(bad,checks_off,1).empty(),"disabled calf boundary does not stop");
        check(health_fault(bad,cfg.joints,1,36,50)==4,"legacy entries still check calf boundary");
        bad.joints[calf].temperature=cfg.temperature_limit_c;
        check(!feedback_error(bad,checks_off,1).empty(),"calf temperature check retained");
        bad.joints[calf].temperature=25;bad.joints[calf].dq=cfg.joints[calf].max_velocity+1;
        check(!feedback_error(bad,checks_off,1).empty(),"calf speed check retained");
        bad.joints[calf].dq=0;bad.joints[calf].q=std::numeric_limits<double>::quiet_NaN();
        check(!feedback_error(bad,checks_off,1).empty(),"non-finite calf feedback still stops");
    }
    for(size_t joint:{0,1,3,4,6,7,9,10}) {
        bad=s;bad.joints[joint].q=cfg.joints[joint].hard_upper+.1;
        check(!feedback_error(bad,checks_off,1).empty(),"hip/thigh boundaries retained");
    }
    for(bool enabled:{true,false}) {
        auto test_config=checks_off;test_config.check_body_tilt=enabled;
        d2_sim::Context c;c.config=motion;c.q=motion.stand;d2_sim::Policy p;
        FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::PolicyFactory>(p));
        d2_sim::reset(c,0);c.fsm.SetInitialState("Stand");
        RL31500 control(test_config,c,p);bad=s;
        bad.quaternion={std::sqrt(3.)/2,.5,0,0}; // 60 degree roll
        c.now=1;control.update(bad,1);c.now=1.105;bool stopped=false;
        try{control.update(bad,1);}catch(const std::runtime_error& e){stopped=std::string(e.what()).find("tilt")!=std::string::npos;}
        check(stopped==enabled,"tilt stop switch selects runtime behavior");
    }
    const double v=std::sqrt(.5);s.quaternion={v,v,0,0};auto g=body_gravity(s);check(std::abs(g[1]+1)<1e-12,"IMU body frame roll");
    {
        CommandRamp joy;joy.advance(0);
        joy.joystick({.4,-.4,.5},"Stand");check(joy.requested==std::array<double,3>{},"gamepad ignored outside RL");
        joy.joystick({.4,-.4,.5},"Warmup");check(joy.requested==std::array<double,3>{},"gamepad ignored during warmup");
        joy.joystick({4,-4,5},"RL");check(joy.requested==std::array<double,3>{2.,-1.,2.},"gamepad command clamp");
        joy.advance(.1);check(std::abs(joy.applied[0]-.1)<1e-12&&std::abs(joy.applied[2]-.2)<1e-12,"gamepad uses configured acceleration");
        joy.key('9',"RL");joy.joystick({.4,.4,.5},"RL");
        check(joy.requested==std::array<double,3>{}&&joy.destination=='9',"held stick overrides pending lie");
        joy.key('P',"RL");check(joy.requested==std::array<double,3>{}&&joy.applied==std::array<double,3>{}&&!joy.destination,"damping clears gamepad ramp");
        bool rejected=false;try{joy.joystick({NAN,0,0},"RL");}catch(...){rejected=true;}check(rejected,"nonfinite gamepad input");
        auto gamepad_config=cfg;gamepad_config.require_joystick=true;
        validate_stand_profile(gamepad_config,motion);
    }
    {
        CommandRamp keyboard;
        for(int i=0;i<30;++i){keyboard.key('w',"RL");keyboard.key('a',"RL");keyboard.key('q',"RL");}
        check(keyboard.requested==std::array<double,3>{2.,1.,2.},"keyboard positive training limits");
        for(int i=0;i<60;++i){keyboard.key('s',"RL");keyboard.key('d',"RL");keyboard.key('e',"RL");}
        check(keyboard.requested==std::array<double,3>{-2.,-1.,-2.},"keyboard negative training limits");
    }
    CommandRamp ramp;ramp.advance(0);
    for(int i=0;i<20;++i)ramp.key('s',"RL");
    for(int i=1;i<=800;++i)ramp.advance(i*.005);
    check(std::abs(ramp.applied[0]+2)<1e-10,"full backward with slew");
    ramp.key('0',"RL");ramp.key('9',"RL");char destination=0;
    for(int i=801;i<=1700;++i){char k=ramp.advance(i*.005);if(k)destination=k;}
    check(destination=='9'&&std::abs(ramp.applied[0])<1e-10,"decelerate + 1s and pending destination replacement");
    ramp.key('w',"RL");ramp.key('P',"RL");check(ramp.requested[0]==0&&ramp.destination==0,"P immediate");
    {
        check(motion.smooth_lie_down&&std::abs(motion.lie_total_seconds()-3.6)<1e-12,"selected smooth lie profile missing");
        d2_sim::Context c;c.config=motion;c.q=motion.stand;d2_sim::Policy p;
        p.external_ready=true;
        p.sample_hook=[&](double,bool){p.target=motion.stand;p.target[0]=100.;};
        FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::PolicyFactory>(p));
        d2_sim::reset(c,0);c.fsm.SetInitialState("RL");RL31500 control(cfg,c,p);
        s.quaternion={1,0,0,0};s.imu_stamp=1;s.imu_receipt_ns=1;
        for(size_t i=0;i<N;++i)s.joints[i]={motion.stand[i],0,0,25,1,0,2};
        auto update=[&](double t,char key=0){c.now=t;if(key)control.key(key);control.update(s,1);};
        update(0);update(.005,'9');check(c.state()=="RL","RL zero-command wait removed");
        const auto before=control.sent;
        update(.51);check(c.state()=="RL","pose hold must last one second");
        update(1.01);check(c.state()=="ReturnStand"&&c.kp==25&&c.kd==.5&&c.lie_after_return,"RL must return continuously before lying");
        for(size_t i=0;i<N;++i){
            const auto& a=before.joint[i];const auto& b=control.sent.joint[i];
            check(std::abs(a.q-b.q)<1e-12&&std::abs(a.kp-b.kp)<1e-12&&std::abs(a.kd-b.kd)<1e-12,
                  "RL lie entry lost bounded output continuity");
        }
        check(c.from[0]==cfg.joints[0].soft_upper,"return started from unbounded policy target");
        update(1.5,'9');check(c.began==1.01&&c.lie_after_return,"repeated 9 restarted return");
        update(1.6,'0');check(!c.lie_after_return&&c.state()=="ReturnStand","0 did not cancel pending lie");
        update(1.7,'9');check(c.lie_after_return,"9 did not restore pending lie");
        for(int n=341;n<=602;++n)update(n*.005);
        check(c.state()=="GetDown"&&!c.lie_after_return,"return did not continue to lie");
        update(3.26);check(std::abs(c.kp-60)<1e-10&&std::abs(c.kd-1.5)<1e-10,"motion gains not restored");
        update(6.31);const auto before_resume=control.sent;const auto kp=c.kp,kd=c.kd;
        update(6.315,'0');check(c.state()=="GetUp"&&c.kp==kp&&c.kd==kd,"unloading restart gain jump");
        // Commands remain bounded even if the measured pose has not followed.
        for(size_t i=0;i<N;++i){
            check(std::abs(c.from[i]-before_resume.joint[i].q)<1e-12,"restart did not preserve bounded target");
            check(control.sent.joint[i].q>=cfg.joints[i].soft_lower&&
                  control.sent.joint[i].q<=cfg.joints[i].soft_upper,"restart escaped target bounds");
        }
        update(6.32,'P');check(c.state()=="Passive"&&c.kp==0&&c.kd==3,"smooth motion delayed STOP");
        d2_sim::reset(c,0);check(!c.output_target_valid,"reset retained bounded output");
        control.reset();c.fsm.SetInitialState("RL");
        update(0);update(.005,'9');update(1.01);update(1.015,'P');
        check(c.state()=="Passive"&&!c.lie_after_return&&c.kp==0,"P did not cancel queued lie");
    }
    {
        // A result published after a pre-pop clock read is valid when consumed
        // with a clock read after acquisition. Future checks must remain strict.
        constexpr int64_t before_pop=1'000'000'000,after_pop=before_pop+2;
        auto verify=[&](int64_t observed,int64_t produced,int64_t duration,int64_t consumed,
                        bool expected,const std::string& diagnostic){
            d2_sim::Policy policy;policy.log_sink=[](const char*,const std::string&){};
            AsyncPolicy31500 worker(policy,inference);
            AsyncResult result;result.data.epoch=worker.session();result.data.sequence=1;
            result.data.observed_ns=observed;result.data.produced_ns=produced;result.data.inference_ns=duration;
            check(worker.accept(result,consumed)==expected,"result timestamp boundary acceptance");
            if(expected) {
                check(worker.failure.empty()&&!policy.fault,"valid result must not disable policy");
                check(worker.result_sequence()==1,"valid result must be applied");
            } else {
                check(policy.fault&&!policy.external_ready,"invalid timing still disables policy");
                check(worker.failure.find(diagnostic)!=std::string::npos,"distinct deadline diagnostic");
                check(worker.failure.find("inference_ns="+std::to_string(duration))!=std::string::npos,
                      "diagnostic reports rejected result duration");
                check(worker.failure.find("observation_age_ns="+std::to_string(consumed-observed))!=std::string::npos,
                      "diagnostic reports rejected observation age");
                check(worker.failure.find("produced_age_ns="+std::to_string(consumed-produced))!=std::string::npos,
                      "diagnostic reports future/result age");
            }
        };
        verify(before_pop-1'000'000,before_pop+1,1'000'001,after_pop,true,"");
        verify(before_pop-1'000'000,before_pop+1,1'000'001,before_pop,false,"future result timestamp");
        verify(before_pop-20'000'000,before_pop,20'000'000,before_pop,true,"");
        verify(before_pop-20'000'000,before_pop,20'000'001,before_pop,false,"20ms inference duration deadline");
        verify(before_pop-20'000'001,before_pop,1'000'000,before_pop,false,"20ms observation age deadline");
        verify(before_pop+1,before_pop,1'000'000,before_pop,false,"future observation timestamp");
    }
    for(std::string fault:{"","nan","slow_inference","stuck_inference","stale_epoch"}){
        d2_sim::Policy policy;d2_sim::Context c;c.config=motion;
        AsyncPolicy31500 worker(policy,inference,-1,fault);
        FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::PolicyFactory>(policy));
        c.q=motion.rest;d2_sim::reset(c,0);RL31500 control(cfg,c,policy);
        auto step=[&](double t,char k=0){s.quaternion={1,0,0,0};const auto now=policy_clock();s.imu_stamp=now;s.imu_receipt_ns=now;
            for(size_t i=0;i<N;++i)s.joints[i]={motion.stand[i],0,0,25,now,0,2};
            c.now=t;if(k)control.key(k);worker.observed_ns=now;control.update(s,now);};
        step(1,'0');step(2);step(4);check(c.state()=="Stand","stand before RL");
        const auto began=policy_clock();step(4.01,'1');
        while(policy_clock()-began<700'000'000){step(4.01+(policy_clock()-began)/1e9);std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        if(fault.empty()||fault=="stale_epoch"){
            if(fault.empty())check(c.state()=="RL"&&policy.warm_frames==10,"async warmup and blend");
            else check(worker.stale_results>=1&&(c.state()=="RL"||c.state()=="Passive"),"stale result must be discarded; lack of fresh action may also trip deadline");
            auto old_epoch=worker.session();const bool already_passive=c.state()=="Passive";
            step(4.8,'P');check(c.state()=="Passive"&&c.kp==0&&(already_passive||worker.session()!=old_epoch),"exit discards epoch");
            AsyncResult stale;stale.data.epoch=worker.session()-1;stale.data.sequence=999;
            check(!worker.accept(stale,policy_clock())&&worker.stale_results>=1,"old action discarded");
            for(auto x:policy.history.values)check(x==0,"history cleared");
        }else{
            check(c.state()=="Passive"&&!worker.failure.empty()&&!policy.external_ready,"async fault -> damping and disabled");
            for(double x:policy.action)check(x==0,"no stale action after fault");
        }
        auto began_exit=policy_clock();worker.shutdown();check(policy_clock()-began_exit<20'000'000,"hung worker cannot delay stop/exit");
        // A stuck worker owns its own ORT; don't share it with another thread.
        if(fault=="stuck_inference")inference=load_policy(argv[1]);
    }
    if(argc==6){
        std::ifstream file(argv[5],std::ios::binary);check(bool(file),"recording missing");
        int count=0;d2_sim::History history;
        while(file.peek()!=EOF){
            Snapshot snap;d2_sim::Pose position{},velocity{},previous{},raw{};
            std::array<double,3> command{};d2_sim::Observation expected{};
            std::array<float,450> expected_history{};std::array<float,12> expected_action{};
            auto read=[&](auto& value){file.read(reinterpret_cast<char*>(value.data()),sizeof(value));check(bool(file),"truncated contract record");};
            read(snap.quaternion);read(snap.gyro);read(command);read(position);read(velocity);read(previous);
            read(expected);read(expected_history);read(expected_action);read(raw);
            auto actual=d2_sim::make_observation(snap.gyro,body_gravity(snap),command,position,velocity,previous);
            for(int i=0;i<45;++i)check(std::abs(actual[i]-expected[i])<1e-5,"recorded 45D simulation/hardware observation mismatch");
            if(count==0)history.values=expected_history;else history.push(actual);
            for(int i=0;i<450;++i)check(std::abs(history.values[i]-expected_history[i])<1e-5,"recorded continuous 450D history mismatch");
            auto action=inference->infer(history.values);
            for(int i=0;i<12;++i)check(std::abs(action[i]-expected_action[i])<=1e-5+1e-4*std::abs(expected_action[i]),"recorded policy output mismatch");
            auto targets=d2_sim::action_target(action);std::array<Target,12> sent{};
            for(int i=0;i<12;++i){
                check(std::abs(targets[i]-raw[i])<1e-5,"recorded raw target mismatch");
                std::array<double,3> expected_sent{};read(expected_sent);
                Sensor measured{position[i],velocity[i],0,25,1,0,2};
                sent[i]=bounded_target(cfg.joints[i],measured,{raw[i],0,25,.5,0},36);
                check(std::abs(sent[i].q-expected_sent[0])<1e-8&&std::abs(sent[i].kp-expected_sent[1])<1e-8&&std::abs(sent[i].kd-expected_sent[2])<1e-8,"recorded limited target/gain mismatch");
            }
            for(int i=0;i<12;++i){
                std::array<double,5> expected_wire{};read(expected_wire);const auto motor=cfg.joints[i].to_motor(sent[i]);
                const std::array<double,5> wire{motor.position,motor.velocity,motor.kp,motor.kd,motor.torque};
                for(int j=0;j<5;++j)check(std::abs(wire[j]-expected_wire[j])<1e-8,"recorded 12 motor command mismatch");
            }
            ++count;
        }
        check(count>=100,"too few continuous recorded frames");std::cout<<"PASS "<<count<<" recorded 45/450 observations, policy outputs and twelve motor commands\n";
    }
    std::cout<<"PASS observations/history, 12 motor mappings, +/-2pi, limits, commands, async sessions, NaN, deadlines, hung inference, CAN/IMU/temp/speed faults\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
