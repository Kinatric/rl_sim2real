#include "d2/rl31500.hpp"
#include "d2/select_exit.hpp"
#include "d2/stand_log.hpp"
#include "d2/rl31500_log.hpp"
#include <random>
#include <iostream>

namespace {
void check(bool ok,const std::string& why){if(!ok)throw std::runtime_error(why);}
template<class F> void rejects(F f){bool failed=false;try{f();}catch(const std::exception&){failed=true;}check(failed,"expected rejection");}
void support_gains() {
    d2::LieSupportSettings cfg;check(!cfg.adaptive(),"missing config must preserve entry_hold");
    cfg.mode="pose_adaptive";cfg.validate();
    auto bad=cfg;bad.kp_end=bad.kp_begin;rejects([&]{bad.validate();});
    bad=cfg;bad.kd_target[5]=NAN;rejects([&]{bad.validate();});
    bad=cfg;bad.gain_torque_rate=0;rejects([&]{bad.validate();});
    bad=cfg;bad.mode="staged";rejects([&]{bad.validate();});
    d2::LiePose start{},goal{},measured{},zero{},kp{},kd{};
    kp.fill(25);kd.fill(.5);
    for(size_t j=0;j<12;++j){start[j]=j%3==2?-1.5:0;goal[j]=j%3==2?-2.6:0;measured[j]=start[j]+(j%3==2?.08:0);}
    d2::LieSupport s;s.start(0,cfg,start,measured,goal,kp,kd,.15);
    s.update(0,cfg,start,zero,measured,zero,kp,kd,false,0,3);
    check(s.kp==kp&&s.kd==kd,"support first sample lost load-bearing error");
    auto q=start;for(size_t j=0;j<12;++j)q[j]+=.3*(goal[j]-start[j]);
    s.update(.005,cfg,q,zero,measured,zero,kp,kd,false,0,3);
    check(s.log.progress==0&&s.kp==kp&&s.kd==kd,"command alone advanced gains");
    auto prev_p=kp,prev_d=kd;auto v=zero;v.fill(.3);auto mv=zero;mv.fill(-.7);
    for(int i=2;i<220;++i) {
        // Simulate a bounded-output reduction, then ensure it cannot wind up.
        if(i==50){prev_p.fill(10);prev_d.fill(.25);}
        auto feedback=goal;for(double& a:feedback)a+=.3;
        s.update(i*.005,cfg,goal,v,feedback,mv,prev_p,prev_d,false,0,3);
        for(size_t j=0;j<12;++j) {
            const double dp=s.kp[j]-prev_p[j],dd=s.kd[j]-prev_d[j];
            check(std::abs(dp)<=.3+1e-9&&std::abs(dd)<=.06+1e-9,"support slew budget");
            check(std::abs((goal[j]-feedback[j])*dp)+std::abs((v[j]-mv[j])*dd)<=.25+1e-9,"gain-induced torque budget");
        }
        prev_p=s.kp;prev_d=s.kd;
    }
    check(s.entry_kp==kp&&s.entry_kd==kd,"immutable entry gains overwritten");
    const double progress=s.log.progress;
    s.update(1.1,cfg,start,zero,measured,zero,prev_p,prev_d,false,0,3);
    check(s.log.progress==progress,"feedback reversal reduced support progress");
    // Unloading latches actual bounded gains, not entry or desired gains.
    prev_p.fill(31);prev_d.fill(2.1);
    s.update(1.105,cfg,goal,zero,goal,zero,prev_p,prev_d,true,0,3);
    check(s.kp==prev_p&&s.kd==prev_d,"release first frame discontinuity");
    s.update(1.505,cfg,goal,zero,goal,zero,kp,kd,true,.5,3);
    check(std::abs(s.kp[0]-15.5)<1e-10&&std::abs(s.kd[0]-2.55)<1e-10,"release did not latch bounded gains");
    auto rollback=cfg;rollback.mode="entry_hold";
    s.start(1.6,rollback,start,measured,goal,kp,kd,.15);
    s.update(1.605,rollback,goal,zero,goal,zero,prev_p,prev_d,true,.5,3);
    check(s.kp[0]==12.5&&s.kd[0]==1.75,"entry_hold rollback changed original unloading");
    kp.fill(60);kd.fill(1.5);s.start(2,cfg,start,measured,goal,kp,kd,.15);
    check(!s.active&&std::string(s.log.reason)=="high_support","high support should be retained");
    kp.fill(25);kd.fill(.5);s.start(3,cfg,goal,goal,goal,kp,kd,.15);
    check(!s.active&&std::string(s.log.reason)=="near_goal","near-goal support increase");
    s.start(4,cfg,start,measured,goal,kp,kd,.15);measured[0]=NAN;
    rejects([&]{s.update(4.005,cfg,start,zero,measured,zero,kp,kd,false,0,3);});
    // Excluding hip abduction avoids mistaking lateral sway for descent.
    auto hip=start;for(int j=0;j<12;j+=3)hip[j]=.4;
    check(d2::LieSupport::project(hip,start,goal)==0,"hip sway advanced progress");
    std::cout<<"support progress, torque budget, saturation feedback and release PASS\n";
}
void trajectories() {
    d2::LieSettings settings;settings.mode="adaptive_ruckig";settings.validate();
    d2::LiePose kp,kd,zero{};kp.fill(25);kd.fill(.5);
    std::mt19937 random(3576);std::uniform_real_distribution<double> unit(0,1);
    double longest=0,shortest=100,planning_max_us=0;
    for(int sample=0;sample<100;++sample) {
        d2::LiePose start{};
        for(int leg=0;leg<4;++leg){start[3*leg]=(leg%2?-1:1)*.3*unit(random);start[3*leg+1]=.65+.5*unit(random);start[3*leg+2]=-2.5+1.3*unit(random);}
        d2::LieTrajectory t;t.request(0);t.start(.1,settings,start,zero,kp,kd,d2::MODEL_LOWER,d2::MODEL_UPPER);
        longest=std::max(longest,t.duration);shortest=std::min(shortest,t.duration);
        planning_max_us=std::max(planning_max_us,t.planning_us);
        d2::LiePose previous_a{};
        for(double time=0;time<t.duration+.01;time+=.005) {
            t.advance(.1+time,settings,t.q,zero);
            for(size_t j=0;j<12;++j) {
                check(t.q[j]>=d2::MODEL_LOWER[j]-1e-9&&t.q[j]<=d2::MODEL_UPPER[j]+1e-9,"position bound");
                check(std::abs(t.v[j])<=settings.velocity[j]+1e-8,"velocity bound");
                check(std::abs(t.a[j])<=settings.acceleration[j]+1e-8,"acceleration bound");
                check(std::abs(t.a[j]-previous_a[j])<=settings.jerk[j]*.005+1e-7,"jerk bound");
                if(time==0)check(std::abs(t.q[j]-start[j])<1e-12&&t.v[j]==0,"first sample continuous");
            }
            previous_a=t.a;
        }
        const auto end=.1+t.duration;
        for(int i=0;i<=205;++i)t.advance(end+i*.005,settings,settings.pose,zero);
        check(t.completed&&t.release_at>=end+.195,"verified settling and release");
    }
    check(longest-shortest>.3,"duration must adapt to start pose");
    std::cout<<"100 trajectories: duration="<<shortest<<".."<<longest<<" s, planning_max_us="<<planning_max_us<<'\n';
    auto moving_start=settings.pose;moving_start[2]=moving_start[5]=moving_start[8]=moving_start[11]=-1.5;
    auto incoming=zero;incoming[2]=-.2;
    d2::LieTrajectory moving_path;moving_path.start(0,settings,moving_start,incoming,kp,kd,d2::MODEL_LOWER,d2::MODEL_UPPER);
    moving_path.advance(0,settings,moving_start,incoming);
    check(moving_path.q==moving_start&&moving_path.v==incoming,"nonzero commanded entry velocity lost");
    d2::LieTrajectory bad;d2::LiePose start=settings.pose;start[0]=NAN;
    rejects([&]{bad.start(0,settings,start,zero,kp,kd,d2::MODEL_LOWER,d2::MODEL_UPPER);});
    start=settings.pose;start[2]=-3;
    rejects([&]{bad.start(0,settings,start,zero,kp,kd,d2::MODEL_LOWER,d2::MODEL_UPPER);});
    d2::LieTrajectory gate;gate.request(0);
    auto moving=zero;moving[3]=.6;
    check(!gate.ready(.1,settings,moving,true,true,0,0),"measured speed gate");
    check(!gate.ready(.2,settings,zero,true,true,.3,0),"gyro gate");
    check(!gate.ready(.3,settings,zero,true,true,0,.3),"tilt gate");
    check(!gate.ready(.4,settings,zero,false,true,0,0),"command braking gate");
    check(!gate.ready(.5,settings,zero,true,true,0,0),"start stability window");
    check(gate.ready(.6,settings,zero,true,true,0,0),"100ms stable gate");
    gate.request(.7);check(gate.requested_at==0,"repeat request restarted clock");
    rejects([&]{gate.ready(3,settings,moving,true,true,0,0);});
    d2::LieTrajectory braking;braking.request(0);
    rejects([&]{braking.ready(12,settings,moving,false,true,0,0);});
    d2::LieTrajectory stuck;stuck.start(0,settings,settings.pose,zero,kp,kd,d2::MODEL_LOWER,d2::MODEL_UPPER);
    auto wrong=settings.pose;wrong[0]+=.3;
    rejects([&]{stuck.advance(stuck.duration+2,settings,wrong,zero);});
    d2::LieTrajectory release;release.start(0,settings,settings.pose,zero,kp,kd,d2::MODEL_LOWER,d2::MODEL_UPPER);
    release.advance(release.duration,settings,settings.pose,zero);
    release.advance(release.duration+settings.settle_seconds,settings,settings.pose,zero);
    for(int exponent=6;exponent<=16;++exponent) {
        const double gain=release.advance(release.release_at+settings.release_seconds*(1-std::pow(10.,-exponent)),settings,settings.pose,zero);
        check(gain>=0&&gain<=1,"rounding generated negative unloading gains");
    }
}
void controller(const char* hardware,const char* motion) {
    auto cfg=d2::Config::load(hardware,false,true,true);
    auto settings=d2_sim::load_config(motion);check(settings.lie.adaptive(),"selected adaptive config");
    for(const std::string mode:{"entry_hold","pose_adaptive"})
    for(const std::string initial:{"RL","Stand"})for(const std::string select_phase:{"descending","settling","unloading"}) {
        settings.lie.support_gains.mode=mode;
        d2_sim::Context c;c.config=settings;c.log_sink=[](const char*,const std::string&){};
        d2_sim::Policy p;p.external_ready=true;p.sample_hook=[&](double,bool){p.target=d2_sim::policy_reference;};
        FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::PolicyFactory>(p),c.log_sink);
        c.q=initial=="RL"?d2_sim::policy_reference:settings.stand;
        d2_sim::reset(c,0);c.fsm.SetInitialState(initial);
        d2::RL31500 control(cfg,c,p);d2::Snapshot s;s.quaternion={1,0,0,0};s.imu_connected=true;
        auto step=[&](double t,char key=0) {
            c.now=t;const int64_t ns=1+int64_t(std::llround(t*1e9));s.imu_stamp=s.imu_receipt_ns=ns;
            for(size_t i=0;i<12;++i)s.joints[i]={c.q[i],0,0,25,ns,0,2};
            if(key)control.key(key,ns);
            control.update(s,ns);
        };
        step(0);step(.005,'9');const auto before=control.sent;
        for(int n=2;n<=21;++n)step(n*.005,n%2?'9':'0');
        check(c.state()=="GetDown"&&std::abs(c.began-.105)<1e-9,"direct adaptive entry within 150ms");
        for(size_t i=0;i<12;++i) {
            check(control.sent.joint[i].q==before.joint[i].q,"bounded position entry");
            check(control.sent.joint[i].dq==before.joint[i].dq,"velocity entry");
            check(control.sent.joint[i].kp==before.joint[i].kp&&control.sent.joint[i].kd==before.joint[i].kd,"individual gains entry");
        }
        const auto began=c.lie.began;const auto duration=c.lie.duration;
        // Select at every active phase adopts the same path and completion gate.
        int pipe[2];check(pipe2(pipe,O_NONBLOCK|O_CLOEXEC)==0,"Select pipe");
        setenv("D2_SELECT_STOP_FD",std::to_string(pipe[0]).c_str(),1);
        d2::SelectExit exit;bool selected=false;
        for(int n=22;n<1600&&c.state()!="Passive";++n) {
            c.q=c.target;step(n*.005,n==100?'1':n==150?'9':0);
            if(c.lie.release_at<0&&(mode=="entry_hold"||initial=="Stand"))for(size_t j=0;j<12;++j)
                check(control.sent.joint[j].kp==before.joint[j].kp&&control.sent.joint[j].kd==before.joint[j].kd,"descent changed entry gains");
            if(!selected&&c.lie.phase==select_phase) {
                const auto release=c.lie.release_at;
                check(write(pipe[1],"L",1)==1,"Select write");
                check(exit.begin(c,cfg.battery,1+int64_t(n*.005*1e9)),"Select adoption");selected=true;
                check(c.lie.release_at==release&&c.lie.began==began&&c.lie.duration==duration,"late Select restarted descent/unloading");
            }
        }
        check(c.state()=="Passive"&&c.lie.completed&&c.battery_lie.completed,"manual/Select completion");
        check(selected&&exit.advance(c,1+int64_t(c.now*1e9)),"Select completion report");
        close(pipe[1]);unsetenv("D2_SELECT_STOP_FD");
        // A fresh cycle clears completion; damping preempts without finishing.
        step(c.now+.005,'0');check(!c.battery_lie.completed,"new cycle has stale completion");
        step(c.now+.005,'9');step(c.now+.005,'P');
        check(c.state()=="Passive"&&!c.lie.locked()&&!c.lie.completed,"immediate damping");
        c.q=settings.stand;c.fsm.SetInitialState("Stand");step(c.now+.005);
        step(c.now+.005,'9');for(int n=0;n<21;++n)step(c.now+.005);
        check(c.state()=="GetDown","fault preemption fixture");
        c.now=c.lie.began+c.lie.duration+settings.lie.settle_timeout+.01;
        rejects([&]{d2_sim::tick(c);});
        c.key='P';d2_sim::tick(c);
        check(c.state()=="Passive"&&c.kp==0&&!c.lie.completed,"settling exception blocked fault damping");
        // The shared feedback guard remains ahead of all adaptive FSM output.
        c.fsm.SetInitialState("Stand");c.lie.request(c.now);c.now+=.005;
        const int64_t ns=1+int64_t(std::llround(c.now*1e9));
        s.imu_stamp=s.imu_receipt_ns=ns;
        for(auto& joint:s.joints)joint.stamp=ns;
        s.joints[0].q=NAN;
        rejects([&]{control.update(s,ns);});
        check(!c.lie.planned&&!c.lie.completed,"invalid feedback progressed trajectory");
    }
}
}
int main(int argc,char** argv){try{check(argc==3,"hardware and motion config required");support_gains();trajectories();controller(argv[1],argv[2]);std::cout<<"adaptive lie PASS\n";return 0;}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
