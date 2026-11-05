#include "d2/velocity_inputs.hpp"
#include "d2/joystick.hpp"
#include <fstream>
#include <iostream>
#include <random>
using namespace d2;
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
VelocitySettings settings(){VelocitySettings s;s.mode="ruckig";return s;}
void full(CommandRamp& r,std::array<double,3> v) {
    r.joystick(v,"RL");for(int k=0;k<=600;++k)r.advance(k*.005);
    check(r.applied==v,"full range not reached");
}
unsigned long fallbacks(const CommandRamp& r){unsigned long n=0;for(auto& p:r.trajectories)n+=p.fallbacks;return n;}
void bounded(const CommandRamp& r) {
    for(int i=0;i<3;++i)check(std::isfinite(r.applied[i])&&std::isfinite(r.command_acceleration[i])&&
        std::abs(r.applied[i])<=COMMAND_VELOCITY_LIMITS[i],"nonfinite or out-of-range output");
}
int main(int argc,char** argv){try {
    for(int axis=0;axis<3;++axis)for(double value:{0.,-1.,double(NAN),double(INFINITY)}) {
        for(int kind=0;kind<4;++kind) {
            auto s=settings();(kind==0?s.acceleration:kind==1?s.deceleration:kind==2?s.acceleration_jerk:s.deceleration_jerk)[axis]=value;
            bool rejected=false;try{CommandRamp r(s);}catch(...){rejected=true;}check(rejected,"invalid rate accepted");
        }
    }
    {auto s=settings();s.mode="typo";bool rejected=false;try{CommandRamp r(s);}catch(...){rejected=true;}check(rejected,"invalid mode accepted");}
    for(int signs=0;signs<8;++signs)for(int phase=0;phase<4;++phase) {
        CommandRamp r(settings());std::array<double,3> v{signs&1?2.:-2.,signs&2?1.:-1.,signs&4?2.:-2.};full(r,v);
        const auto plans=r.trajectories[0].plans;
        for(int k=1;k<=10;++k){r.joystick(v,"RL");r.advance(3.+k*.005);}
        check(r.trajectories[0].plans==plans,"identical target replanned");
        const double start=3.1+phase*.005;r.joystick({},"RL");r.advance(start);
        double stopped=-1;
        for(int k=1;k<=101;++k){r.joystick({},"RL");r.advance(start+k*.005);bounded(r);if(r.zero()&&stopped<0)stopped=k*.005;}
        check(stopped>0&&stopped<=.5,"full stop exceeded deadline");
        check(fallbacks(r)==0,"normal stop used fallback");
    }
    {
        CommandRamp r(settings());full(r,{.1,.05,.1});r.joystick({},"RL");r.advance(3.005);
        for(int k=1;k<=20;++k)r.advance(3.005+k*.005);
        check(r.zero()&&fallbacks(r)==0,"low speed unnecessarily dragged to 500ms");
    }
    {
        CommandRamp r(settings());full(r,{2,1,2});r.joystick({2,1,0},"RL");r.advance(3.005);
        for(int k=1;k<=100;++k){r.advance(3.005+k*.005);check(r.applied[0]==2&&r.applied[1]==1,"partial release changed another axis");}
        check(r.applied[2]==0,"partial release not stopped");
    }
    {
        CommandRamp r(settings());full(r,{2,1,2});r.joystick({1.99,1,2},"RL");r.advance(3.005);
        for(int k=1;k<=100;++k){r.joystick({1.99*(1-k/100.),1,2},"RL");r.advance(3.005+k*.005);bounded(r);}
        check(r.applied[0]>0,"partial release consumed full-release budget");
        const double deadline=r.axes[0].deadline;
        for(int k=1;k<=101;++k){r.joystick({0,1,2},"RL");r.advance(3.505+k*.005);}
        check(r.applied[0]==0&&deadline<=4.005+1e-9,"full release missed its own deadline");
        check(r.trajectories[0].fallbacks==0,"ordinary continuous release used fallback");
    }
    for(double sign:{-1.,1.}) {
        CommandRamp r(settings());full(r,{2*sign,sign,2*sign});r.joystick({-2*sign,-sign,-2*sign},"RL");r.advance(3.005);
        std::array<double,3> zero_at{-1,-1,-1};
        for(int k=1;k<=650;++k) {
            const double t=3.005+k*.005;r.advance(t);bounded(r);
            for(int i=0;i<3;++i) {
                if(zero_at[i]<0&&r.applied[i]==0)zero_at[i]=t;
                if(r.applied[i]*sign<0)check(zero_at[i]>=0&&t-zero_at[i]>=.020-1e-9,"reverse missed zero hold");
            }
        }
        check(r.applied==r.requested&&fallbacks(r)==0,"ordinary reversal fallback or target mismatch");
    }
    {
        CommandRamp r(settings());r.requested={2,1,2};r.advance(0);
        std::array<double,3> previous{};
        for(int k=1;k<=450;++k) {
            r.advance(k*.005);
            for(int i=0;i<3;++i) {
                check(std::abs(r.command_acceleration[i])<=r.settings.acceleration[i]+1e-9,"startup acceleration limit");
                check(std::abs(r.command_acceleration[i]-previous[i])<=r.settings.acceleration_jerk[i]*.005+1e-8,"startup jerk limit");
            }
            previous=r.command_acceleration;
        }
        r.requested={1,.5,1};r.advance(2.25);
        check(r.command_acceleration==previous,"retarget reset acceleration");
        for(int k=1;k<=20;++k)r.advance(2.25+k*.005);
        previous=r.command_acceleration;const auto v=r.applied;
        r.requested={2,1,2};r.advance(2.35);
        check(r.applied==v&&r.command_acceleration==previous,"repush did not continue current state");
        for(int k=1;k<=500;++k)r.advance(2.35+k*.005);
        check(r.applied==r.requested&&fallbacks(r)==0,"ordinary repush failed");
    }
    // Release during positive acceleration, rapid target changes and saturation.
    for(int release=1;release<430;release+=7) {
        CommandRamp r(settings());r.joystick({2,1,2},"RL");
        for(int k=0;k<=release;++k)r.advance(k*.005);
        r.joystick({},"RL");r.advance(release*.005);
        for(int k=1;k<=100;++k){r.advance((release+k)*.005);bounded(r);}
        check(r.zero()&&fallbacks(r)==0,"release during acceleration failed");
    }
    for(char destination:{'0','9'}) {
        CommandRamp r(settings());full(r,{2,1,2});r.key(destination,"RL");r.advance(3.005);
        double zero_at=-1;bool transitioned=false;
        for(int k=1;k<=302;++k) {
            const double t=3.005+k*.005;r.joystick({2,1,2},"RL");r.key('w',"RL");char result=r.advance(t);
            if(r.zero()&&zero_at<0)zero_at=t;
            if(result){check(result==destination&&zero_at>=0&&t-zero_at>=1.-1e-9,"pose transition before zero hold");transitioned=true;break;}
        }
        check(transitioned,"pose transition missing");
        r.key('P',"RL");check(r.zero()&&r.command_acceleration==std::array<double,3>{},"emergency waited for smoothing");
    }
    {
        CommandRamp r(settings());VelocityInputs in(r);in.sync_state("RL",1);full(r,{2,0,0});
        in.key('N',"RL",3005000001LL);r.advance(3.005);
        for(int k=1;k<=102&&!r.zero();++k){auto now=3005000001LL+k*5000000LL;in.navigation.receive({{-2,0,0},now,true});in.update("RL",now);r.advance(3.005+k*.005);}
        in.update("RL",3510000001LL);in.update("RL",3515000001LL);
        check(r.zero()&&r.requested[0]==0,"source switch replayed backlog");
        in.navigation.receive({{-2,0,0},3520000001LL,true});in.update("RL",3520000001LL);r.advance(3.52);
        check(r.requested[0]==-2,"fresh navigation rejected");
        in.update("RL",3825000001LL);r.advance(3.825);
        check(r.destination=='0',"timeout did not lock stop");
        for(int k=1;k<=100;++k){auto now=3825000001LL+k*5000000LL;in.navigation.receive({{2,0,0},now,true});in.update("RL",now);r.advance(3.825+k*.005);}
        check(r.zero(),"timeout stop cancelled");
    }
    {
        auto s=settings();s.deceleration_jerk={.01,.01,.01};CommandRamp r(s);full(r,{2,1,2});
        r.joystick({},"RL");r.advance(3.005);check(fallbacks(r)==3,"infeasible stop did not fall back");
        for(int k=1;k<=100;++k)r.advance(3.005+k*.005);check(r.zero(),"fallback missed deadline");
    }
    {
        VelocityTrajectory p;p.plan(0,1,NAN,0,6,60,.5,true);
        check(p.linear&&std::string(p.fallback_reason)=="ruckig_error","planner error not handled");
        double v=1,a=0;p.sample(.5,v,a);check(v==0&&a==0,"planner error fallback did not stop");
    }
    {
        CommandRamp r(settings());std::mt19937 rng(31000);
        for(int k=0;k<30000;++k) {
            if(k%7==0)for(int i=0;i<3;++i)r.requested[i]=std::uniform_real_distribution<double>(-3,3)(rng);
            r.advance(k*.005);bounded(r);
        }
        r.joystick({},"RL");r.advance(150.);r.advance(150.505);check(r.zero(),"late control sample missed stop");
    }
    // Response v2: preserve v1 checks above and explicitly exercise the new
    // parameters. Physical keyboard/navigation inputs bypass joystick shaping.
    auto v2=settings();v2.acceleration={.5,.5,1};v2.acceleration_jerk={5,5,10};
    v2.deceleration={3,1.5,3};v2.deceleration_jerk={15,7.5,15};v2.stop_timeout_seconds=1.;v2.joystick_expo={.5,.5,.5};
    for(double invalid:{-.01,1.01,double(NAN),double(INFINITY)}) {
        auto s=v2;s.joystick_expo[1]=invalid;bool rejected=false;
        try{CommandRamp r(s);}catch(...){rejected=true;}check(rejected,"invalid expo accepted");
    }
    {
        gamepad::Mapping m(8,11,.05,v2.joystick_expo);m.ready=true;
        for(int raw=-32767;raw<=32767;++raw) {
            const double u=shape_joystick_axis(raw,.05,.5);
            check(std::abs(u)<=1&&std::abs(u+shape_joystick_axis(-raw,.05,.5))<1e-12,"expo symmetry or range");
            if(raw<32767)check(shape_joystick_axis(raw+1,.05,.5)-u>=0&&shape_joystick_axis(raw+1,.05,.5)-u<.0001,"expo continuity");
            check(shape_joystick_axis(raw,.05,0)==rescale_axis(raw,.05),"missing expo changed legacy mapping");
        }
        m.axes[1]=-16384;check(std::abs(m.velocity()[0]-.58)<.003,"half stick should be about .58 m/s");
        m.axes[1]=-1638;check(m.velocity()[0]==0&&m.velocity_neutral(),"expo deadzone not exact zero");
        m.axes[1]=-32768;m.axes[0]=-32768;m.axes[3]=-32768;
        check(m.velocity()==std::array<double,3>{2,1,2},"expo lost simultaneous full range");
        CommandRamp r(v2);r.key('w',"RL");check(r.requested[0]==.1,"expo changed physical keyboard velocity");
        r.joystick({1,.5,1},"RL");check(r.requested==std::array<double,3>{1,.5,1},"physical source mapped twice");
    }
    for(int signs=0;signs<8;++signs) {
        CommandRamp r(v2);const std::array<double,3> v{signs&1?2.:-2.,signs&2?1.:-1.,signs&4?2.:-2.};r.requested=v;
        double reached=-1;std::array<double,3> previous{};
        for(int k=0;k<=1100;++k) {
            r.advance(k*.005);bounded(r);
            for(int i=0;i<3;++i) {
                check(std::abs(r.command_acceleration[i])<=v2.acceleration[i]+1e-9,"v2 startup acceleration");
                check(std::abs(r.command_acceleration[i]-previous[i])<=v2.acceleration_jerk[i]*.005+1e-8,"v2 startup jerk");
            }
            previous=r.command_acceleration;if(r.applied==v&&reached<0)reached=k*.005;
        }
        check(reached>=4.09&&reached<=4.11,"v2 full forward startup not about 4.1 s");
        r.joystick({},"RL");r.advance(5.5);const double deadline=r.axes[0].deadline;double zero_at=-1;
        for(int k=1;k<=202;++k){r.joystick({},"RL");r.advance(5.5+k*.005);bounded(r);if(r.zero()&&zero_at<0)zero_at=k*.005;}
        check(zero_at>=.865&&zero_at<=.875&&deadline==6.5&&fallbacks(r)==0,"v2 steady stop or repeated-zero deadline");
    }
    for(int release=1;release<830;release+=13) {
        CommandRamp r(v2);r.requested={2,1,2};for(int k=0;k<=release;++k)r.advance(k*.005);
        r.requested={};r.advance(release*.005);
        for(int k=1;k<=201;++k){r.advance((release+k)*.005);bounded(r);}
        check(r.zero()&&fallbacks(r)==0,"v2 acceleration-phase release failed");
    }
    for(char action:{'0','9','r','p','s'}) {
        CommandRamp r(v2);r.requested={2,1,2};for(int k=0;k<=1100;++k)r.advance(k*.005);
        // A small reduction may last well beyond the old half-second budget.
        r.requested={1.8,.9,1.8};for(int k=1;k<=140;++k)r.advance(5.5+k*.005);
        r.requested={};r.advance(6.2);check(r.applied[0]>1.7&&r.axes[0].deadline==7.2,"partial release stole zero budget");
        if(action=='0'||action=='9')r.key(action,"RL");
        if(action=='r')r.requested={-2,-1,-2};
        double zero_at=-1;bool pose=false;
        for(int k=1;k<=1300;++k) {
            const double t=6.2+k*.005;
            if(action=='0'||action=='9'){r.joystick({2,1,2},"RL");r.key('w',"RL");}
            if(action=='p'&&k==20)r.requested={2,1,2};
            const char result=r.advance(t);bounded(r);
            if(r.zero()&&zero_at<0)zero_at=t;
            if(action=='r'&&r.applied[0]<0)check(zero_at>=0&&t-zero_at>=.02-1e-9,"v2 reverse zero hold");
            if(result){check(result==action&&t-zero_at>=1.-1e-9,"v2 A/B zero hold");pose=true;break;}
        }
        check(fallbacks(r)==0,"v2 ordinary operation used fallback");
        if(action=='p')check(r.applied==std::array<double,3>{2,1,2},"v2 repush failed");
        if(action=='r')check(r.applied==std::array<double,3>{-2,-1,-2},"v2 reverse target failed");
        if(action=='0'||action=='9')check(pose,"v2 pose request missing");
        r.key('P',"RL");check(r.zero(),"v2 emergency smoothing delay");
    }
    {CommandRamp r(v2);r.requested={.1,.05,.1};for(int k=0;k<=400;++k)r.advance(k*.005);
        r.requested={};r.advance(2.);r.advance(2.2);check(r.zero()&&fallbacks(r)==0,"v2 low speed dragged to full second");}
    if(argc==2) {
        std::ofstream f(argv[1]);f<<"mode,time,target,velocity,acceleration,phase,planning_us,fallback\n";
        for(auto mode:{"linear","ruckig","ruckig_v2"}) {
            auto s=std::string(mode)=="ruckig_v2"?v2:settings();if(std::string(mode)!="ruckig_v2")s.mode=mode;CommandRamp r(s);
            for(int k=0;k<=3400;++k) {
                const double t=k*.005;r.requested[0]=t<.2?0:t<5.5?2:t<7?0:t<9?.1:t<10?0:t<13?1:-1;
                r.advance(t);const auto& p=r.trajectories[0];
                f<<mode<<','<<t<<','<<r.requested[0]<<','<<r.applied[0]<<','<<r.command_acceleration[0]<<','<<phase_name(r.axes[0].phase)<<','<<p.calculation_us<<','<<p.fallback_reason<<'\n';
            }
        }
    }
    std::cout<<"PASS Ruckig independent axes, range, deadlines, reversal, retargeting, locked stops, navigation, fallback and finite randomized output\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
