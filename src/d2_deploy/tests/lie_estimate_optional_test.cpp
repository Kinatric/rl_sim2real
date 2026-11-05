#include "d2/rl31500.hpp"
#include <fstream>
#include <sstream>
#include <iostream>

namespace {
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
template<class F> void rejects(F f){bool failed=false;try{f();}catch(const std::exception&){failed=true;}check(failed,"expected protection");}
struct Row {double t,gyro,tilt,height,vz,sigma,confidence;d2::LiePose q{},dq{};};
void estimate(d2::LieTrajectory& t,const Row&r,bool confident=false){
    t.estimate.valid=true;t.estimate.confident=confident;
    t.estimate.height=r.height;t.estimate.velocity=r.vz;t.estimate.sigma=r.sigma;
    t.estimate.clearance.fill(r.height);t.estimate.closing.fill(std::max(0.,-r.vz));
}
}
int main(int argc,char**argv){try{
    check(argc==3,"motion config and real telemetry required");
    auto settings=d2_sim::load_config(argv[1]).lie;
    check(settings.simple(),"test the installed simple descent profile");
    std::ifstream input(argv[2]);check(bool(input),"missing telemetry");
    std::vector<Row> rows;std::string line;
    while(std::getline(input,line)){
        if(line.empty()||line[0]=='#')continue;
        std::istringstream in(line);Row r{};in>>r.t;
        for(auto&x:r.q)in>>x;
        for(auto&x:r.dq)in>>x;
        in>>r.gyro>>r.tilt>>r.height>>r.vz>>r.sigma>>r.confidence;
        check(!in.fail(),"bad telemetry row");rows.push_back(r);
    }
    check(rows.size()>=400,"incomplete two-second fault replay");
    d2::LieTrajectory gate;gate.request(0);double admitted=-1;
    for(const auto&r:rows){
        check(r.confidence==0&&r.height<-12,"fixture lost the observed estimator drift");
        estimate(gate,r);
        if(gate.ready(r.t,settings,r.dq,true,true,r.gyro,r.tilt)&&admitted<0)admitted=r.t;
    }
    check(admitted>=settings.stable_seconds-1e-6&&admitted<.11,"stable real telemetry did not admit descent within 110 ms");

    // Untrusted geometry cannot interrupt descent or prevent final unloading.
    // Also cover confidence being lost after a healthy start.
    for(int scenario=0;scenario<4;++scenario){
        const bool starts_trusted=scenario==1;
        auto descent=settings;
        if(scenario==2){descent.handoff_mode="stop_then_descend";descent.allow_stand_reversal=false;}
        d2::LieTrajectory t;auto first=rows.front();d2::LiePose zero{},kp,kd;kp.fill(60);kd.fill(1.5);
        estimate(t,first,starts_trusted);
        if(starts_trusted){t.estimate.height=.3;t.estimate.sigma=.001;t.estimate.clearance.fill(.2);t.estimate.closing.fill(0);}
        auto reference=zero;
        if(scenario==3)reference[2]=.4; // upward reference when SD asks for descent
        d2::LieHandoffLimits limits;limits.velocity.fill(1);limits.acceleration.fill(2);
        t.request(0);t.start(.105,descent,first.q,reference,kp,kd,d2::MODEL_LOWER,d2::MODEL_UPPER,&first.q,
            scenario>=2?&reference:nullptr,scenario>=2?&zero:nullptr,scenario>=2?&limits:nullptr);
        bool released=false;
        for(int i=0;i<2200;++i){
            const double now=.105+i*.005;
            if(!starts_trusted||i>=20)estimate(t,rows.back());
            auto measured=t.q,velocity=t.v;
            t.observe_stability(now,descent,true);
            const double unloading=t.advance(now,descent,measured,velocity);
            check(!t.holding&&std::string(t.hold_reason)!="uncertain_support","untrusted estimate stopped descent");
            for(size_t j=0;j<12;++j){
                check(t.q[j]>=d2::MODEL_LOWER[j]-1e-8&&t.q[j]<=d2::MODEL_UPPER[j]+1e-8,"joint bounds");
                check(std::abs(t.v[j])<=settings.velocity[j]+1e-8,"velocity bound");
            }
            if(t.release_at>=0&&unloading>=1-1e-9){released=true;break;}
        }
        check(released&&t.q==settings.pose,"descent did not reach goal and unload");
        t.estimate.valid=false;rejects([&]{t.advance(t.last_step+.005,settings,t.q,zero);});
    }
    // Measured stability and command-zero gates still apply without confidence.
    for(int kind=0;kind<4;++kind){
        d2::LieTrajectory t;t.request(0);estimate(t,rows.front());auto dq=rows.front().dq;
        if(kind==0)dq[0]=settings.stable_speed+.1;
        for(int i=0;i<40;++i)check(!t.ready(i*.005,settings,dq,kind!=1,true,
            kind==2?settings.stable_gyro+.1:0,kind==3?settings.stable_tilt+.1:0),"measured stability gate bypassed");
    }
    // The explicit legacy v3 profile retains its original estimator contract.
    auto legacy=settings;legacy.mode="adaptive_ruckig_v3";d2::LieTrajectory t;t.request(0);estimate(t,rows.front());
    check(!t.ready(.2,legacy,rows.front().dq,true,true,0,0),"legacy v3 contract changed");
    check(!t.ready(.31,legacy,rows.front().dq,true,true,0,0),"legacy v3 lost its confidence gate");
    t.estimate.confident=true;
    check(t.ready(.32,legacy,rows.front().dq,true,true,0,0),"legacy v3 did not accept restored confidence");
    std::cout<<"PASS: "<<rows.size()<<" real fault samples; entry="<<admitted
             <<" s; full descent/unloading with missing/lost confidence; measured and invalid-feedback guards retained\n";
    return 0;
}catch(const std::exception&e){std::cerr<<e.what()<<'\n';return 1;}}
