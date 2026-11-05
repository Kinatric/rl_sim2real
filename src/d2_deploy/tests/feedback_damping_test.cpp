#include "d2/feedback_damping.hpp"
#include <iostream>
using namespace d2;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
int main(int argc,char**argv){try{
    check(argc==2,"config required");const auto cfg=Config::load(argv[1],false,true,true);
    const int64_t began=1'000'000'000;
    auto fresh=[&](int64_t now){Snapshot s;s.imu_connected=true;s.imu_stamp=s.imu_receipt_ns=now;
        for(size_t i=0;i<N;++i)s.joints[i]={DEFAULT_JOINT_Q[i],.2,0,35,now,0,2};
        return s;
    };
    auto s=fresh(began);s.joints[7].stamp-=24'016'000;s.joints[8].stamp-=24'016'000;
    FeedbackDamping damping;
    check(damping.update(cfg,s,began),"A stale pair must not remove damping from healthy motors");
    const uint16_t pair=(1U<<7)|(1U<<8);
    check(damping.active()==(FeedbackDamping::all&~pair)&&damping.stopped()==pair,"Wrong motors excluded");
    const auto commands=damping.commands(cfg,s);
    for(size_t i=0;i<N;++i)if(damping.active()&(1U<<i)) {
        const auto& c=commands.motor[i];
        check(c.kp==0&&c.velocity==0&&c.torque==0&&c.kd>0,"Damping must have no active position/speed/torque target");
        (void)robstride::control(cfg.joints[i].id,c);
    }
    s=fresh(began+30'000'000);
    check(damping.update(cfg,s,began+30'000'000)&&damping.stopped()==pair,"Recovered motor was re-enabled");
    s.joints[0].temperature=120;
    check(damping.update(cfg,s,began+30'000'000)&&damping.stopped()==(pair|1),"Hot motor not isolated during damping");
    for(int64_t elapsed:{5'000'000'000LL,60'000'000'000LL,86'400'000'000'000LL}) {
        s=fresh(began+elapsed);
        check(damping.update(cfg,s,began+elapsed),"Healthy motor damping must have no time limit");
        check(damping.stopped()==(pair|1),"Long-running damping re-enabled an excluded motor");
    }
    for(int fault=0;fault<7;++fault) {
        FeedbackDamping exit;s=fresh(began);
        if(fault==0)s.joints[4].stamp=0;
        if(fault==1)s.joints[4].stamp=began+1;
        if(fault==2)s.joints[4].flags=1;
        if(fault==3)s.joints[4].mode=0;
        if(fault==4)s.joints[4].q=NAN;
        if(fault==5)s.joints[4].dq=51;
        if(fault==6){s.joints[4].dq=44.610616;s.joints[4].tau=12.1;}
        check(exit.update(cfg,s,began)&&exit.stopped()==(1U<<4),"Faulty motor must be excluded individually");
    }
    FeedbackDamping speed_limited;s=fresh(began);s.joints[0].dq=44.610616;
    check(speed_limited.update(cfg,s,began),"Healthy fast joint incorrectly rejected");
    check(speed_limited.commands(cfg,s).joint[0].kd*std::abs(s.joints[0].dq)<=11.000001,"Damping exceeds torque-speed envelope");
    speed_limited.exclude(1U<<2);s=fresh(began+1);
    check(speed_limited.update(cfg,s,began+1)&&speed_limited.stopped()==(1U<<2),"Failed write must latch exclusion");
    for(int fault=0;fault<5;++fault) {
        FeedbackDamping exit;s=fresh(began);
        if(fault==0)s.transport_ok=false;
        if(fault==1)s.imu_stamp-=21'000'000;
        if(fault==2)s.quaternion[0]=NAN;
        if(fault==3)s.gyro[0]=NAN;
        if(fault==4)for(auto& joint:s.joints)joint.stamp-=21'000'000;
        check(exit.update(cfg,s,began)==(fault!=4),"IMU/transport metadata must not disable healthy local motor damping");
    }
    std::cout<<"PASS: selective fault damping, latched exclusions, thermal/torque guards, no time limit\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
