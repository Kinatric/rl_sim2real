#include "d2/battery_guard.hpp"
#include "d2_sim_fsm.hpp"
#include <iostream>
#include <limits>
#include <stdexcept>

namespace {
void check(bool value,const char* text){if(!value)throw std::runtime_error(text);}
struct Feed {
    uint64_t sequence=0;int64_t now=10'000'000'000,stamp=100'000'000'000;
    d2::BatteryInput sample(float soc) {now+=1'000'000'000;stamp+=1'000'000'000;return {++sequence,stamp,now,0,soc,true};}
    void send(d2::BatteryGuard& g,float soc) {const auto input=sample(soc);g.observe(input,now);}
};
void guard_tests() {
    d2::BatteryGuard g;Feed f;
    f.send(g,.08f);check(!g.startup_ready(f.now),"one startup sample cannot arm");
    f.send(g,.08f);check(g.startup_ready(f.now),"8 percent is inclusive");
    g.arm();f.send(g,.05f);check(!g.latched(),"single low sample");
    auto duplicate=f.sample(.05f);duplicate.stamp_ns-=1'000'000'000;g.observe(duplicate,f.now);
    check(!g.latched(),"duplicate cannot count");
    f.send(g,.0501f);f.send(g,.05f);check(!g.latched(),"high sample resets low confirmation");
    f.send(g,.05f);check(g.latched(),"5 percent is inclusive");
    f.send(g,1);g.tick(f.now+10'000'000'000);check(g.latched(),"recovery and stale data cannot clear latch");

    for(int invalid=0;invalid<9;++invalid) {
        d2::BatteryGuard x;Feed s;x.arm();s.send(x,.01f);
        auto in=s.sample(.01f);
        if(invalid==0)in.percentage=NAN;
        if(invalid==1)in.percentage=-.01f;
        if(invalid==2)in.percentage=1.01f;
        if(invalid==3)in.present=false;
        if(invalid==4)in.stamp_ns=0;
        if(invalid==5)in.source_age_ns=3'000'000'001;
        if(invalid==6)in.source_age_ns=-1; // Future stamp must not poison recovery.
        if(invalid==7)in.received_ns=s.now+1;
        if(invalid==8){in.percentage=NAN;in.stamp_ns-=1'000'000'000;}
        x.observe(in,s.now);check(!x.fresh(s.now),"invalid battery must be unknown");
        s.send(x,.01f);check(!x.latched(),"invalid resets low confirmation");
        s.send(x,.01f);check(x.latched(),"recover from invalid battery");
    }
    d2::BatteryGuard stale;Feed s;stale.arm();s.send(stale,.01f);
    s.now+=3'000'000'001;stale.tick(s.now);s.send(stale,.01f);
    check(!stale.latched(),"stale gap resets confirmation");
    auto delayed=s.sample(.01f);delayed.source_age_ns=2'500'000'000;stale.observe(delayed,s.now);
    check(!stale.fresh(s.now+600'000'000),"header age adds to receipt age");
    d2::BatteryGuard missing;Feed m;missing.arm();m.send(missing,.01f);m.sample(1);m.send(missing,.01f);
    check(!missing.latched(),"coalesced samples cannot confirm low SOC");
    d2::BatteryGuard out;Feed o;out.arm();o.send(out,.01f);
    auto old=o.sample(.01f);old.stamp_ns-=2'000'000'000;out.observe(old,o.now);
    check(!out.latched(),"out of order ignored");
    d2::BatteryGuard startup;Feed p;p.send(startup,.08f);p.send(startup,.08f);
    p.send(startup,.079f);check(!startup.startup_ready(p.now),"startup gate rechecked during prepare");
    p.send(startup,.08f);p.send(startup,.08f);check(startup.startup_ready(p.now),"startup gate recovers");
    check(!startup.startup_ready(p.now+3'000'000'001),"stale startup denied");
    d2::BatterySettings disabled;disabled.enabled=false;d2::BatteryGuard off(disabled);
    check(off.startup_ready(0),"simulation without battery remains supported");
    auto bad=disabled;bad.start_percentage=bad.stop_percentage;
    try{d2::BatteryGuard invalid(bad);throw std::logic_error("accepted invalid config");}catch(const std::runtime_error&){}
}
void fsm_tests() {
    const auto sink=[](const char*,const std::string&){};
    FSMManager::GetInstance().RegisterFactory(std::make_shared<d2_sim::Factory>("Passive"),sink);
    auto create=[&] (d2_sim::Context& c) {
        c.log_sink=sink;c.config.smooth_lie_down=true;c.config.lie_seconds=2.6;
        c.config.lie_hold_seconds=.2;c.config.lie_release_seconds=.8;
        c.q=c.config.rest;d2_sim::reset(c,0);c.now=1;c.key='0';d2_sim::tick(c);
        c.now=2;c.key='9';d2_sim::tick(c);check(c.state()=="GetDown","test enters GetDown");
    };
    d2_sim::Context c;create(c);c.battery_lie.arm(2.6,.2);
    c.q[0]+=.2;c.now=4.6;d2_sim::tick(c);
    c.now=5.0;d2_sim::tick(c);check(c.kp==c.config.kp,"no unload before settling");
    c.q=c.config.rest;c.dq.fill(.6);c.now=5.1;d2_sim::tick(c);
    check(!c.battery_lie.verified,"moving joints cannot verify");
    c.dq.fill(0);c.now=5.2;d2_sim::tick(c);c.now=5.41;d2_sim::tick(c);
    check(c.battery_lie.verified&&!c.battery_lie.completed,"settled, now unloading");
    c.now=6.22;d2_sim::tick(c);check(c.state()=="Passive"&&c.battery_lie.completed,"only verified unload marks completion");
    d2_sim::Context failed;create(failed);failed.battery_lie.arm(2.6,.2);failed.q[0]+=.3;
    failed.now=6.6;d2_sim::tick(failed);
    check(failed.battery_lie.failed&&!failed.battery_lie.completed&&failed.state()=="GetDown","settling timeout is not completion");
    failed.key='P';d2_sim::tick(failed);check(!failed.battery_lie.completed,"emergency Passive is not success");
    d2_sim::Context manual;create(manual);manual.now=5.6;d2_sim::tick(manual);
    check(manual.state()=="Passive"&&!manual.battery_lie.completed,"manual B keeps original timing");
    d2_sim::Context late;create(late);late.now=5.1;d2_sim::tick(late);const double old_kp=late.kp;
    late.battery_lie.arm(2.6,.2,late.now-late.began);d2_sim::tick(late);
    check(std::abs(old_kp-late.kp)<1e-9,"latching during unloading cannot increase gains");
}
}
int main(){try{guard_tests();fsm_tests();std::cout<<"battery guard and lie gate tests passed\n";return 0;}
catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
