#include "d2/velocity_inputs.hpp"
#include "d2/latest.hpp"
#include <atomic>
#include <iostream>
#include <thread>
using namespace d2;
void check(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
bool near(double a,double b){return std::abs(a-b)<1e-9;}
int64_t ns(double t){return int64_t(std::llround(t*1e9))+1;}
void full(CommandRamp& r,const std::array<double,3>& v){
    r.joystick(v,"RL");r.advance(0);
    for(int k=1;k<=600;++k)r.advance(k*.005);
    check(r.applied==v,"full command range including corners");
}
int main(){try {
    VelocitySettings bad;
    for(double value:{0.,-1.,double(NAN),double(INFINITY)}) {
        bad.acceleration[0]=value;bool rejected=false;
        try{CommandRamp r(bad);}catch(...){rejected=true;}
        check(rejected,"invalid acceleration accepted");
    }
    check(rescale_axis(1638)==0,"deadzone boundary");
    check(rescale_axis(1639)>0&&rescale_axis(1639)<.0001,"deadzone discontinuity");
    check(rescale_axis(-32768)==-1&&rescale_axis(32767)==1,"stick full scale");
    // Check release at every phase relative to the 200 Hz motor / 50 Hz policy clocks.
    for(int signs=0;signs<8;++signs)for(int phase=0;phase<4;++phase) {
        CommandRamp r;std::array<double,3> v{signs&1?2.:-2.,signs&2?1.:-1.,signs&4?2.:-2.};
        full(r,v);const double release=3.+phase*.005;
        if(phase)r.advance(release);
        r.joystick({},"RL");r.advance(release);
        for(int k=1;k<=20;++k){r.joystick({},"RL");r.advance(release+k*.005);}
        check(r.zero(),"repeated zero extended release deadline");
    }
    {
        CommandRamp r;full(r,{2,1,2});
        r.joystick({1.8,1,2},"RL");r.advance(3.005);
        for(int k=1;k<=20;++k){r.joystick({1.8*(1-k/20.),1,2},"RL");r.advance(3.005+k*.005);}
        check(near(r.applied[0],0),"continuous decreasing demand extended deadline");
        check(r.applied[1]==1&&r.applied[2]==2,"partial release affected other axes");
    }
    for(double sign:{-1.,1.}) {
        CommandRamp r;full(r,{sign*2,sign,sign*2});
        r.joystick({-sign*2,-sign,-sign*2},"RL");r.advance(3.005);
        for(int k=1;k<=20;++k)r.advance(3.005+k*.005);
        check(r.zero(),"reverse brake did not reach zero in 100ms");
        for(int k=21;k<=24;++k){r.advance(3.005+k*.005);check(r.zero(),"reverse zero hold shorter than 20ms");}
        r.advance(3.130);
        check(near(r.applied[0],-sign*.005)&&near(r.applied[2],-sign*.01),"reverse acceleration");
    }
    {
        CommandRamp r;full(r,{2,0,0});r.joystick({},"RL");r.advance(3.005);
        for(int k=1;k<20;++k)r.advance(3.005+k*.005);
        // A reverse arriving exactly as a previous release reaches zero must
        // still hold zero, rather than bypassing the reverse phase boundary.
        r.joystick({-2,0,0},"RL");r.advance(3.105);
        for(int k=1;k<=4;++k){r.advance(3.105+k*.005);check(r.zero(),"reverse at release deadline skipped zero hold");}
        r.advance(3.13);check(near(r.applied[0],-.005),"late reverse did not resume after hold");
    }
    {
        CommandRamp r;full(r,{2,1,2});r.key('9',"RL");r.advance(3.005);
        for(int k=1;k<=220;++k) {
            r.joystick({2,1,2},"RL");r.key('w',"RL");
            char key=r.advance(3.005+k*.005);
            check(key==(k==220?'9':0),"pose transition must wait zero plus one second");
        }
        r.key('P',"RL");check(r.zero()&&!r.destination,"damping delayed by ramp");
    }
    {
        CommandRamp r;VelocityInputs input(r);input.joystick_enabled=true;
        input.update("RL",ns(0),{{2,0,0},ns(0),true,false});r.advance(0);
        for(int k=1;k<=50;++k)input.update("RL",ns(k*.01),{{2,0,0},ns(k*.01),true,false});
        check(r.requested[0]==0,"held stick armed on RL entry");
        for(int k=51;k<=60;++k)input.update("RL",ns(k*.01),{{0,0,0},ns(k*.01),true,true});
        check(!input.neutral.armed(),"neutral gate armed before 100ms");
        input.update("RL",ns(.61),{{0,0,0},ns(.61),true,true});
        check(input.neutral.armed(),"neutral gate did not arm at 100ms");
        input.update("RL",ns(.62),{{2,1,2},ns(.62),true,false});check(r.requested[0]==2,"fresh armed input rejected");
        input.sync_state("Stand",ns(.63));input.sync_state("RL",ns(.64));
        input.update("RL",ns(.65),{{2,0,0},ns(.65),true,false});check(r.requested[0]==0,"RL reentry replayed held stick");
    }
    {
        CommandRamp r;VelocityInputs input(r);input.sync_state("RL",ns(0));full(r,{2,0,0});
        input.key('N',"RL",ns(3.005));r.advance(3.005);
        for(int k=1;k<=20;++k) {
            auto now=ns(3.005+k*.005);input.navigation.receive({{-2,0,0},now,true});
            input.update("RL",now);r.advance(3.005+k*.005);
        }
        check(r.zero(),"source switch failed to brake");
        input.update("RL",ns(3.11));input.update("RL",ns(3.115));
        check(r.requested[0]==0,"input received during switch replayed");
        input.navigation.receive({{-2,0,0},ns(3.12),true});input.update("RL",ns(3.12));
        check(r.requested[0]==-2,"fresh input after switch rejected");
        check(!input.update("RL",ns(3.42)),"navigation expired at exactly 300ms");
        check(input.update("RL",ns(3.425))&&r.destination=='0',"navigation timeout did not lock stop");
        input.navigation.receive({{2,0,0},ns(3.43),true});input.update("RL",ns(3.43));
        check(r.requested[0]==0&&input.navigation.timed_out(),"timeout automatically rearmed");
    }
    {
        Latest<uint64_t> latest;uint64_t value=0;
        for(uint64_t i=1;i<=1000;++i)latest.put(i);
        check(latest.get(value)&&value==1000,"latest mailbox lost new input under backlog");
        struct Packet {uint64_t sequence=0,inverse=0;};Latest<Packet> concurrent;
        std::atomic<bool> done{false};
        std::thread producer([&]{for(uint64_t i=1;i<=200000;++i)concurrent.put({i,~i});done=true;});
        uint64_t last=0;bool ok=true;Packet p;
        while(!done.load()||last<200000)if(concurrent.get(p)) {
            ok&=p.sequence>=last&&p.inverse==~p.sequence;last=p.sequence;
        }
        producer.join();check(ok,"latest mailbox torn or out-of-order data");
    }
    std::cout<<"PASS velocity deadlines, reversal, pose stop, neutral gate, source switch, timeout and latest mailbox\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
