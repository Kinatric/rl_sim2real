#include "d2/joystick.hpp"
#include <iostream>
using namespace d2::literadio4;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
Report rest(){Report r;r.axes={16384,16384,32767,16393,32767,16384,32767,0};return r;}
Mapping initialized() {
    d2::VelocitySettings settings;settings.joystick_expo={.5,.5,.5};Mapping m(settings);
    auto r=rest();check(!m.accept(r,1'000'000'000),"initial report generated command");
    m.accept(r,1'101'000'000);check(m.ready,"neutral startup failed");return m;
}
int main()try{
    std::array<unsigned char,20> packet{};packet[0]=3;packet[1]=3;
    auto r=rest();r.axes[7]=32767;
    for(unsigned i=0;i<8;++i){packet[3+2*i]=r.axes[i]&255;packet[4+2*i]=r.axes[i]>>8;}
    auto decoded=decode(packet.data(),packet.size());
    check(decoded.axes==r.axes&&decoded.buttons==3,"raw axes/buttons decode, including SD");
    for(unsigned failure=0;failure<5;++failure){auto bad=packet;size_t count=20;
        if(failure==0)count=19;
        if(failure==1)bad[0]=2;
        if(failure==2)bad[4]=255;
        if(failure==3){bad[7]=0;bad[8]=64;}
        if(failure==4){bad[17]=0;bad[18]=64;}
        bool rejected=false;try{decode(bad.data(),count);}catch(...){rejected=true;}
        check(rejected,"invalid packet accepted");}
    for(unsigned unsafe=0;unsafe<4;++unsafe){Mapping m;auto x=rest();
        if(unsafe==0)x.axes[7]=32767;
        if(unsafe==1)x.axes[3]=32767;
        if(unsafe==2)x.buttons=1;
        if(unsafe==3)x.buttons=2;
        m.accept(x,1'000'000'000);m.accept(x,2'000'000'000);check(!m.ready,"unsafe initial report armed");
        x=rest();m.accept(x,3'000'000'000);m.accept(x,3'101'000'000);check(m.ready,"safe recovery failed");
    }
    for(unsigned axis:{0U,1U,5U})for(uint16_t value:{uint16_t(0),uint16_t(32767)}) {
        Mapping held;auto x=rest();x.axes[axis]=value;
        check(!held.accept(x,1'000'000'000),"deflected startup emitted command");
        check(!held.accept(x,1'101'000'000)&&held.ready,"deflected stick blocked startup");
        check(!held.velocity_neutral(),"startup must not pretend deflected sticks are neutral");
        x.axes[7]=32767;check(held.accept(x,1'200'000'000)=='0',"deflected startup lost SD edge");
        x.buttons=3;check(!held.accept(x,1'400'000'000),"deflected startup bypassed RL neutral gate");
    }
    auto m=initialized();r=rest();r.axes[1]=32767;r.axes[5]=0;r.axes[0]=0;
    m.accept(r,2'000'000'000);check(m.velocity()==std::array<double,3>{2,1,2},"stick directions or limits wrong");
    r=rest();r.axes[1]=24575;m.accept(r,2'100'000'000);
    check(std::abs(m.velocity()[0]-.58)<.003,"expo/deadzone must be applied once");
    r=rest();r.axes[4]=0;m.accept(r,2'200'000'000);check(m.velocity_neutral(),"throttle must be ignored");
    r.axes[1]+=160;m.accept(r,2'300'000'000);check(m.velocity()[0]==0,"small trim must respect deadzone");
    r=rest();r.axes[7]=32767;check(m.accept(r,2'400'000'000)=='0',"SD rise");
    check(!m.accept(r,2'500'000'000),"SD held repeated");
    for(unsigned first:{1U,2U}){
        r.buttons=0;m.accept(r,3'000'000'000);r.buttons=first;check(!m.accept(r,3'100'000'000),"single SE/SF action");
        r.buttons=3;check(m.accept(r,3'200'000'000)=='1',"SE+SF ordering");
        check(!m.accept(r,3'300'000'000),"held chord repeated");
        r.buttons=first;m.accept(r,3'400'000'000);r.buttons=3;check(!m.accept(r,3'500'000'000),"both buttons must release to rearm");
    }
    r.buttons=0;r.axes[1]=24000;m.accept(r,4'000'000'000);r.buttons=3;check(!m.accept(r,4'100'000'000),"moving chord accepted");
    r.axes[1]=16384;m.accept(r,4'200'000'000);check(!m.accept(r,4'400'000'000),"held chord auto-fired after centering");
    r.buttons=0;r.axes[3]=32767;check(m.accept(r,5'000'000'000)=='P',"damping edge");
    r.axes[7]=0;m.accept(r,5'100'000'000);r.axes[7]=32767;check(!m.accept(r,5'200'000'000),"damping allowed stand");
    check(m.velocity()==std::array<double,3>{},"damping did not zero velocity");
    r.axes[3]=16393;check(!m.accept(r,5'300'000'000),"damping release auto-restored");
    r.axes[7]=0;check(m.accept(r,5'400'000'000)=='9',"SD fall");
    r.axes[7]=32767;check(m.accept(r,5'500'000'000)=='0',"fresh stand after damping");
    RLGate gate;gate.state("GetUp",100);check(!gate.allow(101),"RL allowed during GetUp");
    gate.state("Stand",200);check(!gate.allow(199)&&gate.allow(201),"old chord crossed Stand boundary");
    gate.state("RL",300);check(!gate.allow(301),"RL must not repeat in RL");
    d2::gamepad::Options options;options.profile="literadio4";check(options.device_path()==device,"profile default path");
    options.profile="invalid";bool rejected=false;try{options.validate(false,false);}catch(...){rejected=true;}check(rejected,"unknown profile accepted");
    std::cout<<"PASS LiteRadio 4 protocol, eight axes, directions, gates, chord, damping and defaults\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
