#include "d2/joystick.hpp"
#include <iostream>
using namespace d2::gamepad;
void check(bool ok,const char* message) {if(!ok)throw std::runtime_error(message);}
js_event button(int number,int value,bool init=false) {return {0,int16_t(value),uint8_t(JS_EVENT_BUTTON|(init?JS_EVENT_INIT:0)),uint8_t(number)};}
js_event stick(int number,int value,bool init=false) {return {0,int16_t(value),uint8_t(JS_EVENT_AXIS|(init?JS_EVENT_INIT:0)),uint8_t(number)};}
void initialize(Mapping& m,int held=-1,int offcenter=0) {
    for(int i=0;i<11;++i)check(!m.accept(button(i,i==held,true)),"initial button emitted motion");
    for(int i=0;i<8;++i)check(!m.accept(stick(i,i==1?offcenter:0,true)),"initial axis emitted motion");
    m.finish_batch();
}
int main() {try {
    Mapping m(8,11);initialize(m);check(m.ready,"neutral device did not arm");
    check(!m.accept(button(2,1)),"X toggled before combo could be recognized");
    check(!m.accept(button(2,1)),"held X repeated");
    check(m.accept(button(2,0))=='N',"plain X release did not toggle");
    check(!m.accept(button(2,0)),"X release repeated");
    check(!m.accept(button(2,1)),"X press emitted navigation");
    check(m.accept(button(4,1))=='P',"X then LB must damp");
    check(!m.accept(button(4,0)),"LB release emitted command");
    check(!m.accept(button(2,0)),"X then LB also toggled navigation on release");
    m.accept(button(4,1));check(m.accept(button(2,1))=='P',"LB then X must damp");
    check(!m.accept(button(2,0)),"LB then X toggled navigation");m.accept(button(4,0));
    check(choose('N','P')=='P'&&choose('N','9')=='9',"navigation beat a stop command");
    check(m.accept(button(0,1))=='0',"A stand");
    check(!m.accept(button(0,1)),"held A repeated");
    check(!m.accept(button(0,0)),"release emitted motion");
    Queue<Edge,64> edges;
    edges.push({m.accept(button(1,1)),1});m.accept(button(1,0));
    Edge edge;check(edges.pop(edge)&&edge.key=='9',"short press lost before consumer tick");
    m.accept(button(4,1));check(m.accept(button(2,1))=='P',"LB then X");
    check(!m.accept(button(2,1)),"held combination repeated");
    m.accept(button(4,0));check(m.accept(button(4,1))=='P',"X then LB");
    m.accept(button(4,0));m.accept(button(2,0));
    m.accept(button(5,1));check(m.accept(stick(7,-32767))=='1',"RB then Up");
    check(!m.accept(stick(7,-32767)),"held RB+Up repeated");
    m.accept(button(5,0));check(m.accept(button(5,1))=='1',"Up then RB");
    check(!m.accept(button(0,1)),"modifier+A emitted plain A");
    check(choose('1',choose('0',choose('9','P')))=='P',"damping priority");
    m.accept(stick(0,1000));m.accept(stick(1,-1000));m.accept(stick(3,1000));
    check(m.velocity()==std::array<double,3>{0,0,0},"deadzone drift");
    m.accept(stick(0,32767));m.accept(stick(1,-32768));m.accept(stick(3,-32768));
    check(m.velocity()==std::array<double,3>{2.,-1.,2.},"limits/signs");
    m.accept(stick(0,-32768));m.accept(stick(1,32767));m.accept(stick(3,32767));
    check(m.velocity()==std::array<double,3>{-2.,1.,-2.},"opposite limits/signs");
    for(int held:{0,1,2,4,5,10}) {
        Mapping cold(8,11);initialize(cold,held);
        check(!cold.ready,"startup held button armed");
        check(!cold.accept(button(held,0)),"startup release emitted motion");
        cold.finish_batch();check(cold.ready,"release did not arm");
        check(cold.accept(button(0,1))=='0',"new press after release ignored");
    }
    Mapping moving(8,11);initialize(moving,-1,20000);check(!moving.ready,"offcenter startup armed");
    moving.accept(stick(1,0));moving.finish_batch();check(moving.ready,"center did not arm");
    bool invalid=false;try{moving.accept(stick(63,0));}catch(...){invalid=true;}check(invalid,"out-of-range event");
    check(!health(Failure::none,1'000'000'000,1'100'000'000),"100ms boundary");
    check(health(Failure::none,1'000'000'000,1'100'000'001)!=nullptr,"stalled reader accepted");
    check(health(Failure::disconnected,1,1)!=nullptr,"unplug accepted");
    check(health(Failure::read_error,1,1)!=nullptr,"read error accepted");
    for(int i=0;i<1000;++i)check(!health(Failure::none,i*10'000'000LL+1,i*10'000'000LL+1),"unchanged held stick treated as stale");
    Queue<int,4> queue;for(int i=0;i<4;++i)check(queue.push(i),"queue fill");
    check(!queue.push(9),"queue did not report overflow");int latest=-1;
    check(queue.latest(latest)&&latest==3,"snapshot coalescing");check(queue.push(9),"queue did not recover");
    Options options;options.headless=true;invalid=false;
    try{options.validate(false,false);}catch(...){invalid=true;}check(invalid,"keyboard headless allowed");
    options.source="joystick";options.validate(false,false);
    invalid=false;try{options.validate(false,true);}catch(...){invalid=true;}check(invalid,"scripted input mixed with gamepad");
    // SPSC stress verifies data integrity and order across reader/control threads.
    Queue<uint64_t,64> concurrent;std::atomic<bool> bad{false};
    std::thread producer([&]{for(uint64_t i=1;i<=100000;++i)while(!concurrent.push(i))std::this_thread::yield();});
    for(uint64_t i=1;i<=100000;++i){uint64_t value;while(!concurrent.pop(value))std::this_thread::yield();if(value!=i)bad=true;}
    producer.join();check(!bad,"concurrent queue order/integrity");
    std::cout<<"gamepad mapping, startup, edges, limits, heartbeat, overflow and SPSC tests passed\n";
    return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
