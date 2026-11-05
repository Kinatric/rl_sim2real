#include "d2/navigation.hpp"
#include <iostream>
#include <stdexcept>
using namespace d2;
void check(bool value,const char* message){if(!value)throw std::runtime_error(message);}
int main(){try {
    Navigation n;
    n.receive({{.4,.2,.5},10,true});
    check(n.manual_allowed()&&!n.enabled()&&n.velocity(11)==std::array<double,3>{},"Twist enabled navigation");
    n.toggle(20);
    check(n.enabled()&&!n.manual_allowed()&&n.velocity(21)==std::array<double,3>{},"old command survived toggle");
    n.receive({{4,-4,9},22,true});
    check(n.velocity(23)==std::array<double,3>{2.,-1.,2.},"external limits");
    n.receive({{-4,4,-9},22,true});
    check(n.velocity(23)==std::array<double,3>{-2.,1.,-2.},"opposite external limits");
    n.receive({{.8,-.6,.9},22,true});
    check(n.velocity(23)==std::array<double,3>{.8,-.6,.9},"external command still clipped to old limits");
    n.outside_rl(24);
    check(n.velocity(25)==std::array<double,3>{},"non-RL command survived RL entry");
    n.receive({{.1,0,0},26,true});check(n.velocity(27)[0]==.1,"fresh RL command ignored");
    check(!n.expire(26+Navigation::timeout_ns),"300ms boundary");
    check(n.expire(27+Navigation::timeout_ns),"timeout missed");
    check(!n.enabled()&&n.timed_out()&&!n.manual_allowed(),"timeout automatically selected manual");
    n.receive({{.4,0,0},400'000'000,true});
    check(n.velocity(400'000'001)==std::array<double,3>{},"message automatically rearmed navigation");
    n.toggle(500'000'000);check(n.enabled()&&!n.timed_out(),"explicit rearm failed");
    check(n.velocity(500'000'001)==std::array<double,3>{},"stale command replay on rearm");
    n.receive({{.4,0,0},500'000'002,false});
    check(n.velocity(500'000'003)==std::array<double,3>{},"invalid Twist accepted");
    n.receive({{.4,0,0},600'000'000,true});
    check(n.velocity(500'000'003)==std::array<double,3>{},"future input accepted");
    n.receive({{.4,0,0},9'000'000'000,true});
    check(n.expire(800'000'001),"future timestamp extended navigation watchdog");
    n.disable();check(n.manual_allowed()&&!n.enabled(),"damping did not release navigation");
    std::cout<<"navigation source, freshness, limits, timeout and rearm passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
