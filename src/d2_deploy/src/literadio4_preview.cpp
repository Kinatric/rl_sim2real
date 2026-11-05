// This binary only opens the validated HID device; it has no robot backend.
#include "d2/joystick.hpp"
#include <iostream>
#include <csignal>
namespace {volatile sig_atomic_t stopped=0;void stop(int){stopped=1;}}
int main(int argc,char** argv)try{
    std::string path=d2::literadio4::device,state="Passive";double duration=0;
    for(int i=1;i<argc;++i){const std::string arg=argv[i];
        auto value=[&]{if(++i>=argc)throw std::runtime_error("Missing option value");return std::string(argv[i]);};
        if(arg=="--device")path=value();else if(arg=="--state")state=value();else if(arg=="--duration-s")duration=std::stod(value());
        else if(arg=="--simulate"){} // Allows the test-only FIFO ioctl fixture.
        else if(arg=="--help"){std::cout<<"Read-only HID preview: [--device PATH] [--state Passive|Stand] [--duration-s N]\n";return 0;}
        else throw std::runtime_error("Unknown argument: "+arg);
    }
    if((state!="Passive"&&state!="Stand")||!std::isfinite(duration)||duration<0)throw std::runtime_error("Invalid preview state/duration");
    std::signal(SIGINT,stop);std::signal(SIGTERM,stop);
    d2::VelocitySettings settings;settings.joystick_expo={.5,.5,.5};
    d2::gamepad::Reader reader(path,settings,"literadio4",true);
    const auto start=d2::gamepad::clock_ns();int64_t printed=0;bool sa=false,seen=false;
    std::cout<<"READ ONLY: no CAN/IMU or motor control. Assumed FSM="<<state
             <<"; velocity is the mapped target before state gating/ramping.\n";
    while(!stopped&&(!duration||double(d2::gamepad::clock_ns()-start)/1e9<duration)){
        auto view=reader.take(state);const auto now=d2::gamepad::clock_ns();
        if(view.error&&now-start>100'000'000)throw std::runtime_error(view.error);
        const bool sa_edge=seen&&view.sample.raw.sa()!=sa;
        if(view.sample.last_event_ns&&(view.key||sa_edge||now-printed>=250'000'000)){
            std::cout<<"axes=[";for(unsigned i=0;i<8;++i)std::cout<<(i?",":"")<<view.sample.raw.axes[i];
            std::cout<<"] buttons="<<view.sample.raw.buttons<<" ready="<<view.sample.ready
                     <<" neutral="<<view.sample.neutral<<" SA="<<(view.sample.raw.sa()?"ON":"OFF")<<" target=[";
            for(unsigned i=0;i<3;++i)std::cout<<(i?",":"")<<view.sample.velocity[i];
            std::cout<<"] command="<<(view.key?std::string(1,view.key):"-");
            if(sa_edge)std::cout<<" SA_request="<<(view.sample.raw.sa()?"start (supervisor gate required)":"graceful exit");
            std::cout<<std::endl;printed=now;
        }
        if(view.sample.last_event_ns){sa=view.sample.raw.sa();seen=true;}
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
