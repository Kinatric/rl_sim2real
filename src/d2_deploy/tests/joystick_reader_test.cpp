// Real Reader thread with a FIFO-only joydev ioctl fixture, never a physical device.
#include "d2/joystick.hpp"
#include <iostream>
#include <sys/stat.h>
using namespace d2::gamepad;
void check(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
void send(int fd,int kind,int index,int value) {
    const js_event event{0,int16_t(value),uint8_t(kind),uint8_t(index)};
    check(write(fd,&event,sizeof event)==sizeof event,"fixture event write failed");
}
int main(){
    char folder[]="/tmp/d2-reader-test.XXXXXX";
    if(!mkdtemp(folder))return 1;
    const std::string path=std::string(folder)+"/joystick";int writer=-1;
    try {
        check(!mkfifo(path.c_str(),0600),"fixture FIFO failed");
        setenv("D2_TEST_JOYSTICK_FIFO",path.c_str(),1);
        writer=open(path.c_str(),O_RDWR|O_NONBLOCK|O_CLOEXEC);check(writer>=0,"FIFO open failed");
        for(int i=0;i<11;++i)send(writer,JS_EVENT_BUTTON|JS_EVENT_INIT,i,0);
        for(int i=0;i<8;++i)send(writer,JS_EVENT_AXIS|JS_EVENT_INIT,i,0);
        {
            d2::VelocitySettings settings;settings.joystick_expo={.5,.5,.5};
            Reader reader(path,settings);reader.wait_ready([]{return false;});reader.begin_control([]{return false;});
            send(writer,JS_EVENT_AXIS,1,-16384);
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
            check(std::abs(reader.take().sample.velocity[0]-.58)<.003,"Reader did not apply configured expo exactly once");
            send(writer,JS_EVENT_AXIS,1,-32767);
            // Old 16-slot drop-new queue fills here, while Latest keeps updating.
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            send(writer,JS_EVENT_AXIS,1,0);
            std::this_thread::sleep_for(std::chrono::milliseconds(40));
            const auto released=reader.take();
            check(!released.error&&released.sample.ready&&released.sample.neutral,"release lost behind old snapshots");
            check(released.sample.velocity==std::array<double,3>{},"release returned stale moving target");
            send(writer,JS_EVENT_BUTTON,0,1);send(writer,JS_EVENT_BUTTON,0,0);
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            check(reader.take().key=='0',"short button edge lost");
            // Held axes legitimately emit no new events; reader health stays valid.
            send(writer,JS_EVENT_AXIS,1,-32767);
            std::this_thread::sleep_for(std::chrono::milliseconds(150));
            check(!reader.fault()&&reader.take().sample.velocity[0]==2,"held stick treated as a radio timeout");
            close(writer);writer=-1;
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
            check(reader.fault()!=nullptr,"USB disconnect not detected");
        }
        unlink(path.c_str());rmdir(folder);
        std::cout<<"PASS actual Reader startup, backlog release, button edges, held input and disconnect\n";return 0;
    }catch(const std::exception& e) {
        if(writer>=0)close(writer);
        unlink(path.c_str());rmdir(folder);
        std::cerr<<e.what()<<'\n';return 1;
    }
}
