#include "d2/joystick.hpp"
#include <iostream>
#include <mutex>
#include <sys/stat.h>
using namespace d2::gamepad;
void check(bool ok,const char* text){if(!ok)throw std::runtime_error(text);}
void pause_ms(int ms){std::this_thread::sleep_for(std::chrono::milliseconds(ms));}
struct Fixture {
    char folder[64]="/tmp/d2-literadio-test.XXXXXX";
    std::string path;int writer=-1;std::mutex mutex;
    d2::literadio4::Report report{};
    std::atomic<bool> done{false},paused{false};std::thread thread;
    Fixture(){
        check(mkdtemp(folder),"mkdtemp");path=std::string(folder)+"/hid";
        check(!mkfifo(path.c_str(),0600),"mkfifo");writer=open(path.c_str(),O_RDWR|O_NONBLOCK|O_CLOEXEC);check(writer>=0,"open FIFO");
        setenv("D2_TEST_JOYSTICK_FIFO",path.c_str(),1);setenv("D2_TEST_LITERADIO4","1",1);
        report.axes={16384,16384,32767,16393,32767,16384,32767,0};
        thread=std::thread([this]{while(!done){if(!paused){
            unsigned char packet[20]{3};
            {std::lock_guard<std::mutex> guard(mutex);packet[1]=report.buttons&255;packet[2]=report.buttons>>8;
                for(unsigned i=0;i<8;++i){packet[3+2*i]=report.axes[i]&255;packet[4+2*i]=report.axes[i]>>8;}}
            const auto ignored=write(writer,packet,sizeof packet);(void)ignored;
        }pause_ms(4);}});
    }
    void axis(unsigned i,uint16_t value){std::lock_guard<std::mutex> guard(mutex);report.axes[i]=value;}
    void buttons(uint16_t value){std::lock_guard<std::mutex> guard(mutex);report.buttons=value;}
    void disconnect(){done=true;if(thread.joinable())thread.join();if(writer>=0){close(writer);writer=-1;}}
    ~Fixture(){disconnect();unlink(path.c_str());rmdir(folder);}
};
int main()try{
    {
        InputUseLock preview(true);bool rejected=false;
        try{InputUseLock control;}catch(...){rejected=true;}
        check(rejected,"control allowed while preview owns input");
    }
    {
        InputUseLock control;InputUseLock second_control;bool rejected=false;
        try{InputUseLock preview(true);}catch(...){rejected=true;}
        check(rejected,"preview allowed while controller/supervisor owns input");
    }
    {
        Fixture f;setenv("D2_TEST_BAD_DESCRIPTOR","1",1);bool rejected=false;
        try{Reader bad(f.path,{},"literadio4");}catch(...){rejected=true;}
        unsetenv("D2_TEST_BAD_DESCRIPTOR");check(rejected,"wrong descriptor accepted");
    }
    {
        Fixture f;f.axis(1,24000);d2::VelocitySettings settings;settings.joystick_expo={.5,.5,.5};Reader reader(f.path,settings,"literadio4");
        reader.wait_ready([]{return false;});reader.begin_control([]{return false;});
        auto initial=reader.take("Passive");check(initial.sample.ready&&!initial.sample.neutral&&!initial.error,"deflected stick blocked native startup or lost neutral state");
        f.axis(1,16384);
        pause_ms(160);check(!reader.take().error,"unchanged HID reports timed out");
        f.axis(1,24575);pause_ms(30);check(std::abs(reader.take().sample.velocity[0]-.58)<.003,"mapped target/expo");
        f.axis(1,32767);pause_ms(240);f.axis(1,16384);pause_ms(30);
        check(reader.take().sample.velocity==std::array<double,3>{},"release hidden behind old reports");
        f.axis(7,32767);pause_ms(30);check(reader.take("GetUp").key=='0',"raw SD stand edge lost");
        f.buttons(3);pause_ms(30);check(!reader.take("GetUp").key,"RL chord before Stand accepted");
        pause_ms(30);check(!reader.take("Stand").key,"held chord auto-entered at Stand");
        f.buttons(0);pause_ms(30);reader.take("Stand");f.buttons(2);pause_ms(20);f.buttons(3);pause_ms(25);
        check(reader.take("Stand").key=='1',"fresh SE+SF did not enter RL");
        f.buttons(0);pause_ms(20);reader.take("Stand");f.buttons(3);pause_ms(20);f.axis(3,32767);pause_ms(20);
        check(reader.take("Stand").key=='P',"damping did not override queued RL");
        check(reader.take("Passive").key=='P',"held damping missing on subsequent control tick");
        f.axis(7,0);pause_ms(20);f.axis(7,32767);pause_ms(20);
        check(reader.take("Passive").key=='P',"SD overrode held damping");
        f.axis(3,16393);pause_ms(25);check(!reader.take("Passive").key,"release resumed stand/RL");
        f.axis(7,0);pause_ms(20);check(reader.take("Passive").key=='9',"raw SD fall lost");
        f.paused=true;pause_ms(700);check(!reader.take("Stand").error,"700 ms gap must be tolerated");
        f.paused=false;pause_ms(30);check(!reader.take("Stand").error,"sub-threshold recovery latched a fault");
        f.paused=true;pause_ms(850);auto stale=reader.take("Stand");
        check(stale.error&&stale.sample.velocity==std::array<double,3>{}&&!stale.key,"silent link retained commands");
        check(stale.failure==Failure::report_timeout,"timeout not typed");
        f.paused=false;pause_ms(25);check(reader.take().error,"new reports cleared latched link fault");
        f.axis(3,32767);pause_ms(30);check(reader.take().key=='P',"fresh damping could not override timeout exit");
        f.disconnect();pause_ms(30);check(reader.take().failure==Failure::disconnected,"timeout masked later disconnect");
    }
    {
        Fixture f;Reader reader(f.path,{},"literadio4");reader.wait_ready([]{return false;});
        f.disconnect();pause_ms(30);check(reader.take().error,"disconnect not detected");
    }
    std::cout<<"PASS raw HID Reader identity, startup, backlog, Stand/chord gate, level damping, silence and unplug\n";
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}
