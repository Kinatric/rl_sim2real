// Test-only joydev ioctl adapter for a named FIFO. Never installed.
// It refuses to activate unless the actual process argv contains --simulate.
#include "../include/d2/literadio4_protocol.hpp"
#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dlfcn.h>
#include <linux/input.h>
#include <linux/joystick.h>
#include <sys/stat.h>
#include <thread>
#include <unistd.h>
namespace {
bool simulated() {
    static const bool value=[] {
        FILE* file=std::fopen("/proc/self/cmdline","rb");if(!file)return false;
        char data[8192]{};const size_t n=std::fread(data,1,sizeof(data)-1,file);std::fclose(file);
        for(size_t i=0;i<n;i+=std::strlen(data+i)+1)if(!std::strcmp(data+i,"--simulate"))return true;
        return false;
    }();return value;
}
bool fixture(int fd) {
    const char* path=std::getenv("D2_TEST_JOYSTICK_FIFO");
    if(!path||!simulated())return false;
    struct stat actual{},expected{};
    return !fstat(fd,&actual)&&!stat(path,&expected)&&S_ISFIFO(actual.st_mode)&&
           actual.st_dev==expected.st_dev&&actual.st_ino==expected.st_ino;
}
const auto began=std::chrono::steady_clock::now();
std::atomic<bool> stalled{false};
}
extern "C" int ioctl(int fd,unsigned long request,...) noexcept {
    va_list args;va_start(args,request);void* arg=va_arg(args,void*);va_end(args);
    if(fixture(fd)&&std::getenv("D2_TEST_LITERADIO4")) {
        if(request==HIDIOCGRAWINFO){*static_cast<hidraw_devinfo*>(arg)={BUS_BLUETOOTH,short(0xe502),short(0xbbab)};return 0;}
        if(request==HIDIOCGRAWNAME(128)){std::strcpy(static_cast<char*>(arg),"BETAFPV Joystick");return 0;}
        if(request==HIDIOCGRAWUNIQ(128)){std::strcpy(static_cast<char*>(arg),d2::literadio4::address);return 0;}
        if(request==HIDIOCGRDESCSIZE){*static_cast<int*>(arg)=d2::literadio4::descriptor.size();return 0;}
        if(request==HIDIOCGRDESC){auto* desc=static_cast<hidraw_report_descriptor*>(arg);desc->size=d2::literadio4::descriptor.size();
            std::memcpy(desc->value,d2::literadio4::descriptor.data(),desc->size);
            if(std::getenv("D2_TEST_BAD_DESCRIPTOR"))desc->value[0]^=1;
            return 0;}
    }
    if(fixture(fd)) {
        if(request==JSIOCGAXES){*static_cast<unsigned char*>(arg)=8;return 0;}
        if(request==JSIOCGBUTTONS){*static_cast<unsigned char*>(arg)=11;return 0;}
        if(request==JSIOCGNAME(128)){std::strcpy(static_cast<char*>(arg),"D2 software-only FIFO gamepad");return 0;}
        if(request==JSIOCGAXMAP){const unsigned char map[]{0,1,2,3,4,5,16,17};std::memcpy(arg,map,sizeof map);return 0;}
        if(request==JSIOCGBTNMAP){const unsigned short map[]{304,305,307,308,310,311,314,315,316,317,318};std::memcpy(arg,map,sizeof map);return 0;}
    }
    static auto original=reinterpret_cast<int(*)(int,unsigned long,...)>(dlsym(RTLD_NEXT,"ioctl"));
    return original(fd,request,arg);
}
extern "C" ssize_t read(int fd,void* data,size_t count) {
    if(fixture(fd)&&std::getenv("D2_TEST_STALL_READER")&&
       std::chrono::steady_clock::now()-began>std::chrono::seconds(3)&&!stalled.exchange(true))
        std::this_thread::sleep_for(std::chrono::milliseconds(350));
    static auto original=reinterpret_cast<ssize_t(*)(int,void*,size_t)>(dlsym(RTLD_NEXT,"read"));
    if(fixture(fd)&&std::getenv("D2_TEST_LITERADIO4"))count=std::min(count,size_t(20));
    return original(fd,data,count);
}
