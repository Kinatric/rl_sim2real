#pragma once
// LiteRadio 4 raw HID identity and wire protocol. No robot or velocity dependency.
#include <array>
#include <cctype>
#include <cstdint>
#include <cstring>
#include <linux/hidraw.h>
#include <linux/input.h>
#include <stdexcept>
#include <string>
#include <sys/ioctl.h>

namespace d2::literadio4 {
inline constexpr const char* device="/dev/input/d2-literadio4";
inline constexpr const char* address="28:05:a5:cd:24:d6";
inline constexpr int64_t report_timeout_ns=800'000'000;
inline constexpr std::array<unsigned char,84> descriptor{
    0x05,0x01,0x09,0x04,0xa1,0x01,0x85,0x03,0x05,0x09,0x15,0x00,0x25,0x01,0x75,0x01,
    0x19,0x01,0x29,0x10,0x95,0x10,0x81,0x02,0x05,0x01,0x09,0x01,0x16,0x00,0x00,0x26,
    0xff,0x7f,0x75,0x10,0x95,0x08,0xa1,0x00,0x09,0x30,0x09,0x31,0x09,0x32,0x09,0x35,
    0x09,0x33,0x09,0x34,0x09,0x36,0x09,0x36,0x81,0x02,0xc0,0xa1,0x00,0x05,0x01,0x09,
    0x39,0x15,0x01,0x25,0x08,0x35,0x00,0x46,0x3b,0x01,0x65,0x12,0x75,0x08,0x95,0x01,
    0x81,0x42,0xc0,0xc0};
struct Report {
    std::array<uint16_t,8> axes{};
    uint16_t buttons=0;
    bool damping() const {return axes[3]==32767;}
    bool stand() const {return axes[7]==32767;}
    bool sa() const {return axes[2]==32767;}
};
inline Report decode(const unsigned char* data,size_t size) {
    if(size!=20||data[0]!=3)throw std::runtime_error("Invalid LiteRadio 4 report length/ID");
    Report r;r.buttons=unsigned(data[1])|(unsigned(data[2])<<8);
    for(size_t i=0;i<8;++i) {
        r.axes[i]=unsigned(data[3+2*i])|(unsigned(data[4+2*i])<<8);
        if(r.axes[i]>32767)throw std::runtime_error("LiteRadio 4 axis out of range");
    }
    for(unsigned i:{2U,7U})if(r.axes[i]!=0&&r.axes[i]!=32767)
        throw std::runtime_error("Invalid LiteRadio 4 SA/SD switch position");
    return r;
}
inline void validate_device(int fd) {
    hidraw_devinfo info{};char name[128]{},uniq[128]{};int size=0;
    if(ioctl(fd,HIDIOCGRAWINFO,&info)<0||ioctl(fd,HIDIOCGRAWNAME(sizeof name),name)<0||
       ioctl(fd,HIDIOCGRAWUNIQ(sizeof uniq),uniq)<0||ioctl(fd,HIDIOCGRDESCSIZE,&size)<0)
        throw std::runtime_error("Cannot identify LiteRadio 4 raw HID");
    name[sizeof name-1]=0;uniq[sizeof uniq-1]=0;
    for(char& ch:uniq)ch=char(std::tolower(static_cast<unsigned char>(ch)));
    if(info.bustype!=BUS_BLUETOOTH||uint16_t(info.vendor)!=0xe502||uint16_t(info.product)!=0xbbab||
       std::string(name)!="BETAFPV Joystick"||std::string(uniq)!=address||size!=int(descriptor.size()))
        throw std::runtime_error("Raw HID is not the paired LiteRadio 4");
    hidraw_report_descriptor desc{};desc.size=size;
    if(ioctl(fd,HIDIOCGRDESC,&desc)<0||desc.size!=descriptor.size()||
       std::memcmp(desc.value,descriptor.data(),descriptor.size()))
        throw std::runtime_error("LiteRadio 4 HID descriptor changed");
}
} // namespace d2::literadio4
