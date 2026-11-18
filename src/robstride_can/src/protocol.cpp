// SPDX-License-Identifier: GPL-3.0-or-later
#include "robstride_can/protocol.hpp"
#include <cmath>
#include <cstring>
#include <stdexcept>

namespace robstride {
namespace {
uint16_t be16(const uint8_t* p) { return (uint16_t(p[0])<<8)|p[1]; }
uint32_t le32(const uint8_t* p) { return uint32_t(p[0])|(uint32_t(p[1])<<8)|(uint32_t(p[2])<<16)|(uint32_t(p[3])<<24); }
Frame base(uint8_t type,uint8_t motor,uint8_t host) {
  Frame f; f.id=(uint32_t(type)<<24)|(uint32_t(host)<<8)|motor; return f;
}
uint16_t encode(double x,double lo,double hi) {
  if(!std::isfinite(x)||x<lo||x>hi) throw std::invalid_argument("RS06 command outside wire range");
  return static_cast<uint16_t>((x-lo)*65535.0/(hi-lo));
}
double unpack(uint16_t x,double lo,double hi) { return x*(hi-lo)/65535.0+lo; }
void put16(uint8_t* p,uint16_t v) { p[0]=v>>8; p[1]=v&255; }
}
uint32_t float_bits(float v) {
  if(!std::isfinite(v)) throw std::invalid_argument("Non-finite parameter");
  uint32_t b; static_assert(sizeof v==sizeof b); std::memcpy(&b,&v,4); return b;
}
float bits_float(uint32_t b) { float v; std::memcpy(&v,&b,4); return v; }
Frame query_identity(uint8_t m,uint8_t h) { return base(0,m,h); }
Frame read_parameter(uint8_t m,uint8_t h,uint16_t i) {
  auto f=base(17,m,h); f.data[0]=i&255; f.data[1]=i>>8; return f;
}
Frame write_parameter(uint8_t m,uint8_t h,uint16_t i,uint32_t b) {
  // Only the temporary bench parameters are writable through this API.
  if(i!=0x7005&&i!=0x700B&&i!=0x7026&&i!=0x7028)
    throw std::invalid_argument("Parameter write is outside bench allowlist");
  auto f=read_parameter(m,h,i); f.id=(18u<<24)|(uint32_t(h)<<8)|m;
  for(int j=0;j<4;++j) f.data[4+j]=(b>>(8*j))&255;
  return f;
}
Frame enable(uint8_t m,uint8_t h) { return base(3,m,h); }
Frame stop(uint8_t m,uint8_t h) { return base(4,m,h); }
Frame read_version(uint8_t m,uint8_t h) { auto f=stop(m,h); f.data[1]=0xC4; return f; }
Frame reporting(uint8_t m,uint8_t h,bool on) {
  auto f=base(24,m,h); f.data={1,2,3,4,5,6,uint8_t(on),0}; return f;
}
Frame control(uint8_t m,const Command& c) {
  Frame f; f.id=(1u<<24)|(uint32_t(encode(c.torque,-T_MAX,T_MAX))<<8)|m;
  put16(&f.data[0],encode(c.position,-P_MAX,P_MAX));
  put16(&f.data[2],encode(c.velocity,-V_MAX,V_MAX));
  put16(&f.data[4],encode(c.kp,0,KP_MAX));
  put16(&f.data[6],encode(c.kd,0,KD_MAX)); return f;
}
Message decode(const Frame& f) {
  Message m;
  if(!f.extended||f.remote||f.error||f.size!=8||f.id>0x1FFFFFFF) return m;
  const unsigned type=f.id>>24;
  m.motor=(f.id>>8)&255; m.host=f.id&255;
  if(type==0 && m.host==0xFE) {
    m.kind=Kind::identity;
    // Preserve the UID bytes in wire order for human-readable comparison.
    for(auto b:f.data) m.uid=(m.uid<<8)|b;
  } else if(type==17) {
    m.kind=Kind::parameter; m.index=f.data[0]|(uint16_t(f.data[1])<<8);
    m.parameter_error=((f.id>>16)&255)!=0; m.bits=le32(&f.data[4]);
  } else if(type==2||type==24) {
    if(type==2&&f.data[0]==0&&f.data[1]==0xC4&&f.data[2]==0x56) {
      m.kind=Kind::version;
      for(int j=3;j<7;++j) m.bits=(m.bits<<8)|f.data[j];
      return m;
    }
    m.kind=Kind::feedback; m.flags=(f.id>>16)&63; m.mode=(f.id>>22)&3;
    m.position=unpack(be16(&f.data[0]),-P_MAX,P_MAX);
    m.velocity=unpack(be16(&f.data[2]),-V_MAX,V_MAX);
    m.torque=unpack(be16(&f.data[4]),-T_MAX,T_MAX);
    m.temperature=be16(&f.data[6])/10.0;
  } else if(type==21) {
    m.kind=Kind::fault; m.bits=le32(&f.data[0]); m.warning=le32(&f.data[4]);
  }
  return m;
}
bool position_window_fits(double origin,double excursion) {
  // The wire range is not a proven cyclic command coordinate. Never wrap targets.
  return std::isfinite(origin)&&std::isfinite(excursion)&&excursion>=0&&
         origin-excursion>=-P_MAX&&origin+excursion<=P_MAX;
}
}
