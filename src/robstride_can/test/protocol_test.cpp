// SPDX-License-Identifier: GPL-3.0-or-later
#include "robstride_can/protocol.hpp"
#include <gtest/gtest.h>
#include <limits>
#include <cmath>
using namespace robstride;
TEST(Protocol,GoldenFrames) {
  EXPECT_EQ(query_identity(1,0xFD).id,0x0000FD01u);
  EXPECT_EQ(enable(1,0xFD).id,0x0300FD01u);
  EXPECT_EQ(enable(127,0).id,0x0300007Fu);
  EXPECT_EQ(stop(127,0).id,0x0400007Fu);
  auto timeout=write_parameter(127,0,0x7028,2000);
  EXPECT_EQ(timeout.id,0x1200007Fu);
  EXPECT_EQ(timeout.data,(std::array<uint8_t,8>{0x28,0x70,0,0,0xD0,0x07,0,0}));
  auto f=read_parameter(0x7F,0xFD,0x701E);
  EXPECT_EQ(f.id,0x1100FD7Fu); EXPECT_EQ(f.data[0],0x1E); EXPECT_EQ(f.data[1],0x70);
  f=write_parameter(1,0xFD,0x700B,float_bits(1.f));
  EXPECT_EQ(f.id,0x1200FD01u); EXPECT_EQ(f.data[6],0x80); EXPECT_EQ(f.data[7],0x3F);
  f=control(1,{0,0,0,0,0}); EXPECT_EQ(f.id,0x017FFF01u);
  EXPECT_EQ(f.data,(std::array<uint8_t,8>{0x7F,0xFF,0x7F,0xFF,0,0,0,0}));
  f=stop(1,0xFD); EXPECT_EQ(f.id,0x0400FD01u);
  EXPECT_EQ(f.data,(std::array<uint8_t,8>{}));
}
TEST(Protocol,RS06FullScaleAndBadCommands) {
  auto f=control(7,{P_MAX,V_MAX,KP_MAX,KD_MAX,T_MAX});
  EXPECT_EQ(f.id,0x01FFFF07u); for(auto b:f.data) EXPECT_EQ(b,255);
  f=control(7,{-P_MAX,-V_MAX,0,0,-T_MAX});
  for(auto b:f.data) EXPECT_EQ(b,0);
  EXPECT_THROW(control(1,{0,0,5001,0,0}),std::invalid_argument);
  EXPECT_THROW(control(1,{0,0,0,101,0}),std::invalid_argument);
  EXPECT_THROW(control(1,{std::numeric_limits<double>::quiet_NaN(),0,0,0,0}),std::invalid_argument);
  EXPECT_THROW(float_bits(std::numeric_limits<float>::infinity()),std::invalid_argument);
  EXPECT_THROW(write_parameter(1,0xFD,0x7029,1),std::invalid_argument);
}
TEST(Protocol,FeedbackFlagsEndianAndVersion) {
  Frame f; f.id=(2u<<24)|(2u<<22)|(5u<<16)|(7u<<8)|0xFD;
  f.data={0x7F,0xFF,0x7F,0xFF,0x7F,0xFF,0x01,0x90};
  auto m=decode(f); EXPECT_EQ(m.kind,Kind::feedback); EXPECT_EQ(m.motor,7); EXPECT_EQ(m.host,0xFD);
  EXPECT_EQ(m.mode,2); EXPECT_EQ(m.flags,5); EXPECT_NEAR(m.position,0,.001);
  EXPECT_NEAR(m.velocity,0,.002); EXPECT_NEAR(m.torque,0,.001); EXPECT_EQ(m.temperature,40);
  f.data={0,0xC4,0x56,1,2,3,4,0}; m=decode(f);
  EXPECT_EQ(m.kind,Kind::version); EXPECT_EQ(m.bits,0x01020304u);
  f.extended=false; EXPECT_EQ(decode(f).kind,Kind::ignored);
  f.extended=true; f.remote=true; EXPECT_EQ(decode(f).kind,Kind::ignored);
  f.remote=false; f.error=true; EXPECT_EQ(decode(f).kind,Kind::ignored);
  f.error=false; f.size=7; EXPECT_EQ(decode(f).kind,Kind::ignored);
}
TEST(Protocol,ParameterIdentityAndFault) {
  Frame f; f.id=0x11007FFDu; f.data={0x1E,0x70,0,0,0,0,0xF0,0x41};
  auto m=decode(f); EXPECT_EQ(m.index,0x701E); EXPECT_EQ(bits_float(m.bits),30.f);
  f.id|=1u<<16; EXPECT_TRUE(decode(f).parameter_error);
  f.id=0x000001FE; f.data={1,2,3,4,5,6,7,8};
  EXPECT_EQ(decode(f).uid,0x0102030405060708ULL);
  f.id=0x150001FD; f.data={4,0,0,0,1,0,0,0};
  m=decode(f); EXPECT_EQ(m.bits,4u); EXPECT_EQ(m.warning,1u);
  EXPECT_TRUE(position_window_fits(0,.35));
  EXPECT_FALSE(position_window_fits(12.56,.35));
  EXPECT_FALSE(position_window_fits(-12.56,.35));
  EXPECT_FALSE(position_window_fits(0,-.1));
  EXPECT_FALSE(position_window_fits(std::numeric_limits<double>::quiet_NaN(),.35));
  EXPECT_THROW(control(1,{12.58,0,0,0,0}),std::invalid_argument);
}
