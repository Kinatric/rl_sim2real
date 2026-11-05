#include "atom_imu/protocol.hpp"
#include <gtest/gtest.h>
#include <cmath>
#include <cstring>
#include <limits>
#include <fstream>
#include <cstdlib>
#include <iterator>
using namespace atom_imu;
static std::vector<uint8_t> frame(float w=1) {
  std::vector<uint8_t> b(64); b[0]=0xa5; b[1]=0x34; b[2]=0x12;
  float values[13]={w,0,0,0,1,2,3,0,0,1,0,0,0};
  for (int i=0;i<13;++i) {
    uint32_t bits; std::memcpy(&bits,&values[i],4);
    for(int k=0;k<4;++k) b[11+i*4+k]=uint8_t(bits>>(8*k));
  }
  b[63]=crc8(b.data(),63); return b;
}
TEST(Protocol, SplitJoinedAndGarbage) {
  Parser p; auto b=frame();
  uint8_t junk[]={1,2,3}; p.feed(junk,3);
  EXPECT_TRUE(p.feed(b.data(),7).empty());
  auto s=p.feed(b.data()+7,57); ASSERT_EQ(s.size(),1u);
  EXPECT_EQ(s[0].time_us,0x1234u); EXPECT_DOUBLE_EQ(s[0].gyro[2],3);
  auto joined=b; joined.insert(joined.end(),b.begin(),b.end());
  EXPECT_EQ(p.feed(joined.data(),joined.size()).size(),2u); EXPECT_EQ(p.pending(),0u);
}
TEST(Protocol, InvalidAndRecovery) {
  Parser p; auto bad=frame(); bad[20]^=1; auto good=frame();
  bad.insert(bad.end(),good.begin(),good.end());
  EXPECT_EQ(p.feed(bad.data(),bad.size()).size(),1u); EXPECT_GT(p.crc_errors,0u);
  for(float w: {0.f,2.f,std::numeric_limits<float>::quiet_NaN()}) {
    auto b=frame(w); EXPECT_TRUE(p.feed(b.data(),b.size()).empty());
  }
  EXPECT_EQ(p.invalid,3u);
  auto scaled=frame(1.05f); auto s=p.feed(scaled.data(),scaled.size());
  ASSERT_EQ(s.size(),1u); EXPECT_NEAR(s[0].q[0],1,1e-12);
}
TEST(Conversion, UnitsAndMounting) {
  Sample s; s.q={1,0,0,0}; s.gyro={1,0,0}; s.accel={1,0,0};
  auto a=transform(s,mount_quaternion({0,0,0}));
  EXPECT_NEAR(a.accel[0],9.80665,1e-10); EXPECT_EQ(a.q,s.q);
  auto b=transform(s,mount_quaternion({0,0,M_PI/2}));
  EXPECT_NEAR(b.gyro[0],0,1e-10); EXPECT_NEAR(b.gyro[1],1,1e-10);
  EXPECT_NEAR(b.accel[1],9.80665,1e-10);
  EXPECT_NEAR(b.q[0],std::sqrt(.5),1e-10); EXPECT_NEAR(b.q[3],-std::sqrt(.5),1e-10);
}
TEST(Time, WrapResetDuplicateAndDrift) {
  TimeMapper t; int64_t stamp;
  ASSERT_TRUE(t.map((uint64_t(1)<<40)-500,1000000000,stamp));
  ASSERT_TRUE(t.map(500,1001000000,stamp)); EXPECT_EQ(stamp,1001000000);
  EXPECT_FALSE(t.map(500,1002000000,stamp));
  EXPECT_FALSE(t.map(0,1003000000,stamp)); EXPECT_TRUE(t.clock_reset()); EXPECT_EQ(t.resets,1u);
  EXPECT_FALSE(t.map(1000,1004000000,stamp)); EXPECT_EQ(t.resets,1u);
  t.reset(); ASSERT_TRUE(t.map(0,2000000000,stamp));
  for(int i=1;i<=60000;++i) {
    auto host=2000000000LL+i*1000000LL;
    ASSERT_TRUE(t.map(i*999,host,stamp));
    EXPECT_LE(stamp,host); EXPECT_LT(host-stamp,200000);
  }
}
TEST(Protocol, RecordedAtomCapture) {
  const char* path=std::getenv("ATOM_CAPTURE_PATH");
  if(!path) GTEST_SKIP() << "Set ATOM_CAPTURE_PATH for hardware recording replay";
  std::ifstream input(path,std::ios::binary);
  ASSERT_TRUE(input.good());
  std::vector<uint8_t> b((std::istreambuf_iterator<char>(input)),{});
  Parser parser; size_t frames=0;
  for(size_t i=0;i<b.size();) {
    size_t n=std::min<size_t>(137,b.size()-i);
    auto samples=parser.feed(b.data()+i,n); i+=n; frames+=samples.size();
    for(const auto& s:samples) {
      EXPECT_GT(s.accel[2],0.9); EXPECT_LT(s.accel[2],1.1);
      EXPECT_GT(s.q[0],0.99);
    }
  }
  EXPECT_EQ(frames,10014u); EXPECT_EQ(parser.crc_errors,0u);
  EXPECT_EQ(parser.invalid,0u); EXPECT_EQ(parser.pending(),0u);
}
TEST(Time, PausedDeviceClockAndDuplicates) {
  TimeMapper t; int64_t stamp;
  ASSERT_TRUE(t.map(1000,1000000000,stamp));
  EXPECT_FALSE(t.map(1000,1500000000,stamp));
  ASSERT_TRUE(t.map(2000,1600000000,stamp));
  EXPECT_EQ(stamp,1001000000); EXPECT_EQ(t.resets,0u);
}
TEST(Time, BacklogCannotWalkForwardAndLargeForwardJumpRequiresReset) {
  TimeMapper t; int64_t stamp;
  ASSERT_TRUE(t.map(1000,1000000000,stamp));
  ASSERT_TRUE(t.map(2000,1010000000,stamp));
  EXPECT_EQ(stamp,1001000000);  // 9ms residual blocks forward correction.
  for(int i=3;i<1000;++i) {
    ASSERT_TRUE(t.map(i*1000,1008000000LL+i*1000000LL,stamp));
    EXPECT_EQ(stamp,999000000LL+i*1000000LL);
  }
  EXPECT_FALSE(t.map(21000000,22000000000LL,stamp));
  EXPECT_TRUE(t.clock_reset()); EXPECT_EQ(t.resets,1u);
}
TEST(Time, ForwardCorrectionUsesElapsedHostTimeAndCanBeFrozen) {
  TimeMapper t; int64_t stamp;
  ASSERT_TRUE(t.map(1000,1000000000,stamp));
  ASSERT_TRUE(t.map(2000,1001500000,stamp));
  EXPECT_EQ(stamp,1001003000);  // capped at 1.5ms * 2000ppm.
  ASSERT_TRUE(t.map(3000,1002500000,stamp,false));
  EXPECT_EQ(stamp,1002003000);
}
TEST(Time, ForwardCorrectionHonorsResidualAndGapBoundaries) {
  TimeMapper at_residual,over_residual,at_gap; int64_t stamp;
  ASSERT_TRUE(at_residual.map(1000,1000000000,stamp));
  ASSERT_TRUE(at_residual.map(2000,1003000000,stamp));
  EXPECT_EQ(stamp,1001006000);  // residual == 2ms is allowed, capped at 2000ppm.
  ASSERT_TRUE(over_residual.map(1000,1000000000,stamp));
  ASSERT_TRUE(over_residual.map(2000,1003000001,stamp));
  EXPECT_EQ(stamp,1001000000);
  ASSERT_TRUE(at_gap.map(1000,1000000000,stamp));
  ASSERT_TRUE(at_gap.map(20000,1020000000,stamp));
  EXPECT_EQ(stamp,1019000000);  // host interval == 20ms freezes correction.
}
TEST(Protocol, FixedStorageLatestHandlesUnboundedInput) {
  Parser p; Sample s; auto b=frame();
  for(int i=0;i<100000;++i) EXPECT_FALSE(p.feed_byte(0,s));
  EXPECT_EQ(p.discarded,100000u); EXPECT_EQ(p.pending(),0u);
  EXPECT_EQ(p.feed_latest(b.data(),17,s),0u);
  EXPECT_EQ(p.feed_latest(b.data()+17,47,s),1u);
  EXPECT_EQ(s.time_us,0x1234u); EXPECT_EQ(p.pending(),0u);
}
