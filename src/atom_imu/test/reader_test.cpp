// SPDX-License-Identifier: Apache-2.0
#include "atom_imu/reader.hpp"
#include "atom_imu/diagnostics.hpp"
#include "atom_imu/serial.hpp"
#include <gtest/gtest.h>
#include <array>
#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <limits>
#include <poll.h>
#include <pty.h>
#include <time.h>
#include <unistd.h>
#include <vector>

using namespace atom_imu;
namespace {
thread_local bool count_allocations=false;
thread_local size_t allocation_count=0;
std::vector<uint8_t> frame(uint64_t us, float w=1.f) {
  std::vector<uint8_t> b(64); b[0]=0xa5;
  for(unsigned i=0;i<5;++i) b[1+i]=uint8_t(us>>(8*i));
  const float values[13]={w,0,0,0,1,2,3,0,0,1,0,0,0};
  for(unsigned i=0;i<13;++i) {
    uint32_t bits; std::memcpy(&bits,&values[i],4);
    for(unsigned k=0;k<4;++k) b[11+i*4+k]=uint8_t(bits>>(8*k));
  }
  b[63]=crc8(b.data(),63); return b;
}
struct Action {
  std::vector<uint8_t> bytes;
  int error{};
  int64_t elapsed{};
};
struct FakeIo {
  bool enabled{};
  int64_t now{1000000000};
  int poll_error{}, poll_result{1};
  size_t poll_error_at{};
  int64_t poll_elapsed{};
  short revents{POLLIN};
  std::vector<Action> actions;
  size_t next{}, calls{}, sleeps{}, polls{};
  int64_t sleep_ns{};
} fake;
struct ScopedFake {
  ScopedFake() { fake=FakeIo{}; fake.enabled=true; }
  ~ScopedFake() { fake.enabled=false; }
};
void next(std::vector<Action> actions, int64_t now) {
  fake.actions=std::move(actions); fake.next=0; fake.calls=0; fake.now=now;
}
struct Pty {
  int master{-1},slave{-1};
  Pty() {
    if (::openpty(&master,&slave,nullptr,nullptr,nullptr)<0) return;
    termios t{}; ::tcgetattr(slave,&t); ::cfmakeraw(&t);
    t.c_cc[VMIN]=0; t.c_cc[VTIME]=0; ::tcsetattr(slave,TCSANOW,&t);
    ::fcntl(slave,F_SETFL,::fcntl(slave,F_GETFL)|O_NONBLOCK);
  }
  ~Pty() { if(master>=0) ::close(master); if(slave>=0) ::close(slave); }
  void send(const std::vector<uint8_t>& bytes) {
    ASSERT_EQ(::write(master,bytes.data(),bytes.size()),ssize_t(bytes.size()));
  }
};
}  // namespace

// Link-time syscall wrappers keep the production Reader free of injection
// hooks. Disabled for actual PTY cases and all non-MONOTONIC clock reads.
extern "C" int __real_poll(pollfd*,nfds_t,int);
extern "C" ssize_t __real_read(int,void*,size_t);
extern "C" int __real___poll_chk(pollfd*,nfds_t,int,size_t);
extern "C" ssize_t __real___read_chk(int,void*,size_t,size_t);
extern "C" int __real_clock_gettime(clockid_t,timespec*);
extern "C" int __real_clock_nanosleep(clockid_t,int,const timespec*,timespec*);
extern "C" void* __real__Znwm(std::size_t);
extern "C" void* __real__Znam(std::size_t);
extern "C" void* __wrap__Znwm(std::size_t n) {
  if(count_allocations) ++allocation_count;
  return __real__Znwm(n);
}
extern "C" void* __wrap__Znam(std::size_t n) {
  if(count_allocations) ++allocation_count;
  return __real__Znam(n);
}
extern "C" int __wrap_poll(pollfd* f,nfds_t n,int timeout) {
  if (!fake.enabled) return __real_poll(f,n,timeout);
  ++fake.polls;
  fake.now+=fake.poll_elapsed;
  if (fake.poll_error && (!fake.poll_error_at || fake.polls==fake.poll_error_at))
    { errno=fake.poll_error; return -1; }
  if(n) f[0].revents=fake.revents;
  return fake.poll_result;
}
extern "C" ssize_t __wrap_read(int fd,void* out,size_t count) {
  if (!fake.enabled) return __real_read(fd,out,count);
  ++fake.calls;
  if(fake.next==fake.actions.size()) { errno=EAGAIN; return -1; }
  const auto& a=fake.actions[fake.next++]; fake.now+=a.elapsed;
  if(a.error) { errno=a.error; return -1; }
  if(a.bytes.size()>count) { errno=EINVAL; return -1; }
  std::memcpy(out,a.bytes.data(),a.bytes.size()); return ssize_t(a.bytes.size());
}
extern "C" int __wrap___poll_chk(pollfd* f,nfds_t n,int timeout,size_t available) {
  return fake.enabled?__wrap_poll(f,n,timeout):__real___poll_chk(f,n,timeout,available);
}
extern "C" ssize_t __wrap___read_chk(int fd,void* out,size_t count,size_t available) {
  return fake.enabled?__wrap_read(fd,out,count):__real___read_chk(fd,out,count,available);
}
extern "C" int __wrap_clock_gettime(clockid_t id,timespec* out) {
  if (!fake.enabled || id!=CLOCK_MONOTONIC) return __real_clock_gettime(id,out);
  out->tv_sec=fake.now/1000000000; out->tv_nsec=fake.now%1000000000; return 0;
}
extern "C" int __wrap_clock_nanosleep(clockid_t id,int flags,const timespec* t,timespec* r) {
  if (!fake.enabled) return __real_clock_nanosleep(id,flags,t,r);
  const int64_t target=int64_t(t->tv_sec)*1000000000+t->tv_nsec;
  ++fake.sleeps; fake.sleep_ns+=target-fake.now; fake.now=target; return 0;
}

TEST(Reader, LatestCompleteSampleHasOriginalReceiptAndSequence) {
  ScopedFake scoped; Reader r;
  next({{frame(1000),0,100000},{frame(1500),0,100000}},1000000000);
  auto a=r.read_once(10);
  ASSERT_EQ(a.status,ReadStatus::sample); EXPECT_EQ(a.value.sample.time_us,1500u);
  EXPECT_EQ(a.value.receipt_ns,1000200000); EXPECT_EQ(a.value.stamp_ns,1000200000);
  EXPECT_EQ(a.value.sequence,1u); EXPECT_EQ(r.stats().valid,2u);
  next({{frame(2500),0,0}},1001200000);
  auto b=r.read_once(10); EXPECT_EQ(b.value.sequence,2u);
}
TEST(Reader, DuplicateBadCrcAndNonfiniteNeverPublish) {
  ScopedFake scoped; Reader r; next({{frame(1000),0,0}},1000000000);
  ASSERT_EQ(r.read_once(10).status,ReadStatus::sample);
  auto bad=frame(2000); bad[17]^=1;
  next({{frame(1000),0,0},{bad,0,0},{frame(3000,std::numeric_limits<float>::quiet_NaN()),0,0}},1005000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::idle);
  auto stats=r.stats(); EXPECT_EQ(stats.duplicates,1u); EXPECT_GT(stats.crc_errors,0u);
  EXPECT_EQ(stats.invalid,1u);
}
TEST(Reader, PollInterruptedIsIdleWithoutIoFailure) {
  ScopedFake scoped; Reader r; fake.poll_error=EINTR;
  const auto a=r.read_once(10); EXPECT_EQ(a.status,ReadStatus::idle);
  EXPECT_EQ(a.error,EINTR); EXPECT_EQ(r.stats().io_errors,0u); EXPECT_EQ(fake.calls,0u);
}
TEST(Reader, ReadInterruptedCanRecoverWithinBudget) {
  ScopedFake scoped; Reader r; next({{{},EINTR,0},{frame(1000),0,0}},1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::sample); EXPECT_EQ(r.stats().io_errors,0u);
}
TEST(Reader, RepeatedInterruptsAreBoundedAndReallyBlock) {
  ScopedFake scoped; Reader r;
  next(std::vector<Action>(16,Action{{},EINTR,0}),1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::overrun); EXPECT_EQ(fake.calls,16u);
  EXPECT_EQ(fake.sleeps,1u); EXPECT_EQ(fake.sleep_ns,1000000); EXPECT_EQ(r.stats().overruns,1u);
}
TEST(Reader, ReadCountBudgetDiscardsCandidateAndKeepsPartial) {
  ScopedFake scoped; Reader r; std::vector<Action> actions;
  auto tail=frame(17000);
  for(unsigned i=1;i<=15;++i) actions.push_back({frame(i*1000),0,0});
  actions.push_back({std::vector<uint8_t>(tail.begin(),tail.begin()+17),0,0});
  next(std::move(actions),1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::overrun); EXPECT_EQ(fake.sleeps,1u);
  next({{std::vector<uint8_t>(tail.begin()+17,tail.end()),0,0}},1001000000);
  const auto a=r.read_once(10); ASSERT_EQ(a.status,ReadStatus::sample);
  EXPECT_EQ(a.value.sample.time_us,17000u); EXPECT_EQ(a.value.sequence,1u);
}
TEST(Reader, TimeBudgetRetainsUnparsedReadAndItsReceipt) {
  ScopedFake scoped; Reader r;
  next({{frame(1000),0,1000000}},1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::overrun);
  EXPECT_EQ(r.stats().valid,0u); EXPECT_EQ(fake.sleep_ns,1000000);
  // The preserved bytes must not get the second call's receipt timestamp.
  next({},1003000000);
  const auto a=r.read_once(10); ASSERT_EQ(a.status,ReadStatus::sample);
  EXPECT_EQ(a.value.receipt_ns,1001000000); EXPECT_EQ(a.value.stamp_ns,1001000000);
}
TEST(Reader, DrainedReadPastTimeBudgetDoesNotCommit) {
  ScopedFake scoped; Reader r;
  next({{frame(1000),0,0},{{},EAGAIN,1000000}},1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::overrun); EXPECT_EQ(fake.sleep_ns,1000000);
}
TEST(Reader, ZeroReadWithRawVminIsDrainedNotDisconnect) {
  ScopedFake scoped; Reader r; next({{frame(1000),0,0},{{},0,0}},1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::sample); EXPECT_EQ(r.stats().io_errors,0u);
}
TEST(Reader, InterruptedZeroReadHangupCheckDoesNotCommit) {
  ScopedFake scoped; Reader r; fake.poll_error=EINTR; fake.poll_error_at=2;
  next({{frame(1000),0,0},{{},0,0}},1000000000);
  const auto a=r.read_once(10); EXPECT_EQ(a.status,ReadStatus::idle); EXPECT_EQ(a.error,EINTR);
}
TEST(Reader, TimeBudgetIncludesZeroReadHangupCheck) {
  ScopedFake scoped; Reader r; fake.poll_elapsed=1000000;
  next({{frame(1000),0,0},{{},0,0}},1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::overrun); EXPECT_EQ(fake.sleep_ns,1000000);
}
TEST(Reader, HardErrorsAndHangupsAreExplicit) {
  ScopedFake scoped; Reader r;
  next({{{},EIO,0}},1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::disconnected);
  next({{{},EBADF,0}},1000000000);
  auto a=r.read_once(10); EXPECT_EQ(a.status,ReadStatus::io_error); EXPECT_EQ(a.error,EBADF);
  fake.revents=POLLHUP|POLLIN;
  EXPECT_EQ(r.read_once(10).status,ReadStatus::disconnected); EXPECT_EQ(r.stats().io_errors,3u);
}
TEST(Reader, ClockWrapWorksButResetLatchesUntilExplicitReset) {
  ScopedFake scoped; Reader r;
  next({{frame((uint64_t(1)<<40)-500),0,0}},1000000000);
  ASSERT_EQ(r.read_once(10).status,ReadStatus::sample);
  next({{frame(500),0,0}},1001000000);
  auto a=r.read_once(10); ASSERT_EQ(a.status,ReadStatus::sample); EXPECT_EQ(a.value.stamp_ns,1001000000);
  next({{frame(0),0,0}},1002000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::clock_reset);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::clock_reset); EXPECT_EQ(r.stats().clock_resets,1u);
  r.reset(); next({{frame(1000),0,0}},1003000000);
  a=r.read_once(10); ASSERT_EQ(a.status,ReadStatus::sample); EXPECT_EQ(a.value.sequence,3u);
  EXPECT_EQ(r.stats().clock_resets,1u);
}
TEST(Reader, ResetInsideSingleDrainCannotBeHiddenByLatestFrame) {
  ScopedFake scoped; Reader r;
  next({{frame(10000),0,0},{frame(500),0,0},{frame(20000),0,0}},1000000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::clock_reset);
}
TEST(Reader, LargeForwardClockJumpCannotBecomeFreshByClamping) {
  ScopedFake scoped; Reader r; next({{frame(1000),0,0}},1000000000);
  ASSERT_EQ(r.read_once(10).status,ReadStatus::sample);
  next({{frame(11001000),0,0}},1001000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::clock_reset);
}
TEST(Reader, FixedParserAndReceivingPathDoNotAllocate) {
  ScopedFake scoped; Reader r; Parser p; Sample sample; const auto b=frame(1000);
  next({{b,0,0}},1000000000);
  allocation_count=0; count_allocations=true;
  const auto legacy=p.feed(b.data(),b.size());
  count_allocations=false;
  ASSERT_EQ(legacy.size(),1u); ASSERT_GT(allocation_count,0u); // Verify the hook itself.
  allocation_count=0; count_allocations=true;
  const auto parsed=p.feed_latest(b.data(),b.size(),sample);
  const auto a=r.read_once(10);
  count_allocations=false;
  EXPECT_EQ(parsed,1u); EXPECT_EQ(a.status,ReadStatus::sample);
  EXPECT_EQ(allocation_count,0u);
}
TEST(Reader, LongSilenceCannotReanchorOldSamples) {
  ScopedFake scoped; Reader r; next({{frame(1000),0,0}},1000000000);
  ASSERT_EQ(r.read_once(10).status,ReadStatus::sample);
  next({{frame(2000),0,0}},1600000000);
  const auto a=r.read_once(10); ASSERT_EQ(a.status,ReadStatus::sample);
  EXPECT_EQ(a.value.stamp_ns,1001000000); EXPECT_EQ(a.value.receipt_ns,1600000000);
  EXPECT_GT(a.value.receipt_ns-a.value.stamp_ns,20000000);
}
TEST(Reader, OverrunFreezesFollowingForwardCorrection) {
  ScopedFake scoped; Reader r; next({{frame(1000),0,0}},1000000000);
  ASSERT_EQ(r.read_once(10).status,ReadStatus::sample);
  next(std::vector<Action>(16,Action{{},EINTR,0}),1001000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::overrun);
  next({{frame(3000),0,0}},1002500000);
  const auto a=r.read_once(10); ASSERT_EQ(a.status,ReadStatus::sample);
  EXPECT_EQ(a.value.stamp_ns,1002000000);
}
TEST(ReaderPty, ProductionPathHandlesSplitJoinedBadFramesAndNoData) {
  Pty p; ASSERT_GE(p.slave,0); Reader r; const auto a=frame(1000);
  p.send(std::vector<uint8_t>(a.begin(),a.begin()+7));
  EXPECT_EQ(r.read_once(p.slave,20).status,ReadStatus::idle);
  auto bytes=std::vector<uint8_t>(a.begin()+7,a.end());
  auto bad=frame(2000); bad[16]^=1; bytes.insert(bytes.end(),bad.begin(),bad.end());
  const auto b=frame(3000); bytes.insert(bytes.end(),b.begin(),b.end()); p.send(bytes);
  const auto result=r.read_once(p.slave,20); ASSERT_EQ(result.status,ReadStatus::sample);
  EXPECT_EQ(result.value.sample.time_us,3000u); EXPECT_EQ(result.value.sequence,1u);
  EXPECT_GT(r.stats().crc_errors,0u); EXPECT_EQ(r.read_once(p.slave,0).status,ReadStatus::idle);
}
TEST(ReaderPty, ProductionPathDetectsClosedMaster) {
  Pty p; ASSERT_GE(p.slave,0); Reader r; ::close(p.master); p.master=-1;
  EXPECT_EQ(r.read_once(p.slave,20).status,ReadStatus::disconnected);
}
TEST(ReaderPty, SerialOpenIsExclusiveAndUsesRealReader) {
  Pty p; ASSERT_GE(p.slave,0); char name[128]{};
  ASSERT_EQ(::ttyname_r(p.slave,name,sizeof(name)),0); ::close(p.slave); p.slave=-1;
  Serial serial; ASSERT_NO_THROW(serial.open(name,1000000));
  Serial second; EXPECT_ANY_THROW(second.open(name,1000000));
  Reader reader; p.send(frame(1000));
  EXPECT_EQ(reader.read_once(serial.fd(),20).status,ReadStatus::sample);
}

TEST(ReaderDiagnostics, SilenceAndDelayedSplitFrameHaveDifferentEvidence) {
  ScopedFake scoped; Reader r; r.begin_session(7,900000000);
  fake.poll_result=0; fake.now=1000000000;
  EXPECT_EQ(r.read_once(10).status,ReadStatus::idle);
  auto s=r.stats(); EXPECT_EQ(s.receive.raw_bytes,0u);
  EXPECT_EQ(s.receive.poll_timeouts,1u); EXPECT_EQ(s.receive.first_byte_ns,0);
  EXPECT_STREQ(startup_receive_state(s),"no_bytes");
  fake.poll_result=1; const auto bytes=frame(1000);
  next({{std::vector<uint8_t>(bytes.begin(),bytes.begin()+17),0,0}},1200000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::idle);
  s=r.stats(); EXPECT_EQ(s.receive.raw_bytes,17u); EXPECT_EQ(s.receive.pending_frame_bytes,17u);
  EXPECT_EQ(s.receive.first_byte_ns,1200000000); EXPECT_EQ(s.receive.first_valid_frame_ns,0);
  EXPECT_STREQ(startup_receive_state(s),"partial_or_pending_frame");
  next({{std::vector<uint8_t>(bytes.begin()+17,bytes.end()),0,0}},1300000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::sample);
  s=r.stats(); EXPECT_EQ(s.receive.session_id,7u); EXPECT_EQ(s.receive.open_started_ns,900000000);
  EXPECT_EQ(s.receive.raw_bytes,64u); EXPECT_EQ(s.receive.first_byte_ns,1200000000);
  EXPECT_EQ(s.receive.first_valid_frame_ns,1300000000); EXPECT_EQ(s.receive.first_sample_ns,1300000000);
  EXPECT_EQ(s.receive.pending_frame_bytes,0u); EXPECT_EQ(s.receive.would_block,2u);
}
TEST(ReaderDiagnostics, RejectedAndDuplicateFramesDoNotRefreshPublishedTime) {
  ScopedFake scoped; Reader r; auto bad=frame(1000);bad.back()^=1;
  next({{bad,0,0}},1000000000); EXPECT_EQ(r.read_once(10).status,ReadStatus::idle);
  EXPECT_GT(r.stats().crc_errors,0u); EXPECT_EQ(r.stats().receive.first_valid_frame_ns,0);
  EXPECT_GT(r.stats().receive.raw_bytes,0u);
  next({{frame(2000),0,0}},1100000000); ASSERT_EQ(r.read_once(10).status,ReadStatus::sample);
  next({{frame(2000),0,0}},1200000000); EXPECT_EQ(r.read_once(10).status,ReadStatus::idle);
  const auto s=r.stats(); EXPECT_EQ(s.duplicates,1u);
  EXPECT_EQ(s.receive.last_valid_frame_ns,1200000000); EXPECT_EQ(s.receive.last_sample_ns,1100000000);
  EXPECT_EQ(s.receive.first_sample_ns,1100000000);
}
TEST(ReaderDiagnostics, EmptyReadWouldBlockInterruptAndHardErrorAreDistinct) {
  ScopedFake scoped; Reader r;
  next({{{},EINTR,0},{{},0,0}},1000000000); r.read_once(10);
  next({},1001000000);r.read_once(10);
  next({{{},EIO,0}},1002000000);r.read_once(10);
  const auto s=r.stats();EXPECT_EQ(s.receive.empty_reads,1u);EXPECT_EQ(s.receive.would_block,1u);
  EXPECT_EQ(s.receive.read_interrupts,1u);EXPECT_EQ(s.receive.read_calls,4u);
  EXPECT_EQ(s.receive.last_errno,EIO);EXPECT_EQ(s.receive.error,ReceiveError::read_failed);
  EXPECT_EQ(s.receive.last_status,ReadStatus::disconnected);
}
TEST(ReaderDiagnostics, NewSessionClearsPartialFrameClocksAndPublishedEvidence) {
  ScopedFake scoped; Reader r;r.begin_session(1,900000000);
  next({{frame(1000),0,0}},1000000000);ASSERT_EQ(r.read_once(10).status,ReadStatus::sample);
  const auto b=frame(2000);next({{std::vector<uint8_t>(b.begin(),b.begin()+7),0,0}},1001000000);r.read_once(10);
  r.begin_session(2,2000000000);
  auto s=r.stats();EXPECT_EQ(s.valid,0u);EXPECT_EQ(s.receive.raw_bytes,0u);
  EXPECT_EQ(s.receive.first_sample_ns,0);EXPECT_EQ(s.receive.pending_frame_bytes,0u);
  next({{std::vector<uint8_t>(b.begin()+7,b.end()),0,0}},2001000000);
  EXPECT_EQ(r.read_once(10).status,ReadStatus::idle);
  next({{frame(10),0,0}},2002000000);
  const auto result=r.read_once(10);ASSERT_EQ(result.status,ReadStatus::sample);
  EXPECT_EQ(result.value.sequence,1u);EXPECT_EQ(r.stats().receive.session_id,2u);
}
TEST(ReaderDiagnostics, PollHangupRetainsExplicitCauseAndPendingBytes) {
  ScopedFake scoped; Reader r;const auto b=frame(1000);
  next({{std::vector<uint8_t>(b.begin(),b.begin()+7),0,0}},1000000000);r.read_once(10);
  fake.revents=POLLHUP;EXPECT_EQ(r.read_once(10).status,ReadStatus::disconnected);
  auto s=r.stats();EXPECT_EQ(s.receive.error,ReceiveError::hangup);
  EXPECT_EQ(s.receive.last_poll_revents,POLLHUP);EXPECT_EQ(s.receive.pending_frame_bytes,7u);
  EXPECT_NE(reader_statistics_json(s).find("\"error_reason\":\"hangup\""),std::string::npos);
}
