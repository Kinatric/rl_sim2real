// SPDX-License-Identifier: Apache-2.0
#include "atom_imu/reader.hpp"
#include <cerrno>
#include <poll.h>
#include <time.h>
#include <unistd.h>

namespace atom_imu {
namespace {
int64_t mono_ns() {
  timespec t{};
  ::clock_gettime(CLOCK_MONOTONIC, &t);
  return int64_t(t.tv_sec)*1000000000 + t.tv_nsec;
}
void backoff() {
  const int64_t deadline=mono_ns()+1000000;
  timespec t{time_t(deadline/1000000000),long(deadline%1000000000)};
  // Actual blocking is required under FIFO; sched_yield is insufficient.
  while (::clock_nanosleep(CLOCK_MONOTONIC,TIMER_ABSTIME,&t,nullptr)==EINTR) {}
}
}  // namespace

ReaderStats Reader::stats() const {
  ReaderStats result{parser_.valid, parser_.crc_errors, parser_.invalid, parser_.discarded,
                     duplicates_, overruns_, resets_, errors_, diagnostics_};
  result.receive.pending_frame_bytes=parser_.pending();
  result.receive.pending_read_bytes=read_pending_;
  return result;
}
void Reader::begin_session(uint64_t session_id, int64_t open_started_ns) {
  *this=Reader{};
  diagnostics_.session_id=session_id;
  diagnostics_.open_started_ns=open_started_ns;
}
void Reader::reset() {
  parser_.reset(); mapper_.reset(); read_pending_=0;
  seen_device_=false; reset_latched_=false; freeze_next_=false;
  diagnostics_.error=ReceiveError::none; diagnostics_.last_errno=0;
  diagnostics_.last_status=ReadStatus::idle;
}
ReadResult Reader::read_once(int fd, int timeout_ms) {
  if (!diagnostics_.open_started_ns) begin_session(1,mono_ns());
  const auto result=read_impl(fd,timeout_ms);
  diagnostics_.last_status=result.status;
  return result;
}
ReadResult Reader::read_impl(int fd, int timeout_ms) {
  if (reset_latched_) return {ReadStatus::clock_reset,{},0};
  auto failure=[&](ReadStatus status, int error, ReceiveError cause) {
    diagnostics_.last_errno=error; diagnostics_.error=cause;
    ++errors_; return ReadResult{status,{},error};
  };
  if (!read_pending_) {
    pollfd p{fd,POLLIN,0};
    ++diagnostics_.poll_calls;
    const int ready=::poll(&p,1,timeout_ms);
    diagnostics_.last_poll_revents=p.revents;
    if (ready<0) {
      const int error=errno;
      if (error==EINTR) { ++diagnostics_.poll_interrupts; return {ReadStatus::idle,{},EINTR}; }
      return failure(ReadStatus::io_error,error,ReceiveError::poll_failed);
    }
    if (!ready) { ++diagnostics_.poll_timeouts; return {}; }
    if (p.revents&POLLNVAL) return failure(ReadStatus::io_error,EBADF,ReceiveError::invalid_fd);
    if (p.revents&POLLHUP) return failure(ReadStatus::disconnected,0,ReceiveError::hangup);
    if (p.revents&POLLERR) return failure(ReadStatus::io_error,EIO,ReceiveError::poll_error);
    if (!(p.revents&POLLIN)) return {};
  }
  const int64_t started=mono_ns();
  auto overrun=[&]() {
    ++overruns_; freeze_next_=true; backoff();
    return ReadResult{ReadStatus::overrun,{},0};
  };
  TimedSample candidate{};
  bool have_candidate=false;
  unsigned reads=0;
  for (;;) {
    if (mono_ns()-started>=1000000) return overrun();
    if (read_pending_) {
      Sample sample;
      for (size_t i=0; i<read_pending_; ++i) {
        if (!parser_.feed_byte(read_buffer_[i],sample)) continue;
        diagnostics_.last_valid_frame_ns=mono_ns();
        if (!diagnostics_.first_valid_frame_ns)
          diagnostics_.first_valid_frame_ns=diagnostics_.last_valid_frame_ns;
        diagnostics_.last_device_us=sample.time_us;
        constexpr uint64_t mask=(uint64_t(1)<<40)-1;
        const uint64_t delta=(sample.time_us-last_device_)&mask;
        if (seen_device_ && !delta) { ++duplicates_; continue; }
        if (seen_device_ && (delta>(uint64_t(1)<<39) || delta>10000000)) {
          ++resets_; reset_latched_=true; read_pending_=0;
          diagnostics_.error=ReceiveError::device_clock_reset;
          return {ReadStatus::clock_reset,{},0};
        }
        seen_device_=true; last_device_=sample.time_us;
        candidate.sample=sample; candidate.receipt_ns=read_receipt_;
        have_candidate=true;
      }
      read_pending_=0;
      if (mono_ns()-started>=1000000) return overrun();
    }
    if (reads>=16) return overrun();
    ++reads;
    ++diagnostics_.read_calls;
    const ssize_t n=::read(fd,read_buffer_.data(),read_buffer_.size());
    const int error=n<0 ? errno : 0;
    const int64_t receipt=mono_ns();
    if (n>0) {
      diagnostics_.raw_bytes+=uint64_t(n); diagnostics_.last_byte_ns=receipt;
      if (!diagnostics_.first_byte_ns) diagnostics_.first_byte_ns=receipt;
      read_pending_=size_t(n); read_receipt_=receipt;
      // If preempted in read(), retain its bytes and timestamp for next call.
      if (receipt-started>=1000000) return overrun();
      continue;
    }
    if (n==0) ++diagnostics_.empty_reads;
    if (n<0 && (error==EAGAIN || error==EWOULDBLOCK)) ++diagnostics_.would_block;
    if (n<0 && error==EINTR) { ++diagnostics_.read_interrupts; continue; }
    if (n<0 && error!=EAGAIN && error!=EWOULDBLOCK)
      return failure(error==EIO || error==ENODEV ? ReadStatus::disconnected : ReadStatus::io_error,error,ReceiveError::read_failed);
    if (receipt-started>=1000000) return overrun();
    // VMIN=VTIME=0 permits read()==0 for an empty tty. Distinguish a hangup
    // before treating that as queue-drained; do not publish on a dead fd.
    if (n==0) {
      pollfd p{fd,POLLIN,0};
      ++diagnostics_.poll_calls;
      const int ready=::poll(&p,1,0);
      diagnostics_.last_poll_revents=p.revents;
      if (ready<0) {
        const int poll_error=errno;
        if (poll_error==EINTR) { ++diagnostics_.poll_interrupts; return {ReadStatus::idle,{},EINTR}; }
        return failure(ReadStatus::io_error,poll_error,ReceiveError::poll_failed);
      }
      if (ready>0 && (p.revents&POLLHUP)) return failure(ReadStatus::disconnected,0,ReceiveError::hangup);
      if (ready>0 && (p.revents&(POLLERR|POLLNVAL)))
        return failure(ReadStatus::io_error,(p.revents&POLLNVAL)?EBADF:EIO,
                       (p.revents&POLLNVAL)?ReceiveError::invalid_fd:ReceiveError::poll_error);
    }
    if (mono_ns()-started>=1000000) return overrun();
    if (!have_candidate) return {};
    if (!mapper_.map(candidate.sample.time_us,candidate.receipt_ns,candidate.stamp_ns,!freeze_next_)) {
      if (mapper_.clock_reset()) {
        ++resets_; reset_latched_=true; diagnostics_.error=ReceiveError::device_clock_reset;
        return {ReadStatus::clock_reset,{},0};
      }
      ++duplicates_; return {};
    }
    freeze_next_=false;
    candidate.sequence=++sequence_;
    diagnostics_.last_sample_ns=mono_ns();
    if (!diagnostics_.first_sample_ns) diagnostics_.first_sample_ns=diagnostics_.last_sample_ns;
    return {ReadStatus::sample,candidate,0};
  }
}
}  // namespace atom_imu
