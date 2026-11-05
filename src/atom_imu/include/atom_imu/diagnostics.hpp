// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "atom_imu/reader.hpp"
#include <sstream>
#include <string>

namespace atom_imu {
inline const char* receive_error_name(ReceiveError error) {
  switch(error) {
    case ReceiveError::none:return "none";
    case ReceiveError::poll_failed:return "poll_failed";
    case ReceiveError::invalid_fd:return "invalid_fd";
    case ReceiveError::hangup:return "hangup";
    case ReceiveError::poll_error:return "poll_error";
    case ReceiveError::read_failed:return "read_failed";
    case ReceiveError::device_clock_reset:return "device_clock_reset";
    case ReceiveError::realtime_setup:return "realtime_setup_failed";
  }
  return "unknown";
}
inline const char* read_status_name(ReadStatus status) {
  switch(status) {
    case ReadStatus::idle:return "idle";
    case ReadStatus::sample:return "sample";
    case ReadStatus::overrun:return "overrun";
    case ReadStatus::disconnected:return "disconnected";
    case ReadStatus::clock_reset:return "clock_reset";
    case ReadStatus::io_error:return "io_error";
  }
  return "unknown";
}
// Classification of first-sample progress, not a replacement for 20 ms health.
inline const char* startup_receive_state(const ReaderStats& stats) {
  const auto& d=stats.receive;
  if(d.error!=ReceiveError::none)return receive_error_name(d.error);
  if(d.first_sample_ns)return "sample_received";
  if(!d.raw_bytes)return "no_bytes";
  if(d.pending_frame_bytes || d.pending_read_bytes)return "partial_or_pending_frame";
  if(d.first_valid_frame_ns)return "valid_frame_not_published";
  if(stats.crc_errors || stats.invalid)return "rejected_frames";
  return "bytes_without_valid_frame";
}
// Allocates/formats only on the caller's background/logging thread. The reader
// publishes plain fixed-size snapshots and never invokes this function.
inline std::string receive_diagnostics_json(const ReaderStats& stats) {
  const auto& d=stats.receive; std::ostringstream out;
  out<<"{";
#define ATOM_DIAG_FIELD(name) out<<"\"" #name "\":"<<d.name<<",";
  ATOM_DIAG_FIELD(session_id) ATOM_DIAG_FIELD(open_started_ns)
  ATOM_DIAG_FIELD(first_byte_ns) ATOM_DIAG_FIELD(first_valid_frame_ns)
  ATOM_DIAG_FIELD(first_sample_ns) ATOM_DIAG_FIELD(last_byte_ns)
  ATOM_DIAG_FIELD(last_valid_frame_ns) ATOM_DIAG_FIELD(last_sample_ns)
  ATOM_DIAG_FIELD(stopped_ns) ATOM_DIAG_FIELD(last_device_us)
  ATOM_DIAG_FIELD(read_calls) ATOM_DIAG_FIELD(raw_bytes)
  ATOM_DIAG_FIELD(empty_reads) ATOM_DIAG_FIELD(would_block)
  ATOM_DIAG_FIELD(poll_calls) ATOM_DIAG_FIELD(poll_timeouts)
  ATOM_DIAG_FIELD(poll_interrupts) ATOM_DIAG_FIELD(read_interrupts)
  ATOM_DIAG_FIELD(pending_frame_bytes) ATOM_DIAG_FIELD(pending_read_bytes)
  ATOM_DIAG_FIELD(last_errno) ATOM_DIAG_FIELD(last_poll_revents)
#undef ATOM_DIAG_FIELD
  out<<"\"expected_frame_bytes\":64,\"last_status\":\""<<read_status_name(d.last_status)
     <<"\",\"error_reason\":\""<<receive_error_name(d.error)
     <<"\",\"startup_state\":\""<<startup_receive_state(stats)<<"\"}";
  return out.str();
}
inline std::string reader_statistics_json(const ReaderStats& stats) {
  std::ostringstream out;
  out<<"{\"valid\":"<<stats.valid<<",\"crc_errors\":"<<stats.crc_errors
     <<",\"invalid\":"<<stats.invalid<<",\"discarded\":"<<stats.discarded
     <<",\"duplicates\":"<<stats.duplicates<<",\"overruns\":"<<stats.overruns
     <<",\"clock_resets\":"<<stats.clock_resets<<",\"io_errors\":"<<stats.io_errors
     <<",\"receive\":"<<receive_diagnostics_json(stats)<<"}";
  return out.str();
}
} // namespace atom_imu
