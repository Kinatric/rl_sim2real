// SPDX-License-Identifier: Apache-2.0
#pragma once
#include "atom_imu/protocol.hpp"

namespace atom_imu {
enum class ReadStatus { idle, sample, overrun, disconnected, clock_reset, io_error };
enum class ReceiveError { none, poll_failed, invalid_fd, hangup, poll_error,
                          read_failed, device_clock_reset, realtime_setup };
struct ReceiveDiagnostics {
  uint64_t session_id{}, read_calls{}, raw_bytes{}, empty_reads{}, would_block{},
      poll_calls{}, poll_timeouts{}, poll_interrupts{}, read_interrupts{};
  int64_t open_started_ns{}, first_byte_ns{}, first_valid_frame_ns{},
      first_sample_ns{}, last_byte_ns{}, last_valid_frame_ns{}, last_sample_ns{},
      stopped_ns{};
  uint64_t last_device_us{};
  size_t pending_frame_bytes{}, pending_read_bytes{};
  int last_errno{}, last_poll_revents{};
  ReadStatus last_status{ReadStatus::idle};
  ReceiveError error{ReceiveError::none};
};
struct TimedSample {
  Sample sample{};
  int64_t receipt_ns{}, stamp_ns{};
  uint64_t sequence{};
};
struct ReadResult {
  ReadStatus status{ReadStatus::idle};
  TimedSample value{};
  int error{};
};
struct ReaderStats {
  uint64_t valid{}, crc_errors{}, invalid{}, discarded{}, duplicates{}, overruns{},
      clock_resets{}, io_errors{};
  ReceiveDiagnostics receive{};
};

// One receiving thread owns one Reader. The fd must be nonblocking and raw;
// Reader owns neither the fd nor its thread/lock, and does no mounting transform.
class Reader {
 public:
  ReadResult read_once(int fd, int timeout_ms = 5);
  // Reset stream state on an explicit reconnect; lifetime counters are retained.
  void reset();
  // New fd/session: clear bytes, clocks, counters and diagnostics. reset() above
  // only resets stream mapping and retains lifetime counters for ROS callers.
  void begin_session(uint64_t session_id, int64_t open_started_ns);
  ReaderStats stats() const;
 private:
  ReadResult read_impl(int fd, int timeout_ms);
  ReceiveDiagnostics diagnostics_{};
  Parser parser_;
  TimeMapper mapper_;
  std::array<uint8_t, 512> read_buffer_{};
  size_t read_pending_{};
  int64_t read_receipt_{};
  uint64_t sequence_{}, last_device_{}, duplicates_{}, overruns_{}, resets_{}, errors_{};
  bool seen_device_{}, reset_latched_{}, freeze_next_{};
};
}  // namespace atom_imu
