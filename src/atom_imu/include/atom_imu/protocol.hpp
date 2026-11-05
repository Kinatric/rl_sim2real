// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <array>
#include <cstdint>
#include <cstddef>
#include <vector>

namespace atom_imu {
struct Sample {
  uint64_t time_us{}, sync_us{};
  std::array<double, 4> q{};  // w,x,y,z; sensor to world
  std::array<double, 3> gyro{}, accel{}, rpy{}; // rad/s, g, rad
};
uint8_t crc8(const uint8_t *data, size_t size);
class Parser {
 public:
  // Fixed-storage interfaces used by the receiving thread. No allocation.
  bool feed_byte(uint8_t byte, Sample& sample);
  size_t feed_latest(const uint8_t *data, size_t size, Sample& latest);
  // Compatibility/replay helper; production receivers use feed_byte instead.
  std::vector<Sample> feed(const uint8_t *data, size_t size);
  void reset() { pending_ = 0; }
  uint64_t valid{}, crc_errors{}, invalid{}, discarded{};
  size_t pending() const { return pending_; }
 private:
  std::array<uint8_t, 64> buffer_{};
  size_t pending_{};
};
std::array<double, 4> mount_quaternion(const std::array<double, 3>& rpy);
Sample transform(const Sample& sample, const std::array<double, 4>& body_from_imu);

// Maps a drained queue's latest device time to CLOCK_MONOTONIC. A reset is
// latched until reset() is explicitly called; gaps never re-anchor to "now".
class TimeMapper {
 public:
  bool map(uint64_t device_us, int64_t host_ns, int64_t& stamp_ns,
           bool allow_forward = true);
  void reset() { initialized_ = false; reset_detected_ = false; }
  bool clock_reset() const { return reset_detected_; }
  uint64_t resets{};
 private:
  bool initialized_{}, reset_detected_{};
  uint64_t last_device_{};
  int64_t mapped_{}, last_host_{};
};
}  // namespace atom_imu
