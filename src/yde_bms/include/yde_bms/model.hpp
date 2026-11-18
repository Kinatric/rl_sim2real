// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <array>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <limits>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

namespace yde_bms {
using Clock = std::chrono::steady_clock;
inline float unknown() { return std::numeric_limits<float>::quiet_NaN(); }
inline int signed_word(uint16_t word) { return word < 0x8000 ? word : int(word) - 65536; }
inline float temperature(uint16_t word) {
  const int value = signed_word(word);
  return value >= -1000 && value <= 2000 ? value * 0.1F : unknown();
}

struct Config {
  std::string port = "/dev/ttyS8";
  int baud = 9600;
  int address = 1;
  int function = 4;
  double poll_hz = 1.0;
  double extended_period_s = 5.0;
  int response_timeout_ms = 500;
  double stale_timeout_s = 3.0;
  void validate() const;
};

struct Metadata {
  uint16_t cells = 0, device_address = 0, baud_code = 0, chemistry = 0, cell_mode = 0;
  float design_capacity = unknown();
};
Metadata decode_metadata(const std::vector<uint16_t>& words);

struct Sample {
  uint64_t sequence = 0;
  Clock::time_point acquired{};
  std::chrono::system_clock::time_point wall_acquired{};
  Metadata metadata;
  float percentage = unknown(), current = unknown(), voltage = unknown();
  float charge = unknown(), capacity = unknown(), cycle_capacity = unknown();
  uint16_t cycles = 0, learning = 0, charge_mos = 0, discharge_mos = 0;
  std::optional<uint16_t> discharge_minutes, charge_minutes;
  std::array<uint16_t, 4> balance{};
  uint16_t protection = 0;
  float mos_temperature = unknown(), max_temperature = unknown();
  std::vector<float> cell_voltage, ntc_temperature;
  // 017A..0182, null means unsupported/not yet measured. Age is kept separately.
  std::array<std::optional<uint16_t>, 9> extended{};
  Clock::time_point extended_acquired{};
};
Sample decode_sample(const Metadata& metadata, const std::vector<uint16_t>& basic,
                     const std::vector<uint16_t>& thermal, const std::vector<uint16_t>& cells,
                     const std::vector<uint16_t>& ntc);

struct State {
  std::optional<Sample> sample;
  bool connected = false;
  uint64_t successful_reads = 0, communication_errors = 0, crc_errors = 0, timeouts = 0;
  uint64_t reconnects = 0, unsupported_registers = 0;
  std::string last_error;
  Clock::time_point started = Clock::now();
};
}  // namespace yde_bms
