// SPDX-License-Identifier: GPL-3.0-or-later
#include "yde_bms/model.hpp"
#include <algorithm>

namespace yde_bms {
void Config::validate() const {
  const std::array<int, 10> bauds{{300, 600, 1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200}};
  if (port.empty() || port.front() != '/' ||
      std::find(bauds.begin(), bauds.end(), baud) == bauds.end() || address < 1 || address > 247 ||
      (function != 3 && function != 4) || !std::isfinite(poll_hz) || poll_hz <= 0 || poll_hz > 10 ||
      !std::isfinite(extended_period_s) || extended_period_s < 1 ||
      response_timeout_ms < 10 || response_timeout_ms > 5000 ||
      !std::isfinite(stale_timeout_s) || stale_timeout_s < 1.0 / poll_hz) {
    throw std::invalid_argument("Invalid BMS parameters: absolute port, supported baud, address 1..247, "
      "function 3/4, poll_hz (0,10], extended_period_s >=1, timeout 10..5000 ms, stale >= poll period required");
  }
}

Metadata decode_metadata(const std::vector<uint16_t>& w) {
  if (w.size() != 6 || w[0] < 3 || w[0] > 64)
    throw std::runtime_error("Invalid metadata/cell count (expected 3..64)");
  return {w[0], w[1], w[2], w[3], w[4], w[5] == 0 || w[5] == 0xffff ? unknown() : w[5] * 0.1F};
}

Sample decode_sample(const Metadata& metadata, const std::vector<uint16_t>& b,
                     const std::vector<uint16_t>& t, const std::vector<uint16_t>& cells,
                     const std::vector<uint16_t>& ntc) {
  if (b.size() != 16 || t.size() != 3 || t[1] > 16 || cells.size() != metadata.cells || ntc.size() != t[1])
    throw std::runtime_error("Invalid register block length or NTC count");
  if (b[2] == 0 || b[2] == 0xffff) throw std::runtime_error("Invalid mandatory pack voltage");
  Sample s;
  s.metadata = metadata;
  s.percentage = b[0] <= 10000 ? b[0] / 10000.0F : unknown();
  s.current = signed_word(b[1]) * 0.01F;
  s.voltage = b[2] * 0.01F;
  s.charge = b[3] == 0xffff ? unknown() : b[3] * 0.1F;
  s.capacity = b[4] == 0 || b[4] == 0xffff ? unknown() : b[4] * 0.1F;
  s.cycle_capacity = b[5] == 0xffff ? unknown() : b[5] * 0.1F;
  s.cycles = b[6];
  if (b[7] != 0xffff) s.discharge_minutes = b[7];
  if (b[8] != 0xffff) s.charge_minutes = b[8];
  s.learning = b[9]; s.charge_mos = b[10]; s.discharge_mos = b[11];
  std::copy_n(b.begin() + 12, 4, s.balance.begin());
  s.mos_temperature = temperature(t[0]); s.protection = t[2];
  for (auto w : cells) s.cell_voltage.push_back(w == 0 || w > 6000 ? unknown() : w * 0.001F);
  for (auto w : ntc) {
    const float v = temperature(w);
    s.ntc_temperature.push_back(v);
    if (std::isfinite(v) && (!std::isfinite(s.max_temperature) || v > s.max_temperature)) s.max_temperature = v;
  }
  return s;
}
}  // namespace yde_bms
