// SPDX-License-Identifier: GPL-3.0-or-later
#include "yde_bms/messages.hpp"
#include <algorithm>
#include <iomanip>
#include <sstream>

namespace yde_bms {
namespace {
using Battery = sensor_msgs::msg::BatteryState;
using Diagnostic = diagnostic_msgs::msg::DiagnosticStatus;
template<typename T> std::string text(const T& value) { std::ostringstream s; s << value; return s.str(); }
std::string hex(uint16_t value) {
  std::ostringstream s; s << "0x" << std::hex << std::setw(4) << std::setfill('0') << value; return s.str();
}
void add(Diagnostic& d, const std::string& key, const std::string& value) {
  diagnostic_msgs::msg::KeyValue v; v.key = key; v.value = value; d.values.push_back(v);
}
void elevate(Diagnostic& d, uint8_t level, const std::string& reason) {
  d.level = std::max(d.level, level);
  if (d.message == "OK") d.message = reason; else d.message += "; " + reason;
}
uint8_t chemistry(uint16_t value) {
  if (value == 0 || value == 6) return Battery::POWER_SUPPLY_TECHNOLOGY_LIFE;
  if (value == 1 || value == 5) return Battery::POWER_SUPPLY_TECHNOLOGY_TERNARY;
  if (value == 4) return Battery::POWER_SUPPLY_TECHNOLOGY_NIMH;
  return Battery::POWER_SUPPLY_TECHNOLOGY_UNKNOWN;
}
}  // namespace

sensor_msgs::msg::BatteryState battery_message(const Sample& s, const std::string& frame) {
  Battery b;
  const auto ns = std::chrono::duration_cast<std::chrono::nanoseconds>(s.wall_acquired.time_since_epoch()).count();
  b.header.stamp.sec = static_cast<int32_t>(ns / 1000000000LL);
  b.header.stamp.nanosec = static_cast<uint32_t>(ns % 1000000000LL);
  b.header.frame_id = frame;
  b.voltage = s.voltage; b.current = s.current; b.percentage = s.percentage;
  b.charge = s.charge; b.capacity = s.capacity; b.design_capacity = s.metadata.design_capacity;
  b.temperature = s.max_temperature; b.cell_voltage = s.cell_voltage;
  // No per-cell temperature sensors: leave cell_temperature empty.
  // Pack temperature and individual NTC readings remain available separately.
  b.present = true; b.location = "main_battery";
  b.power_supply_technology = chemistry(s.metadata.chemistry);
  if (!std::isfinite(s.current)) b.power_supply_status = Battery::POWER_SUPPLY_STATUS_UNKNOWN;
  else if (s.current > 0) b.power_supply_status = Battery::POWER_SUPPLY_STATUS_CHARGING;
  else if (s.current < 0) b.power_supply_status = Battery::POWER_SUPPLY_STATUS_DISCHARGING;
  else if (s.percentage == 1.0F) b.power_supply_status = Battery::POWER_SUPPLY_STATUS_FULL;
  else b.power_supply_status = Battery::POWER_SUPPLY_STATUS_NOT_CHARGING;
  if (s.protection & ((1 << 4) | (1 << 6))) b.power_supply_health = Battery::POWER_SUPPLY_HEALTH_OVERHEAT;
  else if (s.protection & ((1 << 5) | (1 << 7))) b.power_supply_health = Battery::POWER_SUPPLY_HEALTH_COLD;
  else if (s.protection & ((1 << 0) | (1 << 2))) b.power_supply_health = Battery::POWER_SUPPLY_HEALTH_OVERVOLTAGE;
  else if (s.protection & 0x7fff) b.power_supply_health = Battery::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE;
  else b.power_supply_health = Battery::POWER_SUPPLY_HEALTH_GOOD;
  return b;
}

diagnostic_msgs::msg::DiagnosticArray diagnostic_message(const State& state, const Config& c,
                                                        Clock::time_point now) {
  diagnostic_msgs::msg::DiagnosticArray result;
  Diagnostic comm, bms;
  comm.name = "battery/communication"; bms.name = "battery/bms";
  comm.hardware_id = bms.hardware_id = c.port + ":" + text(c.address);
  comm.message = bms.message = "OK";
  const double age = std::chrono::duration<double>(now - (state.sample ? state.sample->acquired : state.started)).count();
  const bool stale = age >= c.stale_timeout_s;
  if (stale) { comm.level = Diagnostic::STALE; comm.message = "No fresh battery data"; }
  else if (!state.connected) { comm.level = Diagnostic::WARN; comm.message = "Connecting/recovering"; }
  add(comm, "port", c.port); add(comm, "baud", text(c.baud)); add(comm, "address", text(c.address));
  add(comm, "read_function", text(c.function)); add(comm, "connected", state.connected ? "true" : "false");
  add(comm, "data_age_s", state.sample ? text(age) : "unknown");
  add(comm, "successful_reads", text(state.successful_reads));
  add(comm, "communication_errors", text(state.communication_errors)); add(comm, "crc_errors", text(state.crc_errors));
  add(comm, "timeouts", text(state.timeouts)); add(comm, "connections", text(state.reconnects));
  add(comm, "unsupported_registers", text(state.unsupported_registers)); add(comm, "last_error", state.last_error);
  if (!state.sample) { bms.level = stale ? Diagnostic::STALE : Diagnostic::WARN; bms.message = "Awaiting first battery sample"; }
  else {
    const auto& s = *state.sample;
    add(bms, "data_age_s", text(age)); add(bms, "cell_count", text(s.metadata.cells));
    add(bms, "chemistry_raw", text(s.metadata.chemistry)); add(bms, "cell_mode", text(s.metadata.cell_mode));
    add(bms, "reported_address", text(s.metadata.device_address)); add(bms, "reported_baud_code", text(s.metadata.baud_code));
    add(bms, "voltage_v", text(s.voltage)); add(bms, "current_a", text(s.current)); add(bms, "soc", text(s.percentage));
    add(bms, "charge_ah", text(s.charge)); add(bms, "capacity_ah", text(s.capacity));
    add(bms, "design_capacity_ah", text(s.metadata.design_capacity)); add(bms, "cycle_capacity_ah", text(s.cycle_capacity));
    add(bms, "cycles", text(s.cycles)); add(bms, "capacity_learning_state", text(s.learning));
    add(bms, "charge_mos", text(s.charge_mos)); add(bms, "discharge_mos", text(s.discharge_mos));
    add(bms, "remaining_discharge_minutes", s.discharge_minutes ? text(*s.discharge_minutes) : "unknown");
    add(bms, "remaining_charge_minutes", s.charge_minutes ? text(*s.charge_minutes) : "unknown");
    add(bms, "mos_temperature_c", text(s.mos_temperature)); add(bms, "ntc_count", text(s.ntc_temperature.size()));
    for (size_t i = 0; i < s.ntc_temperature.size(); ++i) add(bms, "ntc_" + text(i + 1) + "_c", text(s.ntc_temperature[i]));
    for (size_t i = 0; i < s.balance.size(); ++i) add(bms, "balance_" + text(i + 1) + "_raw", hex(s.balance[i]));
    add(bms, "protection_raw", hex(s.protection));
    add(bms, "user_switch_open", (s.protection & 0x8000) ? "true" : "false");
    const std::array<const char*, 15> names{{"cell_overvoltage", "cell_undervoltage", "pack_overvoltage", "pack_undervoltage",
      "charge_overtemperature", "charge_cold", "discharge_overtemperature", "discharge_cold", "charge_overcurrent",
      "discharge_overcurrent", "short_circuit", "afe_error", "software_mos_lock", "wire_disconnect", "secondary_overvoltage"}};
    for (size_t i = 0; i < names.size(); ++i) {
      const bool active = s.protection & (1 << i);
      add(bms, std::string("protection/") + names[i], active ? "true" : "false");
      if (active) elevate(bms, Diagnostic::ERROR, names[i]);
    }
    const double extended_age = std::chrono::duration<double>(now - s.extended_acquired).count();
    const bool extended_fresh = s.extended_acquired != Clock::time_point{} &&
                               extended_age <= c.extended_period_s + c.stale_timeout_s;
    add(bms, "extended_age_s", s.extended_acquired == Clock::time_point{} ? "unknown" : text(extended_age));
    add(bms, "extended_fresh", extended_fresh ? "true" : "false");
    for (size_t i = 0; i < s.extended.size(); ++i) {
      add(bms, "register_" + hex(uint16_t(0x17a + i)), s.extended[i] ? hex(*s.extended[i]) : "unsupported");
      if (extended_fresh && i < 6 && s.extended[i] && *s.extended[i])
        elevate(bms, i < 2 ? Diagnostic::WARN : Diagnostic::ERROR, "BMS alarm level " + text(i / 2 + 1));
      if (extended_fresh && (i == 6 || i == 7) && s.extended[i] && *s.extended[i])
        elevate(bms, Diagnostic::WARN, i == 6 ? "Charge system locked" : "Discharge system locked");
    }
    const auto& soh = s.extended[8];
    add(bms, "soh", extended_fresh && soh && *soh <= 1000 ? text(*soh / 1000.0F) : "unknown");
    // The vendor document assigns bit11 twice. These two bits remain raw.
    add(bms, "alarm_bits_11_12", "ambiguous in vendor protocol; inspect raw registers");
    if (s.learning != 2) elevate(bms, Diagnostic::WARN, "SOC capacity learning not complete");
    if (!std::isfinite(s.percentage) || !std::isfinite(s.capacity) ||
        !std::isfinite(s.mos_temperature) ||
        std::any_of(s.cell_voltage.begin(), s.cell_voltage.end(), [](float v) { return !std::isfinite(v); }) ||
        std::any_of(s.ntc_temperature.begin(), s.ntc_temperature.end(), [](float v) { return !std::isfinite(v); }))
      elevate(bms, Diagnostic::WARN, "Some measurements invalid");
    if (!extended_fresh) elevate(bms, Diagnostic::WARN, "Extended data expired");
    if (stale) { bms.level = Diagnostic::STALE; bms.message = "Battery measurements expired"; }
    else if (!state.connected) elevate(bms, Diagnostic::WARN, "Communication recovering; values are last sample");
  }
  result.status = {comm, bms};
  return result;
}
}  // namespace yde_bms
