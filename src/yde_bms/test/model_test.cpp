// SPDX-License-Identifier: GPL-3.0-or-later
#include "yde_bms/messages.hpp"
#include <gtest/gtest.h>

namespace {
using namespace yde_bms;
using B = sensor_msgs::msg::BatteryState;
using D = diagnostic_msgs::msg::DiagnosticStatus;
Sample example() {
  auto meta = decode_metadata({12, 1, 5, 1, 12, 30});
  auto sample = decode_sample(meta, {1613, 65496, 3858, 4, 30, 29, 5, 73, 65535, 2, 1, 1, 1, 0, 0, 0},
                              {383, 2, 0}, std::vector<uint16_t>(12, 3215), {65486, 251});
  sample.acquired = Clock::now(); sample.wall_acquired = std::chrono::system_clock::now();
  sample.extended_acquired = sample.acquired; sample.extended.fill(0); sample.extended[8] = 1000;
  return sample;
}
std::string field(const D& d, const std::string& key) {
  for (auto& v : d.values) if (v.key == key) return v.value;
  return "MISSING";
}
TEST(Model, ActualTwelveCellFrame) {
  auto s = example(); auto m = battery_message(s, "battery_link");
  EXPECT_NEAR(m.voltage, 38.58, 1e-4); EXPECT_NEAR(m.current, -.4, 1e-5);
  EXPECT_NEAR(m.percentage, .1613, 1e-5); EXPECT_NEAR(m.charge, .4, 1e-5);
  EXPECT_FLOAT_EQ(m.capacity, 3); EXPECT_FLOAT_EQ(m.design_capacity, 3);
  EXPECT_FLOAT_EQ(s.ntc_temperature[0], -5); EXPECT_FLOAT_EQ(m.temperature, 25.1F);
  ASSERT_EQ(m.cell_voltage.size(), 12U); EXPECT_NEAR(m.cell_voltage[0], 3.215, 1e-5);
  EXPECT_TRUE(m.cell_temperature.empty());
  EXPECT_EQ(m.power_supply_status, B::POWER_SUPPLY_STATUS_DISCHARGING);
  EXPECT_EQ(m.power_supply_technology, B::POWER_SUPPLY_TECHNOLOGY_TERNARY);
  EXPECT_TRUE(m.present); EXPECT_FALSE(s.charge_minutes); EXPECT_EQ(*s.discharge_minutes, 73);
}
TEST(Model, SignedBoundariesAndUnknowns) {
  EXPECT_EQ(signed_word(0xffff), -1); EXPECT_EQ(signed_word(0x8000), -32768);
  EXPECT_EQ(signed_word(0x7fff), 32767); EXPECT_TRUE(std::isnan(temperature(0x7fff)));
  EXPECT_TRUE(std::isnan(decode_metadata({3, 1, 5, 0, 3, 0}).design_capacity));
  auto s = decode_sample(decode_metadata({3, 1, 5, 0, 3, 0}),
      {10001, 0xff9c, 990, 65535, 0, 65535, 0, 65535, 65535, 0, 0, 0, 0, 0, 0, 0},
      {0x7fff, 0, 0}, {3300, 0, 65535}, {});
  EXPECT_TRUE(std::isnan(s.percentage)); EXPECT_TRUE(std::isnan(s.capacity));
  EXPECT_TRUE(std::isnan(s.charge)); EXPECT_TRUE(std::isnan(s.max_temperature));
  EXPECT_TRUE(std::isnan(s.cell_voltage[1])); EXPECT_TRUE(std::isnan(s.cell_voltage[2]));
  EXPECT_FLOAT_EQ(s.current, -1);
}
TEST(Model, RejectsMalformedBlocksAndCounts) {
  EXPECT_THROW(decode_metadata({2, 1, 5, 1, 0, 30}), std::runtime_error);
  EXPECT_THROW(decode_metadata({65, 1, 5, 1, 0, 30}), std::runtime_error);
  auto m = decode_metadata({64, 1, 5, 1, 64, 30});
  std::vector<uint16_t> b(16, 0); b[2] = 20000;
  EXPECT_NO_THROW(decode_sample(m, b, {200, 0, 0}, std::vector<uint16_t>(64, 3200), {}));
  EXPECT_THROW(decode_sample(m, b, {200, 17, 0}, {}, {}), std::runtime_error);
  b[2] = 0;
  EXPECT_THROW(decode_sample(m, b, {200, 0, 0}, std::vector<uint16_t>(64, 3200), {}), std::runtime_error);
}
TEST(Messages, ProtectionAndSwitchAreDifferent) {
  auto s = example(); s.protection = 0x8000;
  EXPECT_EQ(battery_message(s, "b").power_supply_health, B::POWER_SUPPLY_HEALTH_GOOD);
  s.protection = 1 << 4;
  EXPECT_EQ(battery_message(s, "b").power_supply_health, B::POWER_SUPPLY_HEALTH_OVERHEAT);
  s.protection = 1 << 5;
  EXPECT_EQ(battery_message(s, "b").power_supply_health, B::POWER_SUPPLY_HEALTH_COLD);
  s.protection = 1 << 2;
  EXPECT_EQ(battery_message(s, "b").power_supply_health, B::POWER_SUPPLY_HEALTH_OVERVOLTAGE);
  s.protection = 1 << 3;
  EXPECT_EQ(battery_message(s, "b").power_supply_health, B::POWER_SUPPLY_HEALTH_UNSPEC_FAILURE);
  s.current = 1;
  EXPECT_EQ(battery_message(s, "b").power_supply_status, B::POWER_SUPPLY_STATUS_CHARGING);
}
TEST(Messages, DiagnosticsFreshnessAndUnsupportedAreExplicit) {
  State state; Config config;
  auto d = diagnostic_message(state, config, state.started + std::chrono::seconds(3));
  EXPECT_EQ(d.status[0].level, D::STALE); EXPECT_EQ(d.status[1].level, D::STALE);
  state.sample = example(); state.connected = true;
  state.sample->extended[0] = 1 << 11; state.sample->extended[1].reset();
  d = diagnostic_message(state, config, state.sample->acquired);
  EXPECT_EQ(d.status[0].level, D::OK); EXPECT_EQ(d.status[1].level, D::WARN);
  EXPECT_EQ(field(d.status[1], "register_0x017a"), "0x0800");
  EXPECT_EQ(field(d.status[1], "register_0x017b"), "unsupported");
  EXPECT_EQ(field(d.status[1], "soh"), "1");
  d = diagnostic_message(state, config, state.sample->acquired + std::chrono::seconds(3));
  EXPECT_EQ(d.status[0].level, D::STALE); EXPECT_EQ(d.status[1].level, D::STALE);
}
TEST(Config, RejectInvalidParametersBeforeHardwareAccess) {
  Config c; EXPECT_NO_THROW(c.validate()); c.function = 6; EXPECT_THROW(c.validate(), std::invalid_argument);
  c = Config{}; c.poll_hz = NAN; EXPECT_THROW(c.validate(), std::invalid_argument);
  c = Config{}; c.poll_hz = 0; EXPECT_THROW(c.validate(), std::invalid_argument);
  c = Config{}; c.baud = 12345; EXPECT_THROW(c.validate(), std::invalid_argument);
  c = Config{}; c.address = 0; EXPECT_THROW(c.validate(), std::invalid_argument);
}
}  // namespace
