// SPDX-License-Identifier: Apache-2.0
#include "atom_imu/serial.hpp"
#include <gtest/gtest.h>
#include <filesystem>
#include <fstream>
#include <pty.h>
#include <unistd.h>
#include <stdexcept>
namespace {
namespace fs = std::filesystem;
class Discovery : public ::testing::Test {
 protected:
  fs::path directory;
  void SetUp() override {
    char path[] = "/tmp/atom-discovery-XXXXXX";
    auto* result = mkdtemp(path);
    ASSERT_NE(result, nullptr);
    directory = result;
  }
  void TearDown() override { fs::remove_all(directory); }
  fs::path link(const std::string& serial, const std::string& interface = "00",
                const std::string& target = "/dev/null") {
    auto path = directory / ("usb-XRobot_Atom_Dual_IMU_" + serial + "-if" + interface);
    fs::create_symlink(target, path);
    return path;
  }
  std::string resolve() { return atom_imu::resolve_port("auto", directory.string()); }
};
TEST_F(Discovery, MissingDirectoryAndNoCandidates) {
  EXPECT_THROW(resolve(), std::runtime_error);
  EXPECT_THROW(atom_imu::resolve_port("auto", (directory/"missing").string()), std::runtime_error);
}
TEST_F(Discovery, SelectsDataOnlyAndRediscoversReplacement) {
  link("first", "02");
  fs::create_symlink("/dev/null", directory/"usb-other-if00");
  EXPECT_THROW(resolve(), std::runtime_error);
  auto first = link("first");
  EXPECT_EQ(resolve(), first.string());
  fs::remove(first);
  auto replacement = link("replacement");
  EXPECT_EQ(resolve(), replacement.string());
}
TEST_F(Discovery, IgnoresDanglingAndRegularFiles) {
  link("missing", "00", (directory/"absent").string());
  std::ofstream(directory/"usb-XRobot_Atom_Dual_IMU_regular-if00") << "not a serial port";
  EXPECT_THROW(resolve(), std::runtime_error);
  auto live = link("live");
  EXPECT_EQ(resolve(), live.string());
}
TEST_F(Discovery, AmbiguityListsBothCandidates) {
  auto a=link("a"), b=link("b");
  try { resolve(); FAIL() << "ambiguous selection accepted"; }
  catch(const std::runtime_error& error) {
    std::string message=error.what();
    EXPECT_NE(message.find(a.string()), std::string::npos);
    EXPECT_NE(message.find(b.string()), std::string::npos);
  }
}
TEST_F(Discovery, ExplicitPathNeverFallsBack) {
  link("live");
  auto absent=(directory/"explicit-missing").string();
  EXPECT_EQ(atom_imu::resolve_port(absent, directory.string()), absent);
  atom_imu::Serial serial;
  EXPECT_THROW(serial.open(absent, 2000000), std::runtime_error);
  EXPECT_EQ(serial.fd(), -1);
}
TEST(Serial, ExplicitPtyExclusiveAndReleasedOnClose) {
  int master=-1, slave=-1; char path[128]{};
  ASSERT_EQ(openpty(&master,&slave,path,nullptr,nullptr),0);
  close(slave);
  {
    atom_imu::Serial first, second;
    ASSERT_NO_THROW(first.open(path,2000000));
    EXPECT_THROW(second.open(path,2000000),std::runtime_error);
    EXPECT_EQ(second.fd(),-1);
    first.close();
    EXPECT_NO_THROW(second.open(path,2000000));
  }
  close(master);
}
}
