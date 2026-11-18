// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "robstride_can/protocol.hpp"
#include <array>
#include <atomic>
#include <fstream>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace robstride {
int64_t monotonic_ns();
struct Record {
  int kind=0, channel=0;
  int64_t time=0, kernel_time=0, feedback_time=0;
  Frame frame;
  double target=0,target_velocity=0,position=0,velocity=0,torque=0,temperature=0;
  double origin=0,command_torque=0;
  double p_term=0,i_term=0,d_term=0,filtered_velocity=0,unlimited_torque=0,control_dt=0;
  bool torque_saturated=false;
  bool motor_pd=false;
  double motor_kp=0,motor_kd=0,motor_torque_estimate=0;
  bool imu_speed=false;
  double imu_tilt_deg=0,imu_age_ms=-1,repeat_period_s=4;
  double lateness_us=0,skew_us=0;
  uint64_t feedback_seq=0;
  bool steady=false;
};
class Recorder {
 public:
  explicit Recorder(const std::string& directory,bool bounded=false,bool repeat=false);
  ~Recorder();
  void push(const Record& record,bool receiver=false);
  uint64_t dropped() const { return dropped_.load(); }
 private:
  struct Ring {
    std::vector<Record> entries;
    std::atomic<size_t> read{0},write{0};
    Ring():entries(16384) {}
  };
  std::array<Ring,2> rings_;
  std::ofstream raw_,csv_;
  std::atomic<bool> done_{false};
  std::atomic<uint64_t> dropped_{0};
  std::thread writer_;
  std::string directory_;
  bool bounded_=false;
  bool repeat_=false;
  void loop();
};
struct Param { uint32_t bits=0; int64_t time=0; bool error=false; };
struct Snapshot {
  std::array<uint64_t,128> identities{};
  std::array<bool,128> seen{};
  std::array<Param,48> parameters{};
  Message feedback;
  int64_t feedback_time=0;
  uint64_t feedback_seq=0;
  double max_kernel_age_ms=0;
  uint32_t dropped=0, fault=0,warning=0;
  uint32_t version=0;
};
class SocketCAN {
 public:
  SocketCAN(const std::vector<std::string>& interfaces,uint8_t host,Recorder& recorder);
  ~SocketCAN();
  void select(size_t channel,int motor);
  void send(size_t channel,const Frame& frame);
  bool best_effort_send(size_t channel,const Frame& frame) noexcept;
  Snapshot snapshot(size_t channel);
  int error() const { return error_.load(); }
  size_t size() const { return channels_.size(); }
 private:
  struct Channel { int fd=-1; std::atomic<int> motor{-1}; std::mutex mutex; Snapshot data; };
  std::vector<std::unique_ptr<Channel>> channels_;
  uint8_t host_;
  Recorder& recorder_;
  std::atomic<bool> done_{false};
  std::atomic<int> error_{0};
  std::thread receiver_;
  void loop() noexcept;
  void receive(size_t index);
};
}
