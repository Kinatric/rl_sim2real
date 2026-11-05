// SPDX-License-Identifier: Apache-2.0
#include "atom_imu/reader.hpp"
#include "atom_imu/serial.hpp"
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <mutex>
#include <thread>
#include <time.h>

namespace atom_imu {
using Clock=std::chrono::steady_clock;
static int64_t monotonic_ns() {
  timespec t{};clock_gettime(CLOCK_MONOTONIC,&t);
  return int64_t(t.tv_sec)*1000000000LL+t.tv_nsec;
}
class Node : public rclcpp::Node {
 public:
  Node():rclcpp::Node("atom_imu_node") {
    port_=declare_parameter<std::string>("port", "");
    baud_=declare_parameter<int>("baud",2000000);
    frame_=declare_parameter<std::string>("frame_id","base_link");
    const auto topic=declare_parameter<std::string>("topic","/imu/data");
    const double rate=declare_parameter<double>("publish_rate_hz",200.0);
    timeout_=declare_parameter<int>("data_timeout_ms",20);
    const auto r=declare_parameter<std::vector<double>>("mount_rpy",{0.0,0.0,0.0});
    if(port_.empty() || frame_.empty() || !std::isfinite(rate) || rate<=0 || rate>2000 ||
       timeout_<=0 || r.size()!=3 || !std::isfinite(r[0]) || !std::isfinite(r[1]) || !std::isfinite(r[2]))
      throw std::runtime_error("Invalid port/frame/rate/timeout/mount_rpy parameters");
    rotation_=mount_quaternion({r[0],r[1],r[2]});
    publisher_=create_publisher<sensor_msgs::msg::Imu>(topic,rclcpp::QoS(1).reliable().durability_volatile());
    serial_.open(port_,baud_);  // Fail startup explicitly; only reconnect after successful open.
    timer_=create_wall_timer(std::chrono::nanoseconds(int64_t(1e9/rate)),[this]{publish();});
    stats_timer_=create_wall_timer(std::chrono::seconds(1),[this]{stats();});
    worker_=std::thread([this]{read_loop();});
    RCLCPP_INFO(get_logger(),"Reading %s; publishing %s at %.1f Hz",port_.c_str(),topic.c_str(),rate);
  }
  ~Node() override { stop_=true; if(worker_.joinable()) worker_.join(); }
 private:
  void read_loop() {
    Reader reader;
    auto retry=Clock::now();
    while(!stop_) {
      if(serial_.fd()<0) {
        if(Clock::now()<retry) { std::this_thread::sleep_for(std::chrono::milliseconds(20)); continue; }
        try { serial_.open(port_,baud_); reader.reset();
          RCLCPP_INFO(get_logger(),"Serial reconnected: %s",port_.c_str());
        } catch(const std::exception& e) {
          RCLCPP_WARN(get_logger(),"Reconnect: %s",e.what()); retry=Clock::now()+std::chrono::seconds(1); continue;
        }
      }
      auto result=reader.read_once(serial_.fd(),20);
      const auto counts=reader.stats();
      rx_valid_=counts.valid;crc_errors_=counts.crc_errors;invalid_=counts.invalid;
      discarded_=counts.discarded;duplicates_=counts.duplicates;overruns_=counts.overruns;
      clock_resets_=counts.clock_resets;io_errors_=counts.io_errors;
      if(result.status==ReadStatus::disconnected || result.status==ReadStatus::io_error) {
        serial_.close(); reader.reset();
        {std::lock_guard<std::mutex> lock(mutex_); available_=false;}
        RCLCPP_WARN(get_logger(),"Serial disconnected (error %d); no IMU samples will be published",result.error);
        retry=Clock::now()+std::chrono::seconds(1); continue;
      }
      if(result.status==ReadStatus::clock_reset) {
        {std::lock_guard<std::mutex> lock(mutex_); available_=false;}
        // Diagnostic ROS may re-establish time; D2 ends the control session.
        RCLCPP_WARN(get_logger(),"IMU device clock reset; re-establishing diagnostic timestamp mapping");
        reader.reset();continue;
      }
      if(result.status!=ReadStatus::sample) continue;
      const auto mono=monotonic_ns();
      if(result.value.stamp_ns>mono || result.value.receipt_ns>mono ||
         mono-result.value.stamp_ns>int64_t(timeout_)*1000000 ||
         mono-result.value.receipt_ns>int64_t(timeout_)*1000000) {++stale_;continue;}
      result.value.sample=transform(result.value.sample,rotation_);
      std::lock_guard<std::mutex> lock(mutex_);
      latest_=result.value;available_=true;
    }
    serial_.close();
  }
  void publish() {
    TimedSample value;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if(!available_) {
        RCLCPP_WARN_THROTTLE(get_logger(),steady_log_clock_,2000,"No fresh IMU data (timeout %d ms)",timeout_);
        return;
      }
      value=latest_;
    }
    const auto mono=monotonic_ns();
    const auto receipt_age=mono-value.receipt_ns,sample_age=mono-value.stamp_ns;
    if(receipt_age<0 || sample_age<0 || receipt_age>int64_t(timeout_)*1000000 || sample_age>int64_t(timeout_)*1000000) {
      ++stale_;
      RCLCPP_WARN_THROTTLE(get_logger(),steady_log_clock_,2000,"No fresh IMU data (timeout %d ms)",timeout_);
      return;
    }
    if(value.sequence==published_sequence_) return;
    // Only the output boundary depends on ROS/wall time. Health uses MONOTONIC.
    const auto stamp=now().nanoseconds()-sample_age;
    if(stamp<0) return; // A ROS simulation clock may not have started yet.
    published_sequence_=value.sequence;
    max_age_ms_=std::max(max_age_ms_,double(receipt_age)/1e6);
    max_sample_age_ms_=std::max(max_sample_age_ms_,double(sample_age)/1e6);
    const auto& s=value.sample;
    sensor_msgs::msg::Imu msg;
    msg.header.stamp=rclcpp::Time(stamp); msg.header.frame_id=frame_;
    msg.orientation.w=s.q[0]; msg.orientation.x=s.q[1]; msg.orientation.y=s.q[2]; msg.orientation.z=s.q[3];
    msg.angular_velocity.x=s.gyro[0]; msg.angular_velocity.y=s.gyro[1]; msg.angular_velocity.z=s.gyro[2];
    msg.linear_acceleration.x=s.accel[0]; msg.linear_acceleration.y=s.accel[1]; msg.linear_acceleration.z=s.accel[2];
    publisher_->publish(msg); ++published_;
  }
  void stats() {
    RCLCPP_INFO(get_logger(),"stats rx=%lu pub=%lu crc=%lu invalid=%lu discarded=%lu duplicate=%lu stale=%lu overrun=%lu reset=%lu io_error=%lu max_receipt_age_ms=%.3f max_sample_age_ms=%.3f",
      rx_valid_.load(),published_,crc_errors_.load(),invalid_.load(),discarded_.load(),duplicates_.load(),stale_.load(),overruns_.load(),clock_resets_.load(),io_errors_.load(),max_age_ms_,max_sample_age_ms_);
  }
  Serial serial_; std::string port_,frame_; int baud_{},timeout_{};
  std::array<double,4> rotation_{};
  std::atomic<bool> stop_{false}; std::thread worker_; std::mutex mutex_;
  TimedSample latest_; bool available_{};
  uint64_t published_sequence_{},published_{}; double max_age_ms_{},max_sample_age_ms_{};
  std::atomic<uint64_t> rx_valid_{0},crc_errors_{0},invalid_{0},discarded_{0},duplicates_{0},stale_{0},overruns_{0},clock_resets_{0},io_errors_{0};
  rclcpp::Clock steady_log_clock_{RCL_STEADY_TIME};
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_,stats_timer_;
};
}
int main(int argc,char** argv) {
  rclcpp::init(argc,argv);
  int result=0;
  try { auto node=std::make_shared<atom_imu::Node>(); rclcpp::spin(node); }
  catch(const std::exception& e) { RCLCPP_ERROR(rclcpp::get_logger("atom_imu_node"),"%s",e.what()); result=1; }
  rclcpp::shutdown(); return result;
}
