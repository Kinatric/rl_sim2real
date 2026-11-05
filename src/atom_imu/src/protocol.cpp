// SPDX-License-Identifier: Apache-2.0
#include "atom_imu/protocol.hpp"
#include <algorithm>
#include <cmath>
#include <cstring>

namespace atom_imu {
uint8_t crc8(const uint8_t *data, size_t size) {
  uint8_t crc = 0xff;
  for (size_t i = 0; i < size; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit)
      crc = (crc >> 1) ^ ((crc & 1) ? 0x8c : 0);
  }
  return crc;
}
static uint64_t u40(const uint8_t* p) {
  uint64_t v = 0;
  for (int i = 0; i < 5; ++i) v |= uint64_t(p[i]) << (8*i);
  return v;
}
static float f32(const uint8_t* p) {
  uint32_t bits = uint32_t(p[0]) | uint32_t(p[1])<<8 |
    uint32_t(p[2])<<16 | uint32_t(p[3])<<24;
  float value;
  static_assert(sizeof(value) == 4);
  std::memcpy(&value, &bits, 4);
  return value;
}
bool Parser::feed_byte(uint8_t byte, Sample& sample) {
    if (!pending_ && byte != 0xa5) { ++discarded; return false; }
    buffer_[pending_++] = byte;
    if (pending_ < buffer_.size()) return false;
    const auto* p = buffer_.data();
    if (crc8(p, 63) != p[63]) {
      ++crc_errors;
      size_t next = 1;
      while (next < pending_ && buffer_[next] != 0xa5) { ++next; ++discarded; }
      pending_ -= next;
      std::memmove(buffer_.data(), buffer_.data() + next, pending_);
      return false;
    }
    pending_ = 0;
    Sample s;
    s.time_us = u40(p+1); s.sync_us = u40(p+6);
    std::array<double,13> values{};
    bool finite = true;
    for (int j = 0; j < 13; ++j) {
      values[j] = f32(p + 11 + j*4);
      finite = finite && std::isfinite(values[j]);
    }
    double norm = 0;
    for (int j = 0; j < 4; ++j) norm += values[j]*values[j];
    norm = std::sqrt(norm);
    if (!finite || norm < 0.9 || norm > 1.1) { ++invalid; return false; }
    for (int j=0; j<4; ++j) s.q[j] = values[j]/norm;
    for (int j=0; j<3; ++j) {
      s.gyro[j]=values[4+j]; s.accel[j]=values[7+j]; s.rpy[j]=values[10+j];
    }
    sample = s; ++valid; return true;
}
size_t Parser::feed_latest(const uint8_t* data, size_t size, Sample& latest) {
  size_t count = 0;
  for (size_t i = 0; i < size; ++i)
    if (feed_byte(data[i], latest)) ++count;
  return count;
}
std::vector<Sample> Parser::feed(const uint8_t* data, size_t size) {
  std::vector<Sample> out;
  Sample sample;
  for (size_t i = 0; i < size; ++i) {
    if (feed_byte(data[i], sample)) out.push_back(sample);
  }
  return out;
}
static std::array<double,4> multiply(const std::array<double,4>& a,
                                     const std::array<double,4>& b) {
  return {a[0]*b[0]-a[1]*b[1]-a[2]*b[2]-a[3]*b[3],
    a[0]*b[1]+a[1]*b[0]+a[2]*b[3]-a[3]*b[2],
    a[0]*b[2]-a[1]*b[3]+a[2]*b[0]+a[3]*b[1],
    a[0]*b[3]+a[1]*b[2]-a[2]*b[1]+a[3]*b[0]};
}
std::array<double,4> mount_quaternion(const std::array<double,3>& r) {
  double cr=std::cos(r[0]/2), sr=std::sin(r[0]/2),
    cp=std::cos(r[1]/2), sp=std::sin(r[1]/2), cy=std::cos(r[2]/2), sy=std::sin(r[2]/2);
  return {cr*cp*cy+sr*sp*sy, sr*cp*cy-cr*sp*sy,
    cr*sp*cy+sr*cp*sy, cr*cp*sy-sr*sp*cy};
}
Sample transform(const Sample& s, const std::array<double,4>& b_i) {
  Sample out=s;
  const std::array<double,4> inverse{b_i[0],-b_i[1],-b_i[2],-b_i[3]};
  out.q=multiply(s.q,inverse);  // R_WB = R_WI * R_IB
  auto rotate=[&](const std::array<double,3>& v) {
    auto r=multiply(multiply(b_i,{0,v[0],v[1],v[2]}),inverse);
    return std::array<double,3>{r[1],r[2],r[3]};
  };
  out.gyro=rotate(s.gyro); out.accel=rotate(s.accel);
  for (auto& v:out.accel) v*=9.80665;
  return out;
}
bool TimeMapper::map(uint64_t device_us, int64_t host_ns, int64_t& stamp_ns,
                     bool allow_forward) {
  if (reset_detected_) return false;
  constexpr uint64_t mask=(uint64_t(1)<<40)-1;
  const uint64_t delta=(device_us-last_device_)&mask;
  if (initialized_ && delta==0) return false;
  if (initialized_ && (delta>(uint64_t(1)<<39) || delta>10000000 || host_ns<last_host_)) {
    ++resets; reset_detected_=true; return false;
  }
  if (!initialized_) {
    mapped_=host_ns;
  } else {
    mapped_+=int64_t(delta)*1000;
    const int64_t elapsed=host_ns-last_host_;
    const int64_t error=host_ns-mapped_;
    // At most 2000 ppm of elapsed host time, not a per-sample allowance.
    // Positive adjustment would make an old sample appear newer: permit it
    // only during uninterrupted, low-residual, successfully drained reception.
    const int64_t limit=elapsed/500;
    if (error < 0 || (allow_forward && elapsed<20000000 && error<=2000000))
      mapped_+=std::clamp<int64_t>(error/100,-limit,limit);
    mapped_=std::min(mapped_,host_ns);
  }
  initialized_=true; last_device_=device_us; last_host_=host_ns;
  stamp_ns=mapped_; return true;
}
}  // namespace atom_imu
