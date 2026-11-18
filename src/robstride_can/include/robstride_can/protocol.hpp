// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include <array>
#include <cstdint>

namespace robstride {
constexpr double P_MAX=12.57, V_MAX=50.0, T_MAX=36.0, KP_MAX=5000.0, KD_MAX=100.0;
struct Frame {
  uint32_t id=0;
  std::array<uint8_t,8> data{};
  uint8_t size=8;
  bool extended=true, remote=false, error=false;
};
enum class Kind { ignored, identity, parameter, feedback, version, fault };
struct Message {
  Kind kind=Kind::ignored;
  uint8_t motor=0, host=0, mode=0, flags=0;
  uint16_t index=0;
  uint32_t bits=0, warning=0;
  bool parameter_error=false;
  uint64_t uid=0;
  double position=0, velocity=0, torque=0, temperature=0;
};
struct Command { double position=0, velocity=0, kp=0, kd=0, torque=0; };
Frame query_identity(uint8_t motor,uint8_t host);
Frame read_parameter(uint8_t motor,uint8_t host,uint16_t index);
Frame write_parameter(uint8_t motor,uint8_t host,uint16_t index,uint32_t value);
Frame enable(uint8_t motor,uint8_t host);
Frame stop(uint8_t motor,uint8_t host);
Frame reporting(uint8_t motor,uint8_t host,bool on);
Frame read_version(uint8_t motor,uint8_t host);
Frame control(uint8_t motor,const Command& c);
Message decode(const Frame& frame);
uint32_t float_bits(float value);
float bits_float(uint32_t value);
bool position_window_fits(double origin,double excursion);
} // namespace robstride
