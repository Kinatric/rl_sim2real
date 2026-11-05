// SPDX-License-Identifier: Apache-2.0
#pragma once
#include <string>
#include <termios.h>
namespace atom_imu {
// Explicit paths are preserved; auto selects the sole live Atom data interface.
std::string resolve_port(const std::string& port,
                         const std::string& directory = "/dev/serial/by-id");
class Serial {
 public:
  ~Serial() { close(); }
  void open(const std::string& port, int baud);
  void close();
  int fd() const { return fd_; }
 private:
  int fd_{-1};
  termios original_{};
  bool saved_{};
};
}
