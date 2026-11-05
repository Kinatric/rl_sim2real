// SPDX-License-Identifier: Apache-2.0
#include "atom_imu/serial.hpp"
#include <fcntl.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <stdexcept>
#include <filesystem>
#include <algorithm>
#include <vector>
#include <cstdio>
namespace atom_imu {
std::string resolve_port(const std::string& port, const std::string& directory) {
  if (port != "auto") return port;
  namespace fs = std::filesystem;
  const std::string prefix = "usb-XRobot_Atom_Dual_IMU_";
  const std::string suffix = "-if00";
  std::vector<std::string> candidates;
  std::error_code ec;
  fs::directory_iterator it(directory, ec), end;
  if (ec && ec != std::errc::no_such_file_or_directory)
    throw std::runtime_error("Cannot scan IMU directory " + directory + ": " + ec.message());
  for (; it != end; it.increment(ec)) {
    if (ec) break;
    const auto name = it->path().filename().string();
    if (name.size() <= prefix.size() + suffix.size() ||
        name.compare(0, prefix.size(), prefix) != 0 ||
        name.compare(name.size() - suffix.size(), suffix.size(), suffix) != 0) continue;
    std::error_code status_error;
    if (fs::is_character_file(it->path(), status_error)) candidates.push_back(it->path().string());
    else if (status_error && status_error != std::errc::no_such_file_or_directory)
      throw std::runtime_error("Cannot inspect IMU port " + it->path().string() + ": " + status_error.message());
  }
  if (ec && ec != std::errc::no_such_file_or_directory)
    throw std::runtime_error("Cannot scan IMU directory " + directory + ": " + ec.message());
  std::sort(candidates.begin(), candidates.end());
  if (candidates.empty()) throw std::runtime_error("No Atom Dual IMU data port (if00) found in " + directory);
  if (candidates.size() != 1) {
    std::string message = "Multiple Atom Dual IMU data ports; specify an explicit port:";
    for (const auto& candidate : candidates) message += " " + candidate;
    throw std::runtime_error(message);
  }
  return candidates.front();
}
void Serial::open(const std::string& port, int baud) {
  speed_t speed;
  switch (baud) {
    case 115200: speed=B115200; break;
    case 921600: speed=B921600; break;
    case 1000000: speed=B1000000; break;
    case 2000000: speed=B2000000; break;
    default: throw std::runtime_error("Unsupported baud rate");
  }
  const auto selected = resolve_port(port);
  fd_=::open(selected.c_str(),O_RDWR|O_NOCTTY|O_NONBLOCK|O_CLOEXEC);
  if (fd_<0) throw std::runtime_error(selected+": "+std::strerror(errno));
  try {
    if (flock(fd_,LOCK_EX|LOCK_NB)<0 || ioctl(fd_,TIOCEXCL)<0)
      throw std::runtime_error("Serial port already in use: "+selected);
    if (tcgetattr(fd_,&original_)<0) throw std::runtime_error("tcgetattr failed");
    saved_=true;
    auto settings=original_;
    cfmakeraw(&settings);
    settings.c_cflag &= ~(PARENB|CSTOPB|CSIZE|CRTSCTS);
    settings.c_cflag |= CS8|CLOCAL|CREAD;
    settings.c_cc[VMIN]=0; settings.c_cc[VTIME]=0;
    cfsetispeed(&settings,speed); cfsetospeed(&settings,speed);
    if (tcsetattr(fd_,TCSANOW,&settings)<0) throw std::runtime_error("tcsetattr failed");
    tcflush(fd_,TCIFLUSH);
    std::fprintf(stderr, "Atom IMU port: %s (requested: %s)\n", selected.c_str(), port.c_str());
  } catch (...) { close(); throw; }
}
void Serial::close() {
  if(fd_<0) return;
  if(saved_) {
    auto restored=original_;
    // Incoming IMU bytes must not be echoed while restoring settings before
    // close. Preserve all other flags, baud and HUPCL; leave echo disabled.
    restored.c_lflag &= ~(ECHO|ECHONL);
    tcsetattr(fd_,TCSANOW,&restored);
  }
  ioctl(fd_,TIOCNXCL); ::close(fd_); fd_=-1; saved_=false;
}
}
