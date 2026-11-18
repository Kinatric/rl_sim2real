// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
#include "yde_bms/model.hpp"
#include <condition_variable>
#include <mutex>
#include <thread>

namespace yde_bms {
// Owns the serial descriptor and all libmodbus calls on one non-real-time thread.
class Reader {
 public:
  explicit Reader(Config config);
  ~Reader();
  Reader(const Reader&) = delete;
  Reader& operator=(const Reader&) = delete;
  State state() const;
 private:
  bool wait(double seconds);
  void run();
  Config config_;
  mutable std::mutex mutex_;
  std::condition_variable wake_;
  bool stopping_ = false;
  State state_;
  std::thread worker_;
};
}  // namespace yde_bms
