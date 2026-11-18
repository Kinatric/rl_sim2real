// SPDX-License-Identifier: GPL-3.0-or-later
#include "yde_bms/reader.hpp"
#include <modbus/modbus.h>
#include <sys/file.h>
#include <sys/ioctl.h>
#include <fcntl.h>
#include <unistd.h>
#include <cerrno>
#include <cstring>
#include <functional>
#include <memory>

namespace yde_bms {
namespace {
class ReadError : public std::runtime_error {
 public:
  explicit ReadError(int code, const std::string& context)
    : std::runtime_error(context + ": " + modbus_strerror(code)), code(code) {}
  int code;
};
class Port {
 public:
  explicit Port(const Config& c) : config_(c) {
    // Lock BEFORE libmodbus changes termios. flock is also honored by the probe.
    guard_ = ::open(c.port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
    if (guard_ < 0) throw ReadError(errno, "open " + c.port);
    if (flock(guard_, LOCK_EX | LOCK_NB) < 0) {
      const int error = errno; ::close(guard_); guard_ = -1;
      throw ReadError(error, "serial port already owned");
    }
    try {
      context_ = modbus_new_rtu(c.port.c_str(), c.baud, 'N', 8, 1);
      if (!context_) throw ReadError(errno, "modbus_new_rtu");
      if (modbus_set_slave(context_, c.address) < 0 ||
          modbus_set_response_timeout(context_, c.response_timeout_ms / 1000,
                                      (c.response_timeout_ms % 1000) * 1000) < 0 ||
          modbus_set_byte_timeout(context_, 0, 0) < 0)
        throw ReadError(errno, "configure Modbus");
      // No automatic libmodbus retries; recovery must remain bounded and cancellable.
      if (modbus_connect(context_) < 0) throw ReadError(errno, "connect " + c.port);
      opened_ = true;
      if (ioctl(modbus_get_socket(context_), TIOCEXCL) < 0) throw ReadError(errno, "TIOCEXCL");
      exclusive_ = true;
      if (modbus_flush(context_) < 0) throw ReadError(errno, "flush");
    } catch (...) { close(); throw; }
  }
  ~Port() { close(); }
  std::vector<uint16_t> read(int address, int count) {
    std::vector<uint16_t> result(count);
    const int n = config_.function == 4 ? modbus_read_input_registers(context_, address, count, result.data())
                                        : modbus_read_registers(context_, address, count, result.data());
    if (n != count) throw ReadError(n < 0 ? errno : EMBBADDATA, "read register " + std::to_string(address));
    return result;
  }
 private:
  void close() {
    if (context_) {
      if (exclusive_) ioctl(modbus_get_socket(context_), TIOCNXCL);
      if (opened_) modbus_close(context_);
      modbus_free(context_); context_ = nullptr;
    }
    if (guard_ >= 0) { ::close(guard_); guard_ = -1; }
  }
  Config config_;
  int guard_ = -1;
  modbus_t* context_ = nullptr;
  bool opened_ = false, exclusive_ = false;
};
struct Cancelled {};
}  // namespace

Reader::Reader(Config config) : config_(std::move(config)) {
  config_.validate();
  worker_ = std::thread(&Reader::run, this);
}
Reader::~Reader() {
  { std::lock_guard<std::mutex> lock(mutex_); stopping_ = true; }
  wake_.notify_all();
  if (worker_.joinable()) worker_.join();
}
State Reader::state() const { std::lock_guard<std::mutex> lock(mutex_); return state_; }
bool Reader::wait(double seconds) {
  std::unique_lock<std::mutex> lock(mutex_);
  return wake_.wait_for(lock, std::chrono::duration<double>(std::max(0.0, seconds)), [this] { return stopping_; });
}
void Reader::run() {
  unsigned failures = 0;
  uint64_t sequence = 0;
  while (!wait(0)) {
    try {
      Port port(config_);
      auto read = [&](int address, int count) {
        // At least 3.5 characters in 8N1, plus scheduling margin. Applies after
        // exceptions too, before a single-register capability probe.
        if (wait(std::max(0.005, 35.0 / config_.baud))) throw Cancelled{};
        return port.read(address, count);
      };
      const Metadata metadata = decode_metadata(read(0x63, 6));
      std::array<std::optional<uint16_t>, 9> extended{};
      std::array<bool, 9> unsupported{};
      Clock::time_point ext_time{};
      auto next_extended = Clock::now();
      { std::lock_guard<std::mutex> lock(mutex_); ++state_.reconnects; }
      while (!wait(0)) {
        const auto cycle_start = Clock::now();
        const auto basic = read(0, 16);
        // Timestamp the core measurement, not the later publish callback.
        const auto acquired = Clock::now();
        const auto wall_acquired = std::chrono::system_clock::now();
        const auto thermal = read(0x60, 3);
        if (thermal[1] > 16) throw std::runtime_error("NTC count exceeds 16");
        const auto cells = read(0x10, metadata.cells);
        const auto ntc = thermal[1] ? read(0x50, thermal[1]) : std::vector<uint16_t>{};
        if (cycle_start >= next_extended) {
          // Probe each extension separately so one unsupported register cannot
          // hide the other eight. Only Modbus exception 02 means unsupported.
          for (size_t i = 0; i < extended.size(); ++i) {
            if (unsupported[i]) continue;
            try { extended[i] = read(0x17a + int(i), 1)[0]; }
            catch (const ReadError& e) {
              if (e.code != EMBXILADD) throw;
              unsupported[i] = true; extended[i].reset();
              std::lock_guard<std::mutex> lock(mutex_); ++state_.unsupported_registers;
            }
          }
          ext_time = Clock::now();
          // Anchor to the polling cycle, so serial transfer time does not add
          // a whole polling interval to the configured extension period.
          next_extended = cycle_start + std::chrono::duration_cast<Clock::duration>(
              std::chrono::duration<double>(config_.extended_period_s));
        }
        Sample sample = decode_sample(metadata, basic, thermal, cells, ntc);
        sample.acquired = acquired; sample.wall_acquired = wall_acquired; sample.sequence = ++sequence;
        sample.extended = extended; sample.extended_acquired = ext_time;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          state_.sample = std::move(sample); state_.connected = true;
          state_.last_error.clear(); ++state_.successful_reads;
        }
        failures = 0;
        const double elapsed = std::chrono::duration<double>(Clock::now() - cycle_start).count();
        if (wait(1.0 / config_.poll_hz - elapsed)) return;
      }
    } catch (const Cancelled&) { return; }
      catch (const std::exception& e) {
        std::lock_guard<std::mutex> lock(mutex_);
        state_.connected = false; state_.last_error = e.what(); ++state_.communication_errors;
        if (const auto* error = dynamic_cast<const ReadError*>(&e)) {
          if (error->code == EMBBADCRC) ++state_.crc_errors;
          if (error->code == ETIMEDOUT) ++state_.timeouts;
        }
      }
    const std::array<double, 4> delays{{1, 2, 4, 5}};
    if (wait(delays[std::min(failures, 3U)])) return;
    failures = std::min(failures + 1, 3U);
  }
}
}  // namespace yde_bms
