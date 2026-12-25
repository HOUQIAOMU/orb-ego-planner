#pragma once
#include "micovio/mavlink_parser.hpp"
#include "micovio/serial_port.hpp"
#include "micovio/health.hpp"
#include <atomic>
#include <condition_variable>
#include <deque>
#include <exception>
#include <functional>
#include <mutex>
#include <thread>
#include <vector>

namespace micovio {
struct Snapshot {
  Stats stats;
  Health health;
  std::optional<Sample> usableOdometry() const {
    return health.usable() ? odometry : std::nullopt;
  }
  std::optional<Sample> odometry, distance;
};

class Driver {
 public:
  Driver(const std::string& path, int baud, Limits limits={}) : port_(path, baud), health_(limits) {}
  ~Driver() { stop(); }
  // Single owner for start/stop/pollOnce. Snapshot can be read by any thread.
  void start();
  void stop();
  Snapshot latest() const;
  Stats stats() const { return latest().stats; }
  using OnSample = std::function<void(const Sample&)>;
  using OnBytes = std::function<void(const uint8_t*, std::size_t)>;
  // Consume one queued read on the calling thread. After stop(), drain until false.
  bool pollOnce(const OnSample& sample, const OnBytes& raw = {});

 private:
  struct Batch {
    std::vector<uint8_t> raw;
    std::vector<Sample> samples;
  };
  void captureLoop();
  SerialPort port_;
  HealthMonitor health_;
  mutable std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<Batch> queue_;
  Snapshot snapshot_{};
  std::exception_ptr error_;
  std::atomic<bool> stopping_{true};
  std::thread worker_;
};
}  // namespace micovio
