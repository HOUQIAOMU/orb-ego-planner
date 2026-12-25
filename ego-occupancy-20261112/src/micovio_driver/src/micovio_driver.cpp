#include "micovio/micovio_driver.hpp"
#include <chrono>
#include <pthread.h>
#include <stdexcept>

namespace micovio {
static int64_t monotonicNs() {
  using namespace std::chrono;
  return duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count();
}

void Driver::start() {
  if (worker_.joinable()) throw std::logic_error("capture already started");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!queue_.empty()) throw std::logic_error("drain previous capture first");
    snapshot_ = {};
    health_.start(monotonicNs());
    error_ = nullptr;
  }
  stopping_ = false;
  worker_ = std::thread(&Driver::captureLoop, this);
}

void Driver::stop() {
  stopping_ = true;
  if (worker_.joinable()) worker_.join();
}

Snapshot Driver::latest() const {
  std::lock_guard<std::mutex> lock(mutex_);
  Snapshot result = snapshot_;
  result.health = health_.status(monotonicNs());
  if (error_ || stopping_) {
    result.health.link = error_ ? Link::Error : Link::Stopped;
    result.health.tracking = Tracking::Lost;
    result.health.reason = error_ ? "RX_ERROR" : "STOPPED";
    result.health.streak = 0;
  }
  return result;
}

void Driver::captureLoop() {
  using namespace std::chrono;
  pthread_setname_np(pthread_self(), "vio-rx");
  Parser parser;
  uint8_t bytes[4096];
  try {
    while (!stopping_) {
      const auto n = port_.receive(bytes, sizeof bytes);
      if (!n) continue;
      const ReceiveTime time{
          duration_cast<nanoseconds>(system_clock::now().time_since_epoch()).count(),
          duration_cast<nanoseconds>(steady_clock::now().time_since_epoch()).count()};
      Batch batch;
      batch.raw.assign(bytes, bytes + n);
      for (std::size_t i = 0; i < n; ++i) {
        if (auto sample = parser.push(bytes[i], time)) batch.samples.push_back(*sample);
      }
      {
        std::lock_guard<std::mutex> lock(mutex_);
        // Never silently create holes in raw.bin or CSV.
        if (queue_.size() >= 1024) throw std::runtime_error("capture backlog: 1024 batches, recording incomplete");
        for (const auto& sample : batch.samples) {
          health_.observe(sample);
          if (std::holds_alternative<mavlink_odometry_t>(sample.payload))
            snapshot_.odometry = sample;
          else
            snapshot_.distance = sample;
        }
        snapshot_.stats = parser.stats();
        queue_.push_back(std::move(batch));
      }
      ready_.notify_one();
    }
  } catch (...) {
    std::lock_guard<std::mutex> lock(mutex_);
    error_ = std::current_exception();
  }
  ready_.notify_all();
}

bool Driver::pollOnce(const OnSample& sample, const OnBytes& raw) {
  Batch batch;
  {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait_for(lock, std::chrono::milliseconds(100),
                    [this] { return stopping_ || error_ || !queue_.empty(); });
    if (queue_.empty()) {
      if (error_) std::rethrow_exception(error_);
      return false;
    }
    batch = std::move(queue_.front());
    queue_.pop_front();
  }
  // Do not hold the capture mutex during callbacks or disk I/O.
  if (raw) raw(batch.raw.data(), batch.raw.size());
  for (const auto& s : batch.samples) sample(s);
  return true;
}
}  // namespace micovio
