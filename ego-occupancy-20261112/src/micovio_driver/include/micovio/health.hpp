#pragma once
#include "micovio/micovio_data.hpp"
#include <optional>

namespace micovio {
enum class Link { Stopped, Waiting, Receiving, Timeout, Error };
enum class Tracking { Initializing, Recovering, Tracking, Degraded, Lost };
const char* name(Link);
const char* name(Tracking);

struct Limits {
  int link_ms=500, odom_ms=200, recovery_frames=3, min_quality=1;
  double quaternion_tolerance=0.05;
  double max_speed=0;  // m/s, zero disables platform-specific motion gating
  double max_jump=0;   // m per sample, zero disables
};

struct Health {
  Link link=Link::Stopped;
  Tracking tracking=Tracking::Initializing;
  const char* reason="STOPPED";
  int64_t link_age_ms=-1, odom_age_ms=-1, good_age_ms=-1;
  uint64_t accepted=0, rejected=0, resets=0, segment=0;
  int streak=0;
  bool usable() const { return link==Link::Receiving && tracking==Tracking::Tracking; }
};

// Access under the driver's snapshot lock. Time arguments are host steady-clock ns.
class HealthMonitor {
 public:
  explicit HealthMonitor(Limits limits={});
  void start(int64_t now);
  void observe(const Sample& sample);
  Health status(int64_t now) const;
 private:
  Limits limits_;
  Health state_;
  int64_t start_=0, link_=-1, odom_=-1, good_=-1;
  std::optional<uint8_t> reset_;
  std::optional<uint64_t> stamp_;
  std::optional<mavlink_odometry_t> previous_;
};
}  // namespace micovio
