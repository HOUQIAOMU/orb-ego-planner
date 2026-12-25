#include "micovio/health.hpp"
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace micovio {
const char* name(Link s) {
  switch (s) {
    case Link::Stopped: return "STOPPED";
    case Link::Waiting: return "WAITING";
    case Link::Receiving: return "RECEIVING";
    case Link::Timeout: return "TIMEOUT";
    case Link::Error: return "ERROR";
  }
  return "UNKNOWN";
}
const char* name(Tracking s) {
  switch (s) {
    case Tracking::Initializing: return "INITIALIZING";
    case Tracking::Recovering: return "RECOVERING";
    case Tracking::Tracking: return "TRACKING";
    case Tracking::Degraded: return "DEGRADED";
    case Tracking::Lost: return "LOST";
  }
  return "UNKNOWN";
}
namespace {
int64_t age(int64_t now, int64_t then) {
  return then < 0 ? -1 : std::max<int64_t>(0, now-then)/1000000;
}
const char* validate(const mavlink_odometry_t& o, const Limits& limits,
                     const std::optional<mavlink_odometry_t>& prev) {
  if (o.quality < 0 || o.quality > 100) return "QUALITY_INVALID";
  if (o.frame_id != MAV_FRAME_LOCAL_FRD || o.child_frame_id != MAV_FRAME_BODY_FRD)
    return "FRAME_MISMATCH";
  for (float v : {o.x,o.y,o.z,o.vx,o.vy,o.vz,o.rollspeed,o.pitchspeed,o.yawspeed})
    if (!std::isfinite(v)) return "NONFINITE";
  double norm2=0;
  for (int i=0; i<4; ++i) norm2 += double(o.q[i])*o.q[i];
  if (!std::isfinite(norm2) || std::abs(std::sqrt(norm2)-1)>limits.quaternion_tolerance)
    return "BAD_QUATERNION";
  if (limits.max_speed>0 && std::hypot(o.vx,o.vy,o.vz)>limits.max_speed) return "SPEED";
  if (prev && limits.max_jump>0 &&
      std::hypot(o.x-prev->x,o.y-prev->y,o.z-prev->z)>limits.max_jump) return "JUMP";
  if (!o.quality) return "QUALITY_UNKNOWN";
  if (o.quality<limits.min_quality) return "QUALITY_LOW";
  return nullptr;
}
}  // namespace

HealthMonitor::HealthMonitor(Limits limits) : limits_(limits) {
  if (limits.link_ms<=0 || limits.odom_ms<=0 || limits.recovery_frames<1 ||
      limits.min_quality<1 || limits.min_quality>100 ||
      !(limits.quaternion_tolerance>=0 && limits.quaternion_tolerance<1) ||
      !(limits.max_speed>=0 && std::isfinite(limits.max_speed)) ||
      !(limits.max_jump>=0 && std::isfinite(limits.max_jump)))
    throw std::invalid_argument("Invalid health limits");
}

void HealthMonitor::start(int64_t now) {
  *this=HealthMonitor(limits_);
  start_=now;
  state_.link=Link::Waiting;
  state_.reason="NO_ODOM";
}

Health HealthMonitor::status(int64_t now) const {
  Health h=state_;
  if (h.link==Link::Stopped) return h;
  h.link_age_ms=age(now,link_);
  h.odom_age_ms=age(now,odom_);
  h.good_age_ms=age(now,good_);
  if (age(now,link_<0 ? start_ : link_)>=limits_.link_ms) {
    h.link=Link::Timeout;
    h.tracking=Tracking::Lost;
    h.reason="LINK_TIMEOUT";
    h.streak=0;
  } else if (h.odom_age_ms>=limits_.odom_ms) {
    h.tracking=Tracking::Lost;
    h.reason="ODOM_TIMEOUT";
    h.streak=0;
  } else if (odom_<0 && age(now,start_)>=limits_.odom_ms) {
    h.tracking=Tracking::Lost;
    h.reason="NO_ODOM";
  }
  return h;
}

void HealthMonitor::observe(const Sample& s) {
  const auto now=s.received.monotonic_ns;
  const auto before=status(now);
  const bool gap=before.link==Link::Timeout || before.odom_age_ms>=limits_.odom_ms;
  if (gap) {
    if (state_.streak) ++state_.segment;
    state_.streak=0;
    previous_.reset();
    state_.tracking=Tracking::Lost;
    state_.reason="ODOM_TIMEOUT";
  }
  link_=now;
  state_.link=Link::Receiving;
  const auto* o=std::get_if<mavlink_odometry_t>(&s.payload);
  if (!o) return;
  odom_=now;
  const bool reset=reset_ && *reset_!=o->reset_counter;
  reset_=o->reset_counter;
  if (reset) {
    ++state_.resets;
    ++state_.segment;
    state_.streak=0;
    stamp_.reset();
    previous_.reset();
  }
  const char* problem=validate(*o,limits_,previous_);
  // A counter change starts a new device time domain. Never accept a duplicate.
  if (!problem && stamp_ && o->time_usec<=*stamp_)
    problem=o->time_usec==*stamp_ ? "DUPLICATE" : "TIME_BACKWARD";
  if (problem) {
    if (state_.streak) ++state_.segment;
    ++state_.rejected;
    state_.streak=0;
    state_.reason=problem;
    state_.tracking=(o->quality>=0 && o->quality<limits_.min_quality)
                    ? Tracking::Degraded : Tracking::Lost;
    return;
  }
  stamp_=o->time_usec;
  previous_=*o;
  good_=now;
  ++state_.accepted;
  if (state_.streak<limits_.recovery_frames) ++state_.streak;
  const bool ready=state_.streak>=limits_.recovery_frames;
  state_.tracking=ready ? Tracking::Tracking : Tracking::Recovering;
  state_.reason=ready ? "OK" : (reset ? "RESET" : "WARMUP");
}
}  // namespace micovio
