#include <ego_odometry/odometry.h>

#include <algorithm>
#include <cmath>
#include <iterator>
#include <stdexcept>

namespace ego_odometry {

Odometry::Odometry(double max_interpolation_gap_sec) : max_gap_sec_(max_interpolation_gap_sec) {
  if (!std::isfinite(max_gap_sec_) || max_gap_sec_ <= 0) {
    throw std::invalid_argument("max_interpolation_gap_sec must be positive and finite");
  }
}

void Odometry::update(const OdometryState& state) {
  std::lock_guard<std::mutex> lock(mutex_);
  if (!std::isfinite(state.capture_sec)) {
    return;
  }
  if (!history_.empty()) {
    const auto& last = history_.back();
    if (state.world_id < last.world_id ||
        (state.world_id == last.world_id && state.capture_sec <= last.capture_sec)) {
      return;
    }
    if (state.world_id != last.world_id) {
      history_.clear();
    }
  }
  // 失效帧也入队，用来阻止跨越定位丢失区间的插值。
  if (history_.size() == kCapacity) {
    history_.pop_front();
  }
  history_.push_back(state);
}

bool Odometry::getLatestState(OdometryState& state) const {
  std::lock_guard<std::mutex> lock(mutex_);
  if (history_.empty()) {
    return false;
  }
  state = history_.back();
  return true;
}

bool Odometry::getStateAt(double timestamp, OdometryState& state) const {
  std::lock_guard<std::mutex> lock(mutex_);
  const auto next = std::lower_bound(history_.begin(), history_.end(), timestamp,
                                     [](const OdometryState& sample, double time) {
                                       return sample.capture_sec < time;
                                     });
  if (next == history_.end() || !next->pose_valid) {
    return false;
  }
  if (next->capture_sec == timestamp) {
    state = *next;
    return true;
  }
  if (next == history_.begin()) {
    return false;
  }

  const auto& prev = *std::prev(next);
  const double dt = next->capture_sec - prev.capture_sec;
  // 在同一时间轴上比较端点，避免恰好 50 ms 的差值受减法舍入影响。
  if (!prev.pose_valid || next->capture_sec > prev.capture_sec + max_gap_sec_) {
    return false;
  }

  const double t = (timestamp - prev.capture_sec) / dt;
  state.world_id = prev.world_id;
  state.capture_sec = timestamp;
  state.position_w_m = (1 - t) * prev.position_w_m + t * next->position_w_m;
  state.orientation_w_body = prev.orientation_w_body.slerp(t, next->orientation_w_body);
  state.pose_valid = true;
  state.velocity_valid = prev.velocity_valid && next->velocity_valid;
  if (state.velocity_valid) {
    state.velocity_w_mps = (1 - t) * prev.velocity_w_mps + t * next->velocity_w_mps;
  } else {
    state.velocity_w_mps.setZero();
  }
  return true;
}

void Odometry::reset() {
  std::lock_guard<std::mutex> lock(mutex_);
  history_.clear();
}

}  // namespace ego_odometry
