#include <ego_odometry/odometry.h>

#include <cmath>
#include <stdexcept>
#include <utility>

namespace ego_odometry {
namespace {

bool IsRigidTransform(const Eigen::Isometry3d& transform) {
  constexpr double tolerance = 1e-3;
  const Eigen::Matrix3d rotation = transform.linear();
  return transform.matrix().allFinite() &&
         transform.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), tolerance) &&
         (rotation.transpose() * rotation).isApprox(Eigen::Matrix3d::Identity(), tolerance) &&
         std::abs(rotation.determinant() - 1.0) <= tolerance;
}

bool PositiveFinite(double value) {
  return std::isfinite(value) && value > 0.0;
}

}  // namespace

OdometryEstimator::OdometryEstimator(OdometryConfig config) : config_(std::move(config)) {
  if (!IsRigidTransform(config_.T_C_B)) {
    throw std::invalid_argument("T_C_B must be a finite rigid transform");
  }
  if (!PositiveFinite(config_.filter_time_constant_sec) ||
      !PositiveFinite(config_.max_sample_gap_sec) ||
      !PositiveFinite(config_.max_plausible_speed_mps)) {
    throw std::invalid_argument(
        "odometry time constant, sample gap and speed bound must be positive and finite");
  }
}

OdometryState OdometryEstimator::update(const PoseObservation& observation) {
  OdometryState state;
  state.source = observation.source;
  state.state_id = observation.state_id;
  state.capture_sec = observation.capture_sec;
  state.received = observation.received;

  if (!observation.valid || !IsRigidTransform(observation.T_W_C)) {
    return last_.emplace(state);
  }
  if (!std::isfinite(observation.capture_sec)) {
    state.status = OdometryStatus::TimestampDiscontinuity;
    return last_.emplace(state);
  }

  const bool same_source = last_ && state.source == last_->source;
  if (same_source && state.capture_sec == last_->capture_sec) {
    return *last_;  // A duplicate must not refresh the state or seed a new estimate.
  }
  const bool have_baseline = same_source && last_->pose_valid;
  if (have_baseline) {
    state.dt_sec = state.capture_sec - last_->capture_sec;
    if (!PositiveFinite(state.dt_sec)) {
      state.status = OdometryStatus::TimestampDiscontinuity;
      return last_.emplace(state);
    }
  }

  const Eigen::Isometry3d T_W_B = observation.T_W_C * config_.T_C_B;
  if (!T_W_B.matrix().allFinite()) {
    return last_.emplace(state);
  }
  state.pose_valid = true;
  state.position_w_m = T_W_B.translation();
  state.orientation_w_body = Eigen::Quaterniond(T_W_B.linear()).normalized();

  if (!have_baseline) {
    state.status = last_ && last_->pose_valid ? OdometryStatus::SourceChanged
                                             : OdometryStatus::AwaitingVelocity;
    return last_.emplace(state);
  }
  if (state.dt_sec > config_.max_sample_gap_sec) {
    state.status = OdometryStatus::SampleGap;
    return last_.emplace(state);
  }

  const Eigen::Vector3d raw_velocity = (state.position_w_m - last_->position_w_m) / state.dt_sec;
  const double raw_speed = raw_velocity.stableNorm();
  state.raw_speed_mps = raw_speed;
  if (!std::isfinite(raw_speed) || raw_speed > config_.max_plausible_speed_mps) {
    state.pose_valid = false;
    state.status = OdometryStatus::PoseJump;
    return last_.emplace(state);
  }

  state.velocity_w_mps = raw_velocity;
  if (last_->velocity_valid) {
    const double alpha = -std::expm1(-state.dt_sec / config_.filter_time_constant_sec);
    state.velocity_w_mps = (1.0 - alpha) * last_->velocity_w_mps + alpha * raw_velocity;
  }
  state.velocity_valid = true;
  state.status = OdometryStatus::Ready;
  return last_.emplace(state);
}

}  // namespace ego_odometry
