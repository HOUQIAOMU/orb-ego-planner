#pragma once

#include <ego_odometry/state.h>

#include <optional>

namespace ego_odometry {

struct PoseObservation {
  ego_occupancy::SourceStamp source;
  std::uint64_t state_id = 0;
  double capture_sec = 0.0;  // Camera clock, in seconds.
  std::chrono::steady_clock::time_point received{};
  Eigen::Isometry3d T_W_C = Eigen::Isometry3d::Identity();
  bool valid = false;
};

struct OdometryConfig {
  Eigen::Isometry3d T_C_B = Eigen::Isometry3d::Identity();
  double filter_time_constant_sec = 0.1;
  double max_sample_gap_sec = 0.5;
  double max_plausible_speed_mps = 0.0;  // Set a positive bound for the platform.
};

// Use from the tracking thread. Copies of the returned state can be sent downstream.
class OdometryEstimator {
 public:
  explicit OdometryEstimator(OdometryConfig config);
  OdometryState update(const PoseObservation& observation);

 private:
  OdometryConfig config_;
  std::optional<OdometryState> last_;
};

}  // namespace ego_odometry
