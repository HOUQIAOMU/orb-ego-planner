#pragma once

#include <Eigen/Geometry>
#include <ego_occupancy/source_stamp.h>

#include <chrono>
#include <cstdint>
#include <optional>

namespace ego_odometry {

enum class OdometryStatus {
  InvalidPose,
  AwaitingVelocity,
  SourceChanged,
  TimestampDiscontinuity,
  SampleGap,
  PoseJump,
  Ready,
};

struct OdometryState {
  ego_occupancy::SourceStamp source;
  std::uint64_t state_id = 0;
  double capture_sec = 0.0;
  std::chrono::steady_clock::time_point received{};
  Eigen::Vector3d position_w_m = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation_w_body = Eigen::Quaterniond::Identity();
  Eigen::Vector3d velocity_w_mps = Eigen::Vector3d::Zero();
  bool pose_valid = false;
  bool velocity_valid = false;
  OdometryStatus status = OdometryStatus::InvalidPose;
  double dt_sec = 0.0;
  std::optional<double> raw_speed_mps;
};

}  // namespace ego_odometry
