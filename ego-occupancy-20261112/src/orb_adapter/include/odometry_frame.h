#pragma once

#include <ego_occupancy/camera_pose.h>

#include "orb_odometry.h"
#include "pose_bridge.h"

namespace ego_planner::app {

ego_occupancy::CameraPose toCameraPose(const ego_pose_bridge::Record& pose);

struct TrackingFrame {
  ego_pose_bridge::Record pose;
  bool verified;
  std::optional<ego_odometry::TrackedOdometry> odometry;
};

// The returned camera pose is in the same world frame as the body odometry.
class OdometryFrameAdapter {
 public:
  OdometryFrameAdapter(ego_odometry::OdometryConfig config, double roll_deg, double pitch_deg);
  TrackingFrame update(const ego_pose_bridge::Record& record, double capture_sec,
                       std::uint64_t capture_id, std::chrono::steady_clock::time_point received);

 private:
  ego_odometry::OdometryEstimator estimator_;
  Eigen::Isometry3d T_W_O_ = Eigen::Isometry3d::Identity();
};

}  // namespace ego_planner::app
