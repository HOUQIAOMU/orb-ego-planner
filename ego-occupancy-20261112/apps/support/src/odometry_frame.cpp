#include "odometry_frame.h"

#include <cmath>
#include <stdexcept>
#include <utility>

namespace ego_planner::app {

OdometryFrameAdapter::OdometryFrameAdapter(ego_odometry::OdometryConfig config, double roll_deg,
                                           double pitch_deg)
    : estimator_(std::move(config)) {
  if (!std::isfinite(roll_deg) || !std::isfinite(pitch_deg)) {
    throw std::invalid_argument("odometry roll/pitch must be finite");
  }
  constexpr double rad_per_degree = 0.017453292519943295;
  const Eigen::AngleAxisd roll(roll_deg * rad_per_degree, Eigen::Vector3d::UnitX());
  const Eigen::AngleAxisd pitch(pitch_deg * rad_per_degree, Eigen::Vector3d::UnitY());
  Eigen::Matrix3d optical_to_level;
  optical_to_level << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  T_W_O_.linear() = (pitch * roll) * optical_to_level;
}

TrackingFrame OdometryFrameAdapter::update(const ego_pose_bridge::Record& record, double capture_sec,
    std::uint64_t capture_id, std::chrono::steady_clock::time_point received) {
  TrackingFrame frame{record, false, std::nullopt};
  ego_odometry::PoseObservation observation;
  observation.source = {record.session, record.map_token, record.revision};
  observation.state_id = capture_id;
  observation.capture_sec = capture_sec;
  observation.received = received;
  observation.valid = record.captured && record.timestamp_sec == capture_sec &&
                      ego_pose_bridge::IsCurrent(record);
  if (observation.valid) {
    const Eigen::Map<const Eigen::Matrix4f> orb_pose(record.T_world_camera.data());
    Eigen::Map<Eigen::Matrix4f> world_pose(frame.pose.T_world_camera.data());
    world_pose = (T_W_O_.matrix() * orb_pose.cast<double>()).cast<float>();
    observation.T_W_C.matrix() = world_pose.cast<double>();
  }
  frame.odometry = estimator_.update(observation);
  frame.verified = observation.valid && frame.odometry->pose_valid &&
                   frame.odometry->state_id == capture_id && ego_pose_bridge::IsCurrent(record);
  frame.pose.valid = frame.verified;
  return frame;
}

}  // namespace ego_planner::app
