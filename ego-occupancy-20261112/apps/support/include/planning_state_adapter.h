#pragma once
#include <ego_planner/planning_runtime.h>

#include <cmath>

#include <ego_occupancy/camera_pose.h>

namespace ego_planner::app {
/// 将当前相机位姿转换为规划运行时状态。
inline RuntimeState cameraState(const ego_occupancy::CameraPose& pose, std::uint64_t capture_id,
                                Clock::time_point received, bool verified) {
  RuntimeState state;
  state.source = pose.source;
  state.state_id = capture_id;
  state.received = received;
  state.T_world_camera = pose.T_world_camera;
  const auto& t = state.T_world_camera;
  state.valid = verified && pose.isCurrent() &&
                t.matrix().allFinite() &&
                t.matrix().row(3).isApprox(Eigen::RowVector4d(0, 0, 0, 1), .001) &&
                (t.linear().transpose() * t.linear()).isApprox(Eigen::Matrix3d::Identity(), .001) &&
                std::abs(t.linear().determinant() - 1) < .001;
  return state;
}
}  // namespace ego_planner::app
