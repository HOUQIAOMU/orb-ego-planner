#pragma once

#include <Eigen/Geometry>

#include <cstdint>

namespace ego_odometry {

// 机体原点的位置和线速度均用世界系表示，姿态将机体系向量旋转到世界系。
struct OdometryState {
  std::uint64_t world_id = 0;  // 仅在世界坐标不连续时递增。
  double capture_sec = 0.0;  // 测量时刻，单位秒。
  Eigen::Vector3d position_w_m = Eigen::Vector3d::Zero();
  Eigen::Quaterniond orientation_w_body = Eigen::Quaterniond::Identity();
  Eigen::Vector3d velocity_w_mps = Eigen::Vector3d::Zero();
  bool pose_valid = false;
  bool velocity_valid = false;  // 首帧可有位姿，尚无速度。
};

}  // namespace ego_odometry
