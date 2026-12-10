#pragma once

#include <ego_planner/planning_types.h>
#include <ego_planner/bspline.h>
#include <Eigen/Geometry>

namespace ego_planner {
// 一个时刻的参考量，位置及导数在世界系，四元数方向为机体 FLU 到世界。
struct TrajectorySample {
  std::uint64_t task_id = 0, trajectory_id = 0;
  double t_run_s = 0, t_rel_s = 0;
  Vec3 position, velocity, acceleration, jerk;
  Eigen::Quaterniond orientation;
};

// 缓存三条导数样条，避免每次输出时重新构造导数。
class TimedTrajectory {
 public:
  TimedTrajectory(Bspline position, std::uint64_t task_id, std::uint64_t trajectory_id,
                  double start_run_s, double yaw_rad);
  // 参数为段内秒数；时域外抛出异常，jerk 内部节点取右侧、末端取左侧。
  TrajectorySample sample(double t_rel_s) const;
  // traj_server 式绝对时刻输出：到期后保持末端位置，导数归零。
  TrajectorySample sampleReference(double t_run_s) const;
  // 在工作线程解析检查所有线性加速度 span，拒绝全时域内的姿态退化。
  void validateAttitude() const;

  double duration() const {
    return position_.duration();
  }

  double startRunSeconds() const {
    return start_run_s_;
  }

  double yawRadians() const {
    return yaw_rad_;
  }

  std::uint64_t taskId() const {
    return task_id_;
  }

  std::uint64_t trajectoryId() const {
    return trajectory_id_;
  }

 private:
  Bspline position_, velocity_, acceleration_, jerk_;
  std::uint64_t task_id_, trajectory_id_;
  double start_run_s_, yaw_rad_;
};
}  // namespace ego_planner
