#pragma once

#include <ego_planner/planning_types.h>
#include <ego_planner/bspline.h>
#include <Eigen/Geometry>

namespace ego_planner {
struct TrajectorySample {
  std::uint64_t task_id = 0, trajectory_id = 0;
  double t_run_s = 0, t_rel_s = 0;
  Vec3 position, velocity, acceleration, jerk;
  Eigen::Quaterniond orientation;
};

class TimedTrajectory {
 public:
  TimedTrajectory(Bspline position, std::uint64_t task_id, std::uint64_t trajectory_id,
                  double start_run_s, double yaw_rad);
  TrajectorySample sample(double t_rel_s) const;
  double duration() const { return position_.duration(); }
  double startRunSeconds() const { return start_run_s_; }
  double yawRadians() const { return yaw_rad_; }
  std::uint64_t taskId() const { return task_id_; }
  std::uint64_t trajectoryId() const { return trajectory_id_; }

 private:
  Bspline position_, velocity_, acceleration_, jerk_;
  std::uint64_t task_id_, trajectory_id_;
  double start_run_s_, yaw_rad_;
};
}  // namespace ego_planner
