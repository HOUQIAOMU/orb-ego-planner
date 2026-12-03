#pragma once

#include <ego_planner/planner_core.h>
#include <ego_planner/timed_trajectory.h>

namespace ego_planner {
// 与原版 GlobalTrajData 对应；仅保存世界系数值，不持地图快照。
struct GlobalTrajData {
  ReferenceTrajectory reference;
  Vec3 final_goal = Vec3::Zero();
  double last_progress_time_s = 0;
};

struct ReplanParameters {
  double planning_horizon_m = 1.5;
  double replan_distance_m = .5;
  double no_replan_distance_m = .75;
  bool start_from_rest = false;
};

struct LocalTarget {
  bool valid = false;
  bool final_target = false;
  bool rolled_back = false;
  BoundaryState boundary;
  double progress_time_s = 0;
  double reference_time_s = 0;
  std::string reason;
};

struct LocalPlanResult {
  PlanningRequest request;
  LocalTarget target;
  PlanResult plan;
  bool reduced_terminal_velocity = false;
};
}  // namespace ego_planner
