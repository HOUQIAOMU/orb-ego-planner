#pragma once

#include <ego_planner/planner_core.h>
#include <ego_planner/timed_trajectory.h>

#include <filesystem>
#include <fstream>
#include <optional>
#include <string>

namespace ego_planner::app {

struct MissionConfig {
  std::string frame_id = "slam_local";
  Vec3 goal_m = Vec3::Zero();
  double planning_horizon_m = 1.5;
  double replan_distance_m = 0.5;
  double no_replan_distance_m = 0.75;
  std::optional<double> yaw_rad;
  bool start_from_rest = false;  // 兼容旧 YAML；动态 FSM 始终使用实测速度。
  double emergency_time_s = 1.0;
};

/// 读取明确限定的平面YAML子集：key: scalar 或 key: [x,y,z]；未知/重复键拒绝。
PlanningConfig loadPlanningConfig(const std::filesystem::path& path);
MissionConfig loadMissionConfig(const std::filesystem::path& path);
PlanningRequest loadPlanningRequest(const std::filesystem::path& path);
double parseFiniteNumber(const std::string& text);
void saveSampledTrajectory(const std::filesystem::path& directory,
                           const TimedTrajectory& trajectory, const std::string& frame_id);

// Called by the execution scheduler. A stopped stream cannot accept further samples or activations.
class ActiveTrajectoryWriter {
 public:
  ActiveTrajectoryWriter(const std::filesystem::path& directory, const std::string& frame_id);
  void activate(TimedTrajectory trajectory);
  void write(double t_run_s);
  void stop(double t_stop_s, const std::string& reason);

 private:
  std::ofstream samples_, events_;
  std::optional<TimedTrajectory> active_;
  std::optional<double> last_run_s_;
  bool stopped_ = false;
};

void savePlanningResult(const std::filesystem::path& directory, const PlanResult& result,
                        const PlanningRequest& request, const PlanningConfig& config,
                        const std::string& mode = "OfflineFrozenSnapshot");

}  // namespace ego_planner::app
