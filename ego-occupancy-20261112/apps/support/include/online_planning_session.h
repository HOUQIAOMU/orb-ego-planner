#pragma once
#include <ego_occupancy/planning_layer.h>
#include <ego_planner/planning_runtime.h>
#include <ego_planner/ego_replan_fsm.h>

#include <filesystem>
#include <fstream>

#include "planning_io.h"
#include <ego_occupancy/camera_pose.h>

namespace ego_planner::app {
/// 装配运行时、历史文件与显示图层；不修改占据概率或相机线程。
class OnlinePlanningSession {
 public:
  OnlinePlanningSession(ego_occupancy::MapReader reader, PlanningConfig config,
                        const std::filesystem::path& directory, double start_m, double goal_m,
                        bool odometry_start = false,
                        std::optional<MissionConfig> mission = std::nullopt, bool hand = false);
  ~OnlinePlanningSession();
  void update(const ego_occupancy::CameraPose& pose, std::uint64_t capture_id,
              Clock::time_point received, bool verified,
              const std::optional<ego_odometry::TrackedOdometry>& odometry = std::nullopt);
  bool trigger();
  void clear();
  ego_occupancy::PlanningLayer layer() const;
  void stop();
  std::string error() const;

 private:
  void recordEvent(const RuntimeEvent& event);
  RuntimeView runtimeView() const;
  PlanningConfig config_;
  std::filesystem::path directory_;
  double start_m_, goal_m_;
  bool odometry_start_;
  bool mission_mode_;
  std::ofstream events_;
  std::string last_console_fsm_state_;  // 仅日志线程更新，状态不变时不重复打印。
  std::unique_ptr<ActiveTrajectoryWriter> active_writer_;  // 仅输出线程使用。
  std::unique_ptr<EGOReplanFSM> replan_runtime_;
  std::unique_ptr<PlanningRuntime> runtime_;  // 最后构造，先停止后销毁日志。
};
}  // namespace ego_planner::app
