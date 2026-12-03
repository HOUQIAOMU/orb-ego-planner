#pragma once

#include <ego_planner/planner_manager.h>
#include <ego_planner/planning_runtime.h>

namespace ego_planner {
// 与 EGOReplanFSM 原版执行状态对应；求解/验收状态不混入此枚举。
enum class FSMExecState { INIT, WAIT_TARGET, GEN_NEW_TRAJ, REPLAN_TRAJ, EXEC_TRAJ, EMERGENCY_STOP };
const char* toString(FSMExecState state);

struct ReplanRuntimeOptions {
  RuntimeOptions planning;
  double switch_lead_s = .5;
  double map_validation_timeout_s = .5;
  double safety_margin_s = .05;    // 旧轨迹连续证书末端前停止/切换的余量。
  double delivery_margin_s = .03;  // 求解、复核完成后留给快线程交付的余量。
  int minimum_replan_budget_ms = 20;
};

// ROS timer/subscriber/publisher 分别由快线程、updateState 和有界输出队列替代。
// 本阶段虚拟执行参考轨迹，不向飞控发送命令。
class EGOReplanFSM {
 public:
  using EventSink = PlanningRuntime::EventSink;
  using SolveFunction = std::function<LocalPlanResult(
      std::shared_ptr<const ego_occupancy::MapSnapshot>, const GlobalTrajData&,
      const BoundaryState&, const ReplanParameters&, const PlanningConfig&, WorkBudget)>;
  EGOReplanFSM(ego_occupancy::MapReader reader, PlanningConfig config, MissionStart mission,
               ReplanParameters parameters = {}, ReplanRuntimeOptions options = {},
               EventSink sink = {}, SolveFunction solve = {});
  ~EGOReplanFSM();
  EGOReplanFSM(const EGOReplanFSM&) = delete;
  EGOReplanFSM& operator=(const EGOReplanFSM&) = delete;
  void updateState(const RuntimeState& state);
  void clear();
  RuntimeView view() const;
  std::string error() const;
  void stop();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ego_planner
