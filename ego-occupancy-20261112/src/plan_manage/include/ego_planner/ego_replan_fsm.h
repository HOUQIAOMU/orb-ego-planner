#pragma once

#include <ego_planner/planner_manager.h>
#include <ego_planner/planning_runtime.h>

namespace ego_planner {
// 与 EGOReplanFSM 原版执行状态对应；求解/验收状态不混入此枚举。
enum class FSMExecState { INIT, WAIT_TARGET, GEN_NEW_TRAJ, REPLAN_TRAJ, EXEC_TRAJ, EMERGENCY_STOP };
const char* toString(FSMExecState state);

struct ReplanRuntimeOptions {
  double emergency_time_s = 1.0;  // 与原版 emergency_time 对齐，单位秒。
  bool auto_start = true;
};

// ROS 单线程回调由串行规划线程替代；独立采样线程替代 traj_server。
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
  // 仅放行尚未启动的手动任务；急停恢复由 FSM 自动处理。
  bool trigger();
  void clear();
  RuntimeView view() const;
  std::string error() const;
  void stop();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ego_planner
