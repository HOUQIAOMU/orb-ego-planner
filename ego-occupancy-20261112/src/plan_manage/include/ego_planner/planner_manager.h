#pragma once

#include <ego_planner/plan_container.h>

namespace ego_planner {
// 沿用原版 manager 的职责：全局参考、局部目标和单次 rebound 求解。
// 时钟、状态机、文件输出由 EGOReplanFSM / 应用层负责。
class EGOPlannerManager {
 public:
  GlobalTrajData planGlobalTraj(const BoundaryState& start, const Vec3& goal,
                                const PlanningConfig& config) const;
  LocalTarget getLocalTarget(std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot,
                             const GlobalTrajData& global, const BoundaryState& start,
                             const ReplanParameters& parameters, const PlanningConfig& config,
                             WorkBudget budget) const;
  LocalPlanResult reboundReplan(std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot,
                                const GlobalTrajData& global, const BoundaryState& start,
                                const ReplanParameters& parameters, const PlanningConfig& config,
                                WorkBudget budget, bool force_polynomial = true,
                                bool random_polynomial = false, const Bspline* previous = nullptr,
                                double previous_time = 0) const;
  Bspline EmergencyStop(const Vec3& position) const;
};
}  // namespace ego_planner
