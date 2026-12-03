#pragma once

#include <ego_planner/planning_map_view.h>
#include <ego_planner/seed_builder.h>

#include <array>
#include <string>

namespace ego_planner {

enum class ValidationStatus {
  NotRun,
  Valid,
  InvalidInput,
  BoundaryMismatch,
  Collision,
  Unverified,
  DynamicsExceeded,
  GateNotSatisfied,
  Timeout,
  Cancelled
};
const char* toString(ValidationStatus status);

// 验收结论及碰撞时间区间，Unverified 表示预算或证明能力不足。
struct ValidationReport {
  ValidationStatus status = ValidationStatus::NotRun;
  std::string reason;
  double boundary_error = 0;
  double speed_bound = 0;
  double acceleration_bound = 0;
  std::size_t visits = 0;
  int collision_span = -1;
  double collision_begin = 0;
  double collision_end = 0;
  int gate_crossings = 0;
  double verified_until_s = 0;  // 从本次 begin_s 起连续证明安全的时间上界。
};

using BezierSpan = std::array<Vec3, 4>;
BezierSpan bezierSpan(const Bspline& spline, int span);

class TrajectoryValidator {
 public:
  // 只验活动后缀的几何碰撞；失败区间之前的连续证书仍可用于受限接续。
  ValidationReport validateCollisionSuffix(const PlanningMapView& view, const Bspline& spline,
                                           double begin_s, const PlanningConfig& config,
                                           WorkBudget budget) const;
  // 对同一份地图视图完整检查端点、动力学、曲线碰撞和可选门条件。
  ValidationReport validate(const PlanningMapView& view, const Bspline& spline,
                            const PlanningRequest& request, const PlanningConfig& config,
                            WorkBudget budget) const;
};
}  // namespace ego_planner
