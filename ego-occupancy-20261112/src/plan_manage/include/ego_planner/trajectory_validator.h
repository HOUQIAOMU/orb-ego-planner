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
  double time_stretch_ratio = 1;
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
  // 端点误差仅记录；原版单次加时/refine后仍检查几何，但不再次硬拒绝动力学。
  ValidationReport validate(const PlanningMapView& view, const Bspline& spline,
                            const PlanningRequest& request, const PlanningConfig& config,
                            WorkBudget budget, bool enforce_dynamics = true) const;
};
}  // namespace ego_planner
