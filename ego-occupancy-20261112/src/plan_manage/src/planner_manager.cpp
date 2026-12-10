#include <ego_planner/planner_manager.h>

#include <algorithm>
#include <cmath>

namespace ego_planner {
namespace {
// 目标预检与 PlannerCore 共用快照中的障碍膨胀层；视图仅限制查询范围。
Roi TargetRoi(const ego_occupancy::MapSnapshot& map, Vec3 low, Vec3 high,
              const PlanningConfig& config) {
  const Vec3 margin =
      2 * config.half_extent + Vec3::Constant(config.roi_margin + 2 * map.resolution());
  low -= margin;
  high += margin;
  Roi roi;
  for (int k = 0; k < 3; ++k) {
    roi.minimum[k] =
        static_cast<int>(std::clamp(std::floor((low[k] - map.origin()[k]) / map.resolution()), 0.,
                                    double(map.dimensions()[k])));
    roi.maximum_exclusive[k] =
        static_cast<int>(std::clamp(std::ceil((high[k] - map.origin()[k]) / map.resolution()) + 1.,
                                    0., double(map.dimensions()[k])));
  }
  return roi;
}
}  // namespace

GlobalTrajData EGOPlannerManager::planGlobalTraj(const BoundaryState& start, const Vec3& goal,
                                                 const PlanningConfig& config) const {
  PlanningRequest request;
  request.start = start;
  request.goal.position = goal;
  validateRequest(request, config);
  // 原版首尾段延长时间以容纳加减速；这里复用已去 ROS 的五次边界参考。
  const double duration = std::max(2., 2. * (goal - start.position).norm() / config.nominal_speed);
  if (duration > config.max_duration) {
    throw std::invalid_argument("global reference duration exceeds configured limit");
  }
  return {ReferenceTrajectory::MinimumJerk(request, duration), goal, 0.};
}

LocalTarget EGOPlannerManager::getLocalTarget(
    std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot, const GlobalTrajData& global,
    const BoundaryState& start, const ReplanParameters& parameters, const PlanningConfig& config,
    WorkBudget budget) const {
  LocalTarget target;
  target.reason = "NoTraversableLocalTarget";
  if (!snapshot || !start.position.allFinite() || budget.status() != WorkStatus::Ready) {
    return target;
  }
  const double end = global.reference.duration();
  // 同时限制时间和空间采样间隔；回退检查不会跨过整块体素。
  const double dt = std::min(parameters.planning_horizon_m / (20 * config.max_velocity),
                             snapshot->resolution() / (2 * config.max_velocity));
  if (!std::isfinite(dt) || dt <= 0 || end <= 0 || !std::isfinite(end)) {
    throw std::invalid_argument("invalid local target horizon/reference");
  }

  struct Point {
    double t;
    Vec3 p;
  };

  std::vector<Point> points;
  const double begin = std::clamp(global.last_progress_time_s, 0., end);
  const double count = std::ceil((end - begin) / dt);
  if (count > 40000) {
    target.reason = "LocalTargetResourceLimit";
    return target;
  }
  points.reserve(static_cast<std::size_t>(count) + 2);
  double closest_distance = INFINITY;
  std::size_t closest = 0;
  // 与上游 last_progress_time_ 一样只向前搜索最近参考进度，避免退回旧路段。
  for (double t = begin;; t = std::min(end, t + dt)) {
    if (budget.status() != WorkStatus::Ready) {
      target.reason = "LocalTargetInterrupted";
      return target;
    }
    const Vec3 p = global.reference.evaluate(t);
    points.push_back({t, p});
    const double distance = (p - start.position).norm();
    if (distance < closest_distance) {
      closest_distance = distance;
      closest = points.size() - 1;
    }
    if (t >= end) {
      break;
    }
  }
  std::size_t selected = points.size() - 1;
  for (std::size_t i = closest; i < points.size(); ++i) {
    if ((points[i].p - start.position).norm() >= parameters.planning_horizon_m) {
      selected = i;
      break;
    }
  }
  const auto nominal = selected;
  Vec3 low = start.position, high = start.position;
  for (std::size_t i = closest; i <= selected; ++i) {
    low = low.cwiseMin(points[i].p);
    high = high.cwiseMax(points[i].p);
  }
  PlanningMapView view(snapshot, TargetRoi(*snapshot, low, high, config), config.half_extent,
                       budget, config.max_roi_voxels);
  for (;;) {
    const bool final = selected + 1 == points.size();
    const bool advance = (points[selected].p - points[closest].p).norm() >= snapshot->resolution();
    if ((advance || final) && (points[selected].p - start.position).norm() >= 1e-5 &&
        view.pointFree(points[selected].p)) {
      target.valid = true;
      target.final_target = final;
      target.rolled_back = selected != nominal;
      target.reference_time_s = points[selected].t;
      target.progress_time_s = points[closest].t;
      target.boundary.position = final ? global.final_goal : points[selected].p;
      target.boundary.velocity.setZero();
      target.boundary.acceleration.setZero();
      // 保留原版制动区思路；远端沿参考切向巡航，终点显式零速度/加速度。
      const double braking_distance =
          config.max_velocity * config.max_velocity / (2 * config.max_acceleration);
      if (!final && (global.final_goal - target.boundary.position).norm() >= braking_distance) {
        target.boundary.velocity = global.reference.evaluate(target.reference_time_s, 1);
        const double speed = target.boundary.velocity.norm();
        const double limit = std::min(config.nominal_speed, config.max_velocity);
        if (speed > limit) {
          target.boundary.velocity *= limit / speed;
        }
      }
      target.reason =
          target.rolled_back ? "TraversableLocalTargetAfterRollback" : "TraversableLocalTarget";
      return target;
    }
    if (selected == closest || budget.status() != WorkStatus::Ready) {
      return target;
    }
    --selected;
  }
}

LocalPlanResult EGOPlannerManager::reboundReplan(
    std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot, const GlobalTrajData& global,
    const BoundaryState& start, const ReplanParameters& parameters, const PlanningConfig& config,
    WorkBudget budget, bool force_polynomial, bool random_polynomial, const Bspline* previous,
    double previous_time) const {
  LocalPlanResult result;
  result.request.start = start;
  if (snapshot) {
    result.plan.planned_on = snapshot->metadata();
  }
  result.target = getLocalTarget(snapshot, global, start, parameters, config, budget);
  if (!result.target.valid) {
    result.plan.status = PlanStatus::GoalBlocked;
    result.plan.reason = result.target.reason;
    return result;
  }
  result.request.goal = result.target.boundary;
  validateRequest(result.request, config);
  // 非零末速把末端支持控制点推向前方，预检这些固定点能避免明显不可达的边界。
  if (!result.request.goal.velocity.isZero()) {
    const auto seed = SeedBuilder{}.build(result.request, config);
    const auto& controls = seed.spline.controlPoints();
    Vec3 low = controls.rightCols(3).rowwise().minCoeff();
    Vec3 high = controls.rightCols(3).rowwise().maxCoeff();
    PlanningMapView view(snapshot, TargetRoi(*snapshot, low, high, config), config.half_extent,
                         budget, config.max_roi_voxels);
    for (Eigen::Index i = controls.cols() - 3; i < controls.cols(); ++i) {
      if (!view.pointFree(controls.col(i))) {
        result.request.goal.velocity.setZero();
        result.reduced_terminal_velocity = true;
        break;
      }
    }
  }
  const auto plan = [&]() {
    const auto seed = SeedBuilder{}.buildReplan(result.request, config, previous, previous_time,
                                                force_polynomial, random_polynomial);
    return PlannerCore{}.plan(snapshot, result.request, config, budget, &seed);
  };
  result.plan = plan();
  const bool retry = result.plan.validation.status == ValidationStatus::DynamicsExceeded ||
                     result.plan.validation.status == ValidationStatus::Collision ||
                     result.plan.status == PlanStatus::ConstraintFailure;
  // 保留后端的末速可达性回退；每次都按新的边界重新生成初值。
  if (retry && result.plan.status != PlanStatus::Success &&
      !result.request.goal.velocity.isZero() && budget.status() == WorkStatus::Ready) {
    result.request.goal.velocity.setZero();
    result.reduced_terminal_velocity = true;
    result.plan = plan();
  }
  return result;
}

// 原版六个重合控制点：零速悬停参考，允许切换时出现导数跳变。
Bspline EGOPlannerManager::EmergencyStop(const Vec3& position) const {
  Eigen::MatrixXd controls(3, 6);
  controls.colwise() = position;
  return Bspline(std::move(controls), 3, 1.0);
}
}  // namespace ego_planner
