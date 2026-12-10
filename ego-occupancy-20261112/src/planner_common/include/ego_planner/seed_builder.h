#pragma once

#include <ego_planner/bspline.h>
#include <ego_planner/planning_config.h>
#include <ego_planner/polynomial_traj.h>

namespace ego_planner {

class ReferenceTrajectory {
 public:
  static ReferenceTrajectory MinimumJerk(const PlanningRequest& request, double duration);
  static ReferenceTrajectory MinimumJerk(const PlanningRequest& request,
                                         const std::vector<double>& segment_durations);
  Vec3 evaluate(double time, int derivative_order = 0) const;
  double duration() const;

  const std::vector<PolynomialTraj>& segments() const {
    return segments_;
  }

 private:
  std::vector<PolynomialTraj> segments_;
};

struct Seed {
  ReferenceTrajectory reference;
  Bspline spline;
  double interval;
  std::array<Vec3, 4> boundary{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
};

/// 均匀三次样条的精确端点；首尾三列由p/v/a唯一确定。
void enforceBoundary(Eigen::MatrixXd& points, double interval, const BoundaryState& start,
                     const BoundaryState& goal);
double uniformInterval(const Bspline& spline);

class SeedBuilder {
 public:
  // 原版三类初值：旧轨迹后缀拼接、普通多项式、随机中间点多项式。
  Seed buildReplan(const PlanningRequest& request, const PlanningConfig& config,
                   const Bspline* previous, double previous_time, bool force_polynomial,
                   bool random_polynomial) const;
  Seed build(const PlanningRequest& request, const PlanningConfig& config,
             double duration_scale = 1.0) const;
};

}  // namespace ego_planner
