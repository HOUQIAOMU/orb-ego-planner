#include <ego_planner/planner_core.h>

#include <algorithm>
#include <cmath>
#include <new>

namespace ego_planner {
const char* toString(CandidateSource source) {
  switch (source) {
    case CandidateSource::None:
      return "None";
    case CandidateSource::Optimized:
      return "Optimized";
    case CandidateSource::SeedFallback:
      return "SeedFallback";
  }
  return "None";
}

const char* toString(PlanStatus s) {
  switch (s) {
    case PlanStatus::Success:
      return "Success";
    case PlanStatus::InvalidInput:
      return "InvalidInput";
    case PlanStatus::StartBlocked:
      return "StartBlocked";
    case PlanStatus::GoalBlocked:
      return "GoalBlocked";
    case PlanStatus::ConstraintFailure:
      return "ConstraintFailure";
    case PlanStatus::OptimizerFailure:
      return "OptimizerFailure";
    case PlanStatus::ValidationFailure:
      return "ValidationFailure";
    case PlanStatus::NoPath:
      return "NoPath";
    case PlanStatus::ResourceLimit:
      return "ResourceLimit";
    case PlanStatus::Timeout:
      return "Timeout";
    case PlanStatus::Cancelled:
      return "Cancelled";
  }
  return "InvalidInput";
}

namespace {
// 统一把单调时钟耗时转换为毫秒，用于各规划阶段统计。
double Elapsed(Clock::time_point from) {
  return std::chrono::duration<double, std::milli>(Clock::now() - from).count();
}

// 根据初始控制点包围盒和尝试次数扩展搜索范围，并限制在快照内。
Roi MakeRoi(const ego_occupancy::MapSnapshot& map, const Bspline& seed,
            const PlanningConfig& config, int attempt) {
  Vec3 low = seed.controlPoints().rowwise().minCoeff(),
       high = seed.controlPoints().rowwise().maxCoeff();
  const Vec3 margin = Vec3::Constant(config.roi_margin * (attempt + 1) + 2 * map.resolution()) +
                      2 * config.half_extent;
  low -= margin;
  high += margin;
  const Vec3 minimum = (low - map.origin()) / map.resolution(),
             maximum = (high - map.origin()) / map.resolution();
  Roi roi;
  for (int axis = 0; axis < 3; ++axis) {
    const double l = std::floor(minimum[axis]), h = std::ceil(maximum[axis]) + 1;
    if (!std::isfinite(l) || !std::isfinite(h)) {
      throw std::invalid_argument("nonfinite planning ROI");
    }
    roi.minimum[axis] =
        static_cast<int>(std::clamp(l, 0.0, static_cast<double>(map.dimensions()[axis])));
    roi.maximum_exclusive[axis] =
        static_cast<int>(std::clamp(h, 0.0, static_cast<double>(map.dimensions()[axis])));
  }
  return roi;
}
}  // namespace

// 在一份固定快照和共享预算中完成初值、碰撞代理、优化、重定时与最终验收。
PlanResult PlannerCore::plan(std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot,
                             const PlanningRequest& request, const PlanningConfig& config,
                             WorkBudget budget, const Seed* initial_seed) const {
  const auto began = Clock::now();
  PlanResult result;
  auto finish = [&](PlanStatus status, const std::string& reason) {
    result.status = status;
    result.reason = reason;
    result.timings.total_ms = Elapsed(began);
    if (status != PlanStatus::Success) {
      result.trajectory.reset();
    }
    return result;
  };
  auto interrupted = [&]() {
    return budget.status() == WorkStatus::Cancelled ? PlanStatus::Cancelled : PlanStatus::Timeout;
  };
  if (budget.status() != WorkStatus::Ready) {
    return finish(interrupted(), "request budget unavailable");
  }
  if (!snapshot) {
    return finish(PlanStatus::InvalidInput, "no map snapshot");
  }
  result.planned_on = snapshot->metadata();
  try {
    validateRequest(request, config);
    auto time = Clock::now();
    // 先生成原版最小二乘初值，再围绕它准备配置空间与局部搜索区域。
    const auto seed = initial_seed ? *initial_seed : SeedBuilder{}.build(request, config);
    result.timings.seed_ms = Elapsed(time);
    result.initial_spline = seed.spline;
    result.reference = seed.reference;
    const int attempts = config.allow_roi_expansion ? 2 : 1;
    for (int attempt = 0; attempt < attempts; ++attempt) {
      if (budget.status() != WorkStatus::Ready) {
        return finish(interrupted(), "planning interrupted");
      }
      result.roi = MakeRoi(*snapshot, seed.spline, config, attempt);
      ++result.roi_attempts;
      time = Clock::now();
      PlanningMapView view(snapshot, result.roi, config.half_extent, budget, config.max_roi_voxels);
      result.timings.view_ms += Elapsed(time);
      if (!view.pointFree(request.start.position)) {
        return finish(PlanStatus::StartBlocked,
                      "start intersects occupied/inflated cells or lies outside planning view");
      }
      if (!view.pointFree(request.goal.position)) {
        return finish(PlanStatus::GoalBlocked,
                      "goal intersects occupied/inflated cells or lies outside planning view");
      }
      // 保留已完整证明可行的初值，防止平滑优化丢弃人工门的合法路线。
      time = Clock::now();
      const auto seed_validation =
          TrajectoryValidator{}.validate(view, seed.spline, request, config, budget);
      result.timings.validation_ms += Elapsed(time);
      if (budget.status() != WorkStatus::Ready) {
        return finish(interrupted(), "seed validation interrupted");
      }
      const bool feasible_seed = seed_validation.status == ValidationStatus::Valid;
      auto reject = [&](PlanStatus status, const std::string& reason) {
        if (feasible_seed && budget.status() == WorkStatus::Ready) {
          const auto validation_started = Clock::now();
          const auto fallback =
              TrajectoryValidator{}.validate(view, seed.spline, request, config, budget);
          result.timings.validation_ms += Elapsed(validation_started);
          if (budget.status() != WorkStatus::Ready) {
            return finish(interrupted(), "fallback validation interrupted");
          }
          if (fallback.status == ValidationStatus::Valid) {
            result.validation = fallback;
            result.trajectory = seed.spline;
            result.selected_candidate = CandidateSource::SeedFallback;
            return finish(PlanStatus::Success,
                          "fully validated seed retained after optimizer rejection: " + reason);
          }
        }
        return finish(status, reason);
      };
      Bspline current = seed.spline;
      std::vector<ProxyConstraint> constraints;
      std::vector<int> forced;
      bool retry_roi = false;
      bool refine = false;
      int time_adjustments = 0;
      // 每轮固定碰撞代理进行一次优化，再由独立验收器决定接受、重定时或重启。
      for (int round = 0; round <= config.max_restarts + config.max_time_adjustments; ++round) {
        if (budget.status() != WorkStatus::Ready) {
          return finish(interrupted(), "planning interrupted");
        }
        time = Clock::now();
        const auto built =
            CollisionConstraintBuilder{}.build(view, current, config, budget, forced);
        result.timings.constraints_ms += Elapsed(time);
        result.astar_calls += built.astar_calls;
        result.collision_segments.insert(result.collision_segments.end(), built.segments.begin(),
                                         built.segments.end());
        if (budget.status() != WorkStatus::Ready) {
          return finish(interrupted(), built.reason);
        }
        if (built.status == ConstraintStatus::SearchFailed) {
          if (attempt + 1 < attempts) {
            retry_roi = true;
            break;
          }
          return finish(PlanStatus::NoPath,
                        built.reason + " (bounded ROI; not a global impossibility proof)");
        }
        if (built.status == ConstraintStatus::ResourceLimit) {
          return finish(PlanStatus::ResourceLimit, built.reason);
        }
        if (built.status != ConstraintStatus::NoCollision &&
            built.status != ConstraintStatus::ConstraintsReady) {
          return finish(PlanStatus::ConstraintFailure, built.reason);
        }
        constraints.insert(constraints.end(), built.constraints.begin(), built.constraints.end());
        if (constraints.size() > config.max_control_points * 64) {
          return finish(PlanStatus::ResourceLimit, "too many accumulated collision proxies");
        }
        time = Clock::now();
        const Bspline reference = current;
        const auto optimized = ReboundOptimizer{}.optimize(current, constraints, config, budget,
                                                           refine ? &reference : nullptr);
        result.timings.optimization_ms += Elapsed(time);
        result.optimizer_status = optimized.status;
        result.solver_code = optimized.solver_code;
        result.evaluations += optimized.evaluations;
        result.iterations += optimized.iterations;
        result.smoothness_cost = optimized.cost.smoothness;
        result.collision_cost = optimized.cost.collision;
        result.feasibility_cost = optimized.cost.feasibility;
        result.fitness_cost = optimized.cost.fitness;
        if (result.evaluations == optimized.evaluations) {
          result.initial_cost = optimized.initial_cost;
        }
        result.final_cost = optimized.final_cost;
        if (budget.status() != WorkStatus::Ready) {
          return finish(interrupted(), "optimizer interrupted");
        }
        if (!optimized.spline) {
          return reject(PlanStatus::OptimizerFailure, toString(optimized.status));
        }
        current = *optimized.spline;
        time = Clock::now();
        // Native EGO checks dynamics once, then accepts a collision-free refine.
        result.validation = TrajectoryValidator{}.validate(view, current, request, config, budget,
                                                           time_adjustments == 0);
        result.timings.validation_ms += Elapsed(time);
        result.constraints = constraints;
        if (budget.status() != WorkStatus::Ready) {
          return finish(interrupted(), "validation interrupted");
        }
        if (result.validation.status == ValidationStatus::Valid) {
          result.trajectory = current;
          result.selected_candidate = CandidateSource::Optimized;
          return finish(
              PlanStatus::Success,
              "candidate verified on frozen snapshot; live use requires latest-map revalidation");
        }
        if (result.validation.status == ValidationStatus::DynamicsExceeded &&
            time_adjustments == 0 && config.max_time_adjustments > 0) {
          ++time_adjustments;
          ++result.time_adjustments;
          const auto stretched = current.lengthenTime(result.validation.time_stretch_ratio);
          const int segments = static_cast<int>(current.controlPoints().cols()) - 3;
          const double interval = stretched.duration() / segments;
          if (stretched.duration() > config.max_duration) {
            return reject(PlanStatus::ValidationFailure,
                          "required duration exceeds experiment limit");
          }
          std::vector<Vec3> samples;
          for (double t = 0.; t <= stretched.duration() + 1e-4; t += interval)
            samples.push_back(stretched.evaluate(t));
          current = Bspline::Parameterize(samples, seed.boundary, interval);
          forced.clear();
          refine = true;
          continue;
        }
        if (result.validation.status == ValidationStatus::Collision &&
            result.restarts < config.max_restarts) {
          ++result.restarts;
          forced = {result.validation.collision_span};
          refine = false;
          continue;
        }
        if (result.validation.status == ValidationStatus::Unverified && attempt + 1 < attempts) {
          retry_roi = true;
          break;
        }
        return reject(PlanStatus::ValidationFailure, toString(result.validation.status));
      }
      if (!retry_roi) {
        return reject(PlanStatus::ValidationFailure,
                      "bounded optimization restart count exhausted");
      }
      // view和本轮工作区在此析构；下一次尝试不同时持有两个派生地图掩码。
    }
    return finish(PlanStatus::NoPath, "bounded ROI attempts exhausted");
  } catch (const std::bad_alloc&) {
    return finish(PlanStatus::ResourceLimit, "planning allocation failed");
  } catch (const std::length_error& e) {
    return finish(PlanStatus::ResourceLimit, e.what());
  } catch (const std::exception& e) {
    if (budget.status() != WorkStatus::Ready) {
      return finish(interrupted(), e.what());
    }
    return finish(PlanStatus::InvalidInput, e.what());
  }
}
}  // namespace ego_planner
