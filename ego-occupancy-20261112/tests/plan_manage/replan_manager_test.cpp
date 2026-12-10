#include <ego_planner/planner_manager.h>

#include <iostream>

#include "test_support.h"
using namespace ego_planner;
using namespace planning_test;
namespace occ = ego_occupancy;

int main() {
  try {
    PlanningConfig cfg;
    cfg.half_extent.setZero();
    ReplanParameters params;
    params.planning_horizon_m = 1.2;
    BoundaryState start{Vec3(0, .05, .05), Vec3(.1, 0, 0), Vec3::Zero()};
    const Vec3 goal(3, .05, .05);
    const auto global = EGOPlannerManager{}.planGlobalTraj(start, goal, cfg);
    const auto free_map =
        MakeMap({55, 20, 20}, .1, {-1, -1, -1}, [](auto) { return occ::VoxelState::Free; });
    auto target = EGOPlannerManager{}.getLocalTarget(free_map, global, start, params, cfg, {});
    CHECK(target.valid);
    CHECK(!target.final_target);
    CHECK(target.boundary.position.x() >= 1.1 && target.boundary.position.x() <= 1.3);
    CHECK(target.boundary.velocity.x() > 0 && target.boundary.velocity.norm() <= .5 + 1e-9);
    CHECK(target.boundary.acceleration.isZero());
    CHECK(target.progress_time_s >= 0);
    auto blocked_map = MakeMap({55, 20, 20}, .1, {-1, -1, -1}, [](auto index) {
      return index.x() >= 20 && index.x() <= 25 ? occ::VoxelState::Occupied : occ::VoxelState::Free;
    });
    auto rollback = EGOPlannerManager{}.getLocalTarget(blocked_map, global, start, params, cfg, {});
    CHECK(rollback.valid && rollback.rolled_back);
    CHECK(rollback.boundary.position.x() < 1.0);
    CHECK(rollback.reference_time_s < target.reference_time_s);
    auto at_end = start;
    at_end.position.x() = 2.5;
    const auto terminal =
        EGOPlannerManager{}.getLocalTarget(free_map, global, at_end, params, cfg, {});
    CHECK(terminal.valid && terminal.final_target);
    CHECK(terminal.boundary.position.isApprox(goal));
    CHECK(terminal.boundary.velocity.isZero() && terminal.boundary.acceleration.isZero());
    auto unknown =
        MakeMap({55, 20, 20}, .1, {-1, -1, -1}, [](auto) { return occ::VoxelState::Unknown; });
    CHECK(EGOPlannerManager{}.getLocalTarget(unknown, global, start, params, cfg, {}).valid);
    auto no_free =
        MakeMap({55, 20, 20}, .1, {-1, -1, -1}, [](auto) { return occ::VoxelState::Occupied; });
    const auto missing =
        EGOPlannerManager{}.getLocalTarget(no_free, global, start, params, cfg, {});
    CHECK(!missing.valid && missing.reason == "NoTraversableLocalTarget");
    const auto result = EGOPlannerManager{}.reboundReplan(
        free_map, global, start, params, cfg, {Clock::now() + std::chrono::seconds(2), nullptr});
    CHECK(result.plan.status == PlanStatus::Success && result.plan.trajectory);
    CHECK(result.request.start.velocity.isApprox(Vec3(.1, 0, 0)));
    CHECK(result.request.goal.velocity.norm() > 0);
    CHECK((result.plan.trajectory->derivative().evaluate(0) - start.velocity).norm() <
          1e-2);
    for (double speed : {1., 1.5}) {
      cfg.max_velocity = speed;
      auto straight_start = start;
      const auto reference = EGOPlannerManager{}.planGlobalTraj(straight_start, goal, cfg);
      CHECK(std::abs(reference.reference.duration() - 12. / speed) < 1e-9);
      const auto first = EGOPlannerManager{}.reboundReplan(free_map, reference, straight_start,
                                                          params, cfg, {});
      CHECK(first.plan.status == PlanStatus::Success && first.plan.trajectory);
      const auto& old = *first.plan.trajectory;
      const double t = old.duration() * .35;
      straight_start = {old.evaluate(t), old.derivative().evaluate(t),
                         old.derivative().derivative().evaluate(t)};
      auto progressed = reference;
      progressed.last_progress_time_s = first.target.progress_time_s;
      const auto next = EGOPlannerManager{}.reboundReplan(free_map, progressed, straight_start,
                                                         params, cfg, {}, false, false, &old, t);
      CHECK(next.plan.status == PlanStatus::Success && next.plan.trajectory);
      const auto peak = [](const Bspline& curve) {
        double value = 0;
        const auto velocity = curve.derivative();
        for (int i = 0; i <= 100; ++i)
          value = std::max(value, velocity.evaluate(curve.duration() * i / 100).norm());
        return value;
      };
      std::cout << "straight v=" << speed << " first_peak=" << peak(old)
                << " next_peak=" << peak(*next.plan.trajectory) << " first_dt="
                << uniformInterval(*first.plan.initial_spline)
                << " first_T=" << old.duration() << " next_dt="
                << uniformInterval(*next.plan.initial_spline)
                << " next_T=" << next.plan.trajectory->duration() << '\n';
    }
    std::cout
        << "PASS global reference, nonzero local velocity, rollback, terminal goal and real solve\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
