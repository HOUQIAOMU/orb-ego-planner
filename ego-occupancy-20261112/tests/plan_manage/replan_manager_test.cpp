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
    cfg.nominal_speed = .5;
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
          cfg.boundary_tolerance);
    std::cout
        << "PASS global reference, nonzero local velocity, rollback, terminal goal and real solve\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
