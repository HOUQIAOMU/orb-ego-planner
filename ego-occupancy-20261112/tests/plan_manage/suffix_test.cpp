#include <ego_planner/trajectory_validator.h>
#include "test_support.h"
using namespace ego_planner;
using namespace planning_test;
namespace occ = ego_occupancy;

WorkBudget Budget() {
  return {Clock::now() + std::chrono::seconds(2), nullptr};
}

int main() {
  try {
    PlanningConfig cfg;
    cfg.half_extent.setZero();
    Eigen::MatrixXd controls(3, 4);
    for (int i = 0; i < 4; ++i) {
      controls.col(i) = Vec3(.25 + i, .55, .55);
    }
    Eigen::VectorXd knots(8);
    for (int i = 0; i < 8; ++i) {
      knots[i] = 10 + i;
    }
    Bspline curve(controls, 3, knots);
    auto run = [&](int obstacle, double begin, PlanningConfig c) {
      auto map = MakeMap({40, 12, 12}, .1, Vec3::Zero(), [=](Index p) {
        return p.x() == obstacle ? occ::VoxelState::Occupied : occ::VoxelState::Free;
      });
      PlanningMapView view(map, {Index::Zero(), map->dimensions()}, c.half_extent, Budget());
      return TrajectoryValidator{}.validateCollisionSuffix(view, curve, begin, c, Budget());
    };
    // 同一原始 span：裁剪点前的障碍忽略，后方障碍不得被整段丢掉。
    CHECK(run(14, 0, cfg).status != ValidationStatus::Valid);
    auto behind = run(14, .5, cfg);
    CHECK(behind.status == ValidationStatus::Valid && behind.verified_until_s == 1);
    auto ahead = run(19, .5, cfg);
    CHECK(ahead.status == ValidationStatus::Collision ||
          ahead.status == ValidationStatus::Unverified);
    CHECK(ahead.verified_until_s > .5 && ahead.verified_until_s < .66);
    CHECK(ahead.collision_begin == ahead.verified_until_s);
    CHECK(ahead.collision_begin >= .5 && ahead.collision_end <= 1);
    CHECK(run(17, .5, cfg).verified_until_s == .5);
    CHECK(run(19, 1, cfg).status == ValidationStatus::Valid);
    CHECK(run(22, 1, cfg).status == ValidationStatus::Collision);
    CHECK(run(-1, -.001, cfg).status == ValidationStatus::InvalidInput);
    CHECK(run(-1, 1.001, cfg).status == ValidationStatus::InvalidInput);
    CHECK(run(-1, std::numeric_limits<double>::quiet_NaN(), cfg).status ==
          ValidationStatus::InvalidInput);
    auto low = cfg;
    low.max_validation_visits = 1;
    auto exhausted = run(-1, .5, low);
    CHECK(exhausted.status == ValidationStatus::Unverified && exhausted.verified_until_s == .5);
    // 内部节点从后一个 span 开始；真实节点带非零时间原点。
    Eigen::MatrixXd longer(3, 6);
    for (int i = 0; i < 6; ++i) {
      longer.col(i) = Vec3(.25 + i * .5, .55, .55);
    }
    Bspline multi(longer, 3, 1.);
    auto map = MakeMap({40, 12, 12}, .1, Vec3::Zero(), [](Index p) {
      return p.x() == 9 ? occ::VoxelState::Occupied : occ::VoxelState::Free;
    });
    PlanningMapView view(map, {Index::Zero(), map->dimensions()}, cfg.half_extent, Budget());
    CHECK(TrajectoryValidator{}.validateCollisionSuffix(view, multi, 1, cfg, Budget()).status ==
          ValidationStatus::Valid);
    std::atomic<bool> cancel{true};
    CHECK(TrajectoryValidator{}
              .validateCollisionSuffix(view, multi, 1, cfg,
                                       {Clock::now() + std::chrono::seconds(1), &cancel})
              .status == ValidationStatus::Cancelled);
    std::cout << "PASS suffix: split same span, prefix frontier, knots, endpoint, range, budget\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
