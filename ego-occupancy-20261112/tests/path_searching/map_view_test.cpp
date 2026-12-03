#include "test_support.h"
#include <ego_planner/planning_map_view.h>
#include <ego_planner/astar.h>
#include <limits>
using namespace ego_planner;
using namespace planning_test;
using ego_occupancy::VoxelState;

int main() {
  try {
    auto map = FreeMap();
    PlanningMapView free(map, {{0, 0, 0}, {9, 9, 9}}, Vec3::Zero());
    CHECK(!free.blocked({4, 4, 4}));
    CHECK(free.blocked({-1, 4, 4}));
    CHECK(free.snapshot().worldToIndex(Vec3(-.2, -.2, -.2)).value() == Index(0, 0, 0));
    CHECK(!free.snapshot().worldToIndex(Vec3(-.226, 0, 0)));
    auto special = MakeMap({9, 9, 9}, .05, {-.225, -.225, -.225}, [](Index i) {
      if (i == Index(4, 4, 4)) {
        return VoxelState::Occupied;
      }
      if (i == Index(7, 4, 4)) {
        return VoxelState::Unknown;
      }
      return VoxelState::Free;
    });
    PlanningMapView raw(special, {{0, 0, 0}, {9, 9, 9}}, Vec3::Zero());
    CHECK(raw.blocked({4, 4, 4}));
    CHECK(!raw.blocked({7, 4, 4}));  // Unknown 单独不构成障碍。
    CHECK(raw.pointFree(special->indexToWorld({7, 4, 4})));
    CHECK(!raw.edgeFree({3, 4, 4}, {4, 5, 4}));
    CHECK(!raw.edgeFree({2, 2, 2}, {4, 2, 2}));
    CHECK(raw.edgeFree({1, 1, 1}, {2, 2, 2}));
    auto inflated =
        MakeMap({9, 9, 9}, .05, Vec3::Zero(), [](Index) { return VoxelState::Free; }, true);
    PlanningMapView preinflated(inflated, {{0, 0, 0}, {9, 9, 9}}, Vec3::Zero());
    CHECK(preinflated.blocked({4, 4, 4}));  // raw Free 不能覆盖已有膨胀标记。
    auto selective = MakeMap(
        {9, 9, 9}, .05, Vec3::Zero(), [](Index) { return VoxelState::Unknown; }, false,
        [](Index p) { return p == Index(4, 4, 4); });
    PlanningMapView body(selective, {{0, 0, 0}, {9, 9, 9}}, Vec3(.1, .1, .1));
    CHECK(body.blocked({4, 4, 4}));
    CHECK(!body.blocked({3, 4, 4}));  // 不再把已有膨胀区向外重复膨胀。
    CHECK(!body.blocked({0, 0, 0}));
    CHECK(body.pointFree(selective->indexToWorld({3, 4, 4})));
    // 不论 half_extent 是否为零，闭合接触到已有膨胀体素都必须拒绝。
    CHECK(!body.pointFree(Vec3(.25, .225, .225)));
    CHECK(!body.pointFree(Vec3(0, .225, .225)));
    // 大世界坐标的相减舍入不能漏掉相邻膨胀体素的面、棱、角接触。
    const Vec3 translated_origin(-4, -2, -4);
    auto translated = MakeMap(
        {9, 9, 9}, .05, translated_origin, [](Index) { return VoxelState::Unknown; }, false,
        [](Index p) { return p == Index(1, 1, 1); });
    PlanningMapView translated_view(translated, {{0, 0, 0}, {9, 9, 9}}, Vec3::Constant(.05));
    for (int bits = 1; bits < 8; ++bits) {
      Vec3 grid = Vec3::Constant(1.5);
      for (int axis = 0; axis < 3; ++axis) {
        if (bits & (1 << axis)) {
          grid[axis] = 1.;
        }
      }
      CHECK(!translated_view.pointFree(translated_origin + .05 * grid));
    }
    Reject([&] { PlanningMapView bad(map, {{0, 0, 0}, {9, 9, 9}}, Vec3(-1, 0, 0)); });
    Reject([&] { PlanningMapView bad(map, {{0, 0, 0}, {10, 9, 9}}, Vec3::Zero()); });
    Reject([&] { PlanningMapView bad(map, {{0, 0, 0}, {9, 9, 9}}, Vec3::Zero(), {}, 10); });
    Reject([&] { PlanningMapView bad(nullptr, {{0, 0, 0}, {1, 1, 1}}, Vec3::Zero()); });
    std::atomic<bool> stop{true};
    Reject([&] {
      PlanningMapView bad(map, {{0, 0, 0}, {9, 9, 9}}, Vec3::Zero(),
                          {Clock::now() + std::chrono::seconds(1), &stop});
    });
    Reject([&] {
      PlanningMapView bad(map, {{0, 0, 0}, {9, 9, 9}}, Vec3::Zero(), {Clock::now(), nullptr});
    });
    auto full_map =
        MakeMap({160, 80, 160}, .05, Vec3(-4, -2, -4), [](Index) { return VoxelState::Unknown; });
    PlanningMapView full(full_map, {{0, 0, 0}, {160, 80, 160}}, Vec3(.1, .1, .1),
                         {Clock::now() + std::chrono::seconds(10), nullptr});
    CHECK(!full.blocked({80, 40, 80}));
    CHECK(!full.blocked({0, 40, 80}));
    const auto path = Astar{}.search(full, full.snapshot().indexToWorld({80, 40, 80}),
                                     full.snapshot().indexToWorld({82, 40, 80}), {},
                                     {Clock::now() + std::chrono::seconds(10), nullptr});
    CHECK(path.status == SearchStatus::Success && std::abs(path.length_m - .1) < 1e-10);
    std::cout
        << "PASS preinflated view: Unknown allowed, occupied/inflated blocked, no double inflation, contacts and budgets\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
