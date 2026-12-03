#include <ego_planner/planning_map_view.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace ego_planner {
namespace {
void CheckBudget(const WorkBudget& budget) {
  if (budget.status() == WorkStatus::Cancelled) {
    throw std::runtime_error("map view cancelled");
  }
  if (budget.status() == WorkStatus::Timeout) {
    throw std::runtime_error("map view timeout");
  }
}
}  // namespace

PlanningMapView::PlanningMapView(std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot,
                                 Roi roi, const Vec3& half_extent, WorkBudget budget,
                                 std::size_t maximum_voxels)
    : snapshot_(std::move(snapshot)), roi_(std::move(roi)), half_extent_(half_extent) {
  CheckBudget(budget);
  if (!snapshot_ || !half_extent.allFinite() || (half_extent.array() < 0).any()) {
    throw std::invalid_argument("invalid snapshot or body half extent");
  }
  if ((roi_.minimum.array() < 0).any() ||
      (roi_.maximum_exclusive.array() > snapshot_->dimensions().array()).any() ||
      (roi_.maximum_exclusive.array() <= roi_.minimum.array()).any()) {
    throw std::invalid_argument("ROI outside snapshot");
  }
  size_ = roi_.maximum_exclusive - roi_.minimum;
  std::size_t count = 1;
  for (int axis = 0; axis < 3; ++axis) {
    if (static_cast<std::size_t>(size_[axis]) > maximum_voxels / count) {
      throw std::length_error("planning ROI exceeds voxel budget");
    }
    count *= static_cast<std::size_t>(size_[axis]);
  }
  blocked_.resize(count);
  std::size_t visited = 0;
  for (int z = roi_.minimum.z(); z < roi_.maximum_exclusive.z(); ++z) {
    for (int y = roi_.minimum.y(); y < roi_.maximum_exclusive.y(); ++y) {
      for (int x = roi_.minimum.x(); x < roi_.maximum_exclusive.x(); ++x) {
        Index index(x, y, z);
        const auto voxel = snapshot_->query(index);
        // 与 EGO 的障碍膨胀查询一致：未膨胀 Unknown 可通行。
        // raw Occupied 兜底兼容未正确设置膨胀位的历史离线快照。
        blocked_[offset(index)] =
            voxel.inflated || voxel.state == ego_occupancy::VoxelState::Occupied;
        if ((++visited & 4095U) == 0) {
          CheckBudget(budget);
        }
      }
    }
  }
  // 地图层已按 inflation_m 膨胀；此处只复制掩码，不再叠加 half_extent。

  CheckBudget(budget);
}

std::size_t PlanningMapView::offset(const Index& index) const {
  const Index p = index - roi_.minimum;
  return static_cast<std::size_t>(p.x()) +
         static_cast<std::size_t>(size_.x()) *
             (static_cast<std::size_t>(p.y()) + static_cast<std::size_t>(size_.y()) * p.z());
}

bool PlanningMapView::blocked(const Index& index) const {
  if ((index.array() < roi_.minimum.array()).any() ||
      (index.array() >= roi_.maximum_exclusive.array()).any()) {
    return true;
  }
  return blocked_[offset(index)] != 0;
}

bool PlanningMapView::pointFree(const Vec3& point) const {
  const auto center = snapshot_->worldToIndex(point);
  if (!center || blocked(*center)) {
    return false;
  }
  const Vec3 grid = (point - snapshot_->origin()) / snapshot_->resolution();
  Index minimum, maximum;
  for (int axis = 0; axis < 3; ++axis) {
    // 与轨迹包围盒验证采用相同的尺度相关余量，覆盖 world-origin 相减的消去误差。
    const double roundoff =
        64 * std::numeric_limits<double>::epsilon() *
        std::max({1.0, std::abs(grid[axis]),
                  std::abs(snapshot_->origin()[axis] / snapshot_->resolution())});
    const double low = std::floor(grid[axis] - roundoff);
    const double high = std::floor(grid[axis] + roundoff);
    if (low < roi_.minimum[axis] || high >= roi_.maximum_exclusive[axis]) {
      return false;
    }
    minimum[axis] = static_cast<int>(low);
    maximum[axis] = static_cast<int>(high);
  }
  for (int x = minimum.x(); x <= maximum.x(); ++x) {
    for (int y = minimum.y(); y <= maximum.y(); ++y) {
      for (int z = minimum.z(); z <= maximum.z(); ++z) {
        if (blocked(Index(x, y, z))) {
          return false;
        }
      }
    }
  }
  return true;
}

bool PlanningMapView::edgeFree(const Index& from, const Index& to) const {
  // 仅接受同格或26邻接；所有轴组合均不得占据/膨胀，保守禁止对角穿角。
  const auto delta = (to.cast<long long>() - from.cast<long long>()).eval();
  if ((delta.array().abs() > 1).any() || blocked(from) || blocked(to)) {
    return false;
  }
  for (int bits = 0; bits < 8; ++bits) {
    Index index = from;
    for (int axis = 0; axis < 3; ++axis) {
      if (bits & (1 << axis)) {
        index[axis] = to[axis];
      }
    }
    if (blocked(index)) {
      return false;
    }
  }
  return true;
}
}  // namespace ego_planner
