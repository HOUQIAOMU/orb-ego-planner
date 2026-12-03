#pragma once
#include <ego_planner/planning_types.h>

#include <memory>
#include <vector>

namespace ego_planner {
/// 单轮只读查询：使用快照已有膨胀层；Unknown 未膨胀时可通行。
/// half_extent 是 ROI/开口等几何契约，不在本类重复膨胀；调用者提供已按所需尺寸膨胀的地图。
class PlanningMapView {
 public:
  PlanningMapView(std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot, Roi roi,
                  const Vec3& half_extent, WorkBudget budget = {},
                  std::size_t maximum_voxels = 4'000'000);
  bool blocked(const Index& index) const;
  /// 返回规划可通行性，不表示原始状态为 Free；格边界检查相邻占据/膨胀格的闭合接触。
  bool pointFree(const Vec3& point) const;
  bool edgeFree(const Index& from, const Index& to) const;

  const ego_occupancy::MapSnapshot& snapshot() const {
    return *snapshot_;
  }

  const Roi& roi() const {
    return roi_;
  }

  const Vec3& halfExtent() const {
    return half_extent_;
  }

  std::size_t voxelCount() const {
    return blocked_.size();
  }

 private:
  std::size_t offset(const Index& index) const;
  std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot_;
  Roi roi_;
  Vec3 half_extent_;
  Index size_;
  std::vector<std::uint8_t> blocked_;
};
}  // namespace ego_planner
