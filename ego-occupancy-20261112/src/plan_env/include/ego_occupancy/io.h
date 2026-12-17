#pragma once

#include <cstddef>
#include <filesystem>
#include <memory>

#include <ego_occupancy/map.h>

namespace ego_occupancy {

void saveSnapshot(const MapSnapshot& snapshot, const std::filesystem::path& path);

std::shared_ptr<const MapSnapshot> loadSnapshot(const std::filesystem::path& path,
                                                std::size_t max_voxels = 8'000'000);

void exportPly(const MapSnapshot& snapshot,
               const std::filesystem::path& path,
               bool inflated = false);

// 导出最终快照及占据、膨胀点云，并校验快照可以重新加载。
void saveMapResults(const MapSnapshot& snapshot, const std::filesystem::path& directory);

}  // namespace ego_occupancy
