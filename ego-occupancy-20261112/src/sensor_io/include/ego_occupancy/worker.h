#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <string>

#include <ego_odometry/odometry.h>
#include <ego_occupancy/depth.h>

namespace ego_occupancy {

struct WorkerStats {
  std::uint64_t submitted = 0;
  std::uint64_t fused = 0;
  std::uint64_t rejected = 0;
  std::uint64_t dropped = 0;
  std::uint64_t publish_skipped = 0;
  std::uint64_t source_events = 0;
  double last_fuse_ms = 0.0;
  double last_inflate_ms = 0.0;
  double last_publish_ms = 0.0;
  double last_age_ms = 0.0;
  std::string error;
};

struct DepthFrame {
  cv::Mat depth;
  double timestamp;  // 深度图测量时间，与里程计使用同一时间轴。
  std::uint64_t index;
  TimePoint received;
  std::uint64_t world_id = 0;
};

class MappingWorker {
 public:
  MappingWorker(const Config& config, const CameraModel& camera,
                const ego_odometry::Odometry& odometry, const Eigen::Isometry3d& T_B_C,
                const std::filesystem::path& diagnostics = {});
  ~MappingWorker();

  MappingWorker(const MappingWorker&) = delete;
  MappingWorker& operator=(const MappingWorker&) = delete;

  bool submit(const DepthFrame& frame);
  // 新位姿到达时唤醒等待中的深度帧，即便本次没有新深度图。
  void notifyOdometry();
  // 只等本轮可匹配的数据处理完，回放线程还需要继续提供后续位姿。
  void waitUntilIdle();
  // source 仅用于兼容现有地图快照、显示与预览的来源标记。
  void resetWorld(std::uint64_t world_id, SourceStamp source = {});
  void stop();

  MapReader reader() const;
  WorkerStats stats() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ego_occupancy
