#pragma once

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <memory>
#include <optional>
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
  cv::Mat depth;  // 共享由 OpenCV 持有的图像，提交后只读。
  double timestamp;  // 深度图测量时间，与里程计使用同一时间轴。
  std::uint64_t index;
  TimePoint received;
};

class MappingWorker {
 public:
  MappingWorker(const Config& config, const CameraModel& camera,
                const ego_odometry::Odometry& odometry, const Eigen::Isometry3d& T_B_C,
                const std::filesystem::path& diagnostics = {}, double mapping_hz = 0.0);
  ~MappingWorker();

  MappingWorker(const MappingWorker&) = delete;
  MappingWorker& operator=(const MappingWorker&) = delete;

  // 返回 true 表示已入队。后台按深度测量时间限频，mapping_hz 为 0 时不限频。
  bool submit(const DepthFrame& frame);
  // 新位姿到达时唤醒等待中的深度帧，即便本次没有新深度图。
  void notifyOdometry();
  // 只等本轮可匹配的数据处理完，回放线程还需要继续提供后续位姿。
  void waitUntilIdle();
  // 新世界系已知首个位姿时刻时，保留从该时刻起提前到达的深度帧。
  void resetWorld(std::uint64_t world_id, SourceStamp source = {},
                  std::optional<double> first_pose_sec = std::nullopt);
  void stop();

  MapReader reader() const;
  WorkerStats stats() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ego_occupancy
