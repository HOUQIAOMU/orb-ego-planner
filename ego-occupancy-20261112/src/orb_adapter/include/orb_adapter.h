#pragma once

#include <ego_occupancy/camera_pose.h>
#include <ego_odometry/tracked_state.h>

#include <filesystem>
#include <memory>
#include <optional>

namespace cv { class FileStorage; }
namespace ego_camera { struct RGBDFrame; }
namespace ego_odometry { class Odometry; }
namespace ego_occupancy { class MappingWorker; }

namespace ego_planner::app {

struct OrbResult {
  ego_occupancy::CameraPose pose;
  std::optional<ego_odometry::TrackedOdometry> odometry;
  bool verified;
  int tracking_state;
};

// 构造时只校验配置，允许 --check 在加载词典和启动跟踪线程之前返回。
class OrbAdapter {
 public:
  explicit OrbAdapter(const cv::FileStorage& config);
  ~OrbAdapter();

  const Eigen::Isometry3d& cameraToBody() const;
  void start(const std::filesystem::path& vocabulary, const std::filesystem::path& camera,
             const std::filesystem::path& output, ego_odometry::Odometry& odometry,
             ego_occupancy::MappingWorker& mapping);

  // 写入机体里程计，返回显示和规划需要的信息。
  OrbResult track(const ego_camera::RGBDFrame& frame, bool live);
  void closeLogs();

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ego_planner::app
