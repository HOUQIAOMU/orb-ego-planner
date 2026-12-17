#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>

#include "rgbd_frame.h"
#include <ego_occupancy/camera_model.h>
#include <ego_occupancy/camera_options.h>

namespace ego_occupancy {

struct LiveStats {
  std::uint64_t captured = 0;
  std::uint64_t recorded = 0;
  std::uint64_t pair_rejected = 0;
  std::uint64_t color_gaps = 0;
  std::uint64_t depth_gaps = 0;
  std::uint64_t slam_dropped = 0;
  std::uint64_t record_eligible = 0;
  std::uint64_t record_skipped_by_rate = 0;
  std::uint64_t record_queue_dropped = 0;
  std::size_t record_queue_high_water = 0;
  bool recording_failed = false;
};

// 预检只检查后端和帧率，不打开相机。
int checkLiveCamera(const CameraOptions& options);
std::filesystem::path cameraLockPath(const std::filesystem::path& root, CameraBackend backend);

// 按文件名占用设备或实时进程，锁的生命周期由应用装配顺序决定。
class CaptureLock {
 public:
  explicit CaptureLock(const std::filesystem::path& path);
  ~CaptureLock();
  CaptureLock(const CaptureLock&) = delete;
  CaptureLock& operator=(const CaptureLock&) = delete;

 private:
  int fd_;
};

class LiveSource {
 public:
  // 在采集线程中调用，回调只负责投递数据，不等待跟踪或建图完成。
  using DepthCallback = std::function<void(const ego_camera::RGBDFrame&)>;
  LiveSource(const CameraOptions& options, const CameraModel& camera, int fps,
             DepthCallback on_depth = {});
  ~LiveSource();

  bool next(ego_camera::FramePtr& frame, std::chrono::milliseconds timeout);
  bool finished() const;
  void stop();
  LiveStats stats() const;
  std::string error() const;
  std::string recordingError() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace ego_occupancy
