#pragma once

#include <filesystem>
#include <optional>
#include <string>

namespace ego_occupancy {

enum class CameraBackend { RealSense, Orbbec };

// 实时采集和录制只依赖这些参数，不需要规划、定位或显示配置。
struct CameraOptions {
  CameraBackend camera_backend = CameraBackend::RealSense;
  std::string serial;
  std::filesystem::path camera;
  std::filesystem::path output;
  int warmup = 30;
  int max_frames = 0;
  std::optional<double> record_hz;
  bool orbbec_timing = false;
};

}  // namespace ego_occupancy
