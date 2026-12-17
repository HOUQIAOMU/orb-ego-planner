#pragma once

#include <opencv2/core.hpp>

#include <chrono>
#include <cstdint>
#include <memory>
#include <stdexcept>

namespace ego_camera {

using SteadyClock = std::chrono::steady_clock;

// 图像由帧持有，发布后只读。两路时间戳使用同一时间轴，保留各自的采集时刻。
struct RGBDFrame {
  cv::Mat color, depth;
  double color_sec = 0, depth_sec = 0;
  std::uint64_t color_number = 0, depth_number = 0, index = 0;
  int color_domain = 0, depth_domain = 0;
  SteadyClock::time_point received, enqueued;

  void validate(int width, int height) const {
    if (color.type() != CV_8UC3 || depth.type() != CV_16UC1 ||
        color.size() != cv::Size(width, height) || depth.size() != color.size()) {
      throw std::runtime_error("RGB-D encoding or size changed");
    }
  }
};

using FramePtr = std::shared_ptr<const RGBDFrame>;

}  // namespace ego_camera
