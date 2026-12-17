#pragma once

#include "rgbd_frame.h"

#include <ego_occupancy/camera_model.h>

#include <cstddef>
#include <filesystem>
#include <vector>

namespace ego_occupancy {

// 预检只解析配对清单和首帧，运行时按需读图，保留数据集的测量时间。
class ReplaySource {
 public:
  ReplaySource(const std::filesystem::path& dataset, const CameraModel& camera, int max_frames);
  std::size_t size() const { return inputs_.size(); }
  ego_camera::FramePtr next();

 private:
  struct Input {
    double color_sec, depth_sec;
    std::filesystem::path color, depth;
  };

  ego_camera::FramePtr readFrame(std::size_t index) const;

  std::vector<Input> inputs_;
  std::size_t index_ = 0;
  int width_, height_;
  int max_frames_;
};

}  // namespace ego_occupancy
