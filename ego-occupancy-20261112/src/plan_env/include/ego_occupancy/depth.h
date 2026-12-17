#pragma once

#include <Eigen/Geometry>
#include <opencv2/core.hpp>

#include <cstdint>
#include <string>
#include <vector>

#include <ego_occupancy/camera_model.h>
#include <ego_occupancy/map.h>

namespace ego_occupancy {

class DepthProjector {
 public:
  explicit DepthProjector(const CameraModel& camera);

  RayObservation project(const cv::Mat& depth,
                         const Eigen::Isometry3d& T_grid_camera,
                         SourceStamp source,
                         std::uint64_t frame_index,
                         double timestamp_sec,
                         TimePoint received) const;

  const CameraModel& camera() const { return camera_; }

 private:
  CameraModel camera_;
  std::vector<Vec3> rays_;
};

Config readMapConfig(const std::string& yaml);

}  // namespace ego_occupancy
