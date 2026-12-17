#pragma once

#include <Eigen/Core>

#include <array>
#include <string>
#include <vector>

namespace ego_occupancy {

struct CameraModel {
  int width = 0;
  int height = 0;
  int stride = 2;
  double fx = 0.0;
  double fy = 0.0;
  double cx = 0.0;
  double cy = 0.0;
  double depth_scale = 0.0;
  double min_depth = 0.2;
  double max_depth = 8.0;
  std::string distortion_model = "rectified";
  std::array<double, 5> distortion{};
};

CameraModel readCameraModel(const std::string& yaml, int stride = 2);

// 按标定和采样步长预计算相机坐标系射线，顺序与深度像素遍历一致。
std::vector<Eigen::Vector3d> calibratedRays(const CameraModel& camera);

}  // namespace ego_occupancy
