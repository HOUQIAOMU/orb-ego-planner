#include <ego_occupancy/camera_model.h>

#include <opencv2/calib3d.hpp>

#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <vector>

namespace ego_occupancy {
namespace {

double Number(const cv::FileStorage& storage, const char* name) {
  const auto node = storage[name];
  if (node.empty() || (!node.isInt() && !node.isReal())) {
    throw std::invalid_argument(std::string("missing numeric camera/config key: ") + name);
  }

  const double value = static_cast<double>(node);
  if (!std::isfinite(value)) {
    throw std::invalid_argument(std::string("nonfinite key: ") + name);
  }
  return value;
}

}  // namespace

std::vector<Eigen::Vector3d> calibratedRays(const CameraModel& camera) {
  if (camera.width <= 0 || camera.height <= 0 ||
      static_cast<std::int64_t>(camera.width) * camera.height > 16'000'000 ||
      camera.stride <= 0 || !std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
      camera.fx <= 0 || camera.fy <= 0 || !std::isfinite(camera.cx) ||
      !std::isfinite(camera.cy) || !std::isfinite(camera.depth_scale) ||
      camera.depth_scale <= 0 || !std::isfinite(camera.min_depth) ||
      !std::isfinite(camera.max_depth) || camera.min_depth <= 0 ||
      camera.max_depth <= camera.min_depth) {
    throw std::invalid_argument("invalid depth camera model");
  }

  for (const double coefficient : camera.distortion) {
    if (!std::isfinite(coefficient)) {
      throw std::invalid_argument("nonfinite distortion");
    }
  }
  if (camera.distortion_model != "rectified" &&
      camera.distortion_model != "brown_conrady") {
    throw std::invalid_argument("unsupported depth projection model");
  }
  if (camera.distortion_model == "rectified") {
    for (const double coefficient : camera.distortion) {
      if (coefficient != 0.0) {
        throw std::invalid_argument("rectified model with nonzero distortion");
      }
    }
  }

  std::vector<cv::Point2d> pixels;
  pixels.reserve(static_cast<std::size_t>(camera.width) * camera.height);
  for (int v = 0; v < camera.height; v += camera.stride) {
    for (int u = 0; u < camera.width; u += camera.stride) {
      pixels.emplace_back(u, v);
    }
  }

  std::vector<cv::Point2d> normalized;
  if (camera.distortion_model == "brown_conrady") {
    const cv::Matx33d intrinsics(camera.fx, 0, camera.cx, 0, camera.fy, camera.cy, 0, 0, 1);
    const cv::Mat distortion(1, 5, CV_64F,
                             const_cast<double*>(camera.distortion.data()));
    cv::undistortPoints(pixels, normalized, intrinsics, distortion);
  } else {
    for (const auto& pixel : pixels) {
      normalized.emplace_back((pixel.x - camera.cx) / camera.fx,
                              (pixel.y - camera.cy) / camera.fy);
    }
  }

  std::vector<Eigen::Vector3d> rays;
  rays.reserve(normalized.size());
  for (const auto& pixel : normalized) {
    const Eigen::Vector3d ray(pixel.x, pixel.y, 1.0);
    if (!ray.allFinite()) {
      throw std::invalid_argument("invalid calibrated ray");
    }
    rays.push_back(ray);
  }
  return rays;
}

CameraModel readCameraModel(const std::string& path, int stride) {
  cv::FileStorage storage(path, cv::FileStorage::READ);
  if (!storage.isOpened()) {
    throw std::invalid_argument("cannot open camera YAML: " + path);
  }

  if (!storage["File.version"].isString()) {
    throw std::invalid_argument("camera YAML requires string File.version=1.0");
  }
  std::string version;
  storage["File.version"] >> version;
  if (version != "1.0") {
    throw std::invalid_argument("unsupported camera File.version");
  }

  std::string type;
  storage["Camera.type"] >> type;
  if (type != "Rectified") {
    throw std::invalid_argument("first ORB entry requires verified Rectified camera YAML");
  }

  for (const char* key : {"Camera.newWidth", "Camera.newHeight", "System.LoadAtlasFromFile",
                          "System.SaveAtlasToFile"}) {
    if (!storage[key].empty()) {
      throw std::invalid_argument(std::string("unsupported camera key: ") + key);
    }
  }

  if (Number(storage, "Camera.RGB") != 0) {
    throw std::invalid_argument("expected BGR input (Camera.RGB=0)");
  }

  CameraModel camera;
  const double width = Number(storage, "Camera.width");
  const double height = Number(storage, "Camera.height");
  if (width < 1 || height < 1 || width > 10000 || height > 10000 ||
      std::floor(width) != width || std::floor(height) != height) {
    throw std::invalid_argument("invalid camera dimensions");
  }

  camera.width = static_cast<int>(width);
  camera.height = static_cast<int>(height);
  camera.fx = Number(storage, "Camera1.fx");
  camera.fy = Number(storage, "Camera1.fy");
  camera.cx = Number(storage, "Camera1.cx");
  camera.cy = Number(storage, "Camera1.cy");
  camera.depth_scale = 1.0 / Number(storage, "RGBD.DepthMapFactor");
  camera.stride = stride;

  // 预检也覆盖标定和射线有效性，保持 --check 的检查范围。
  calibratedRays(camera);
  return camera;
}

}  // namespace ego_occupancy
