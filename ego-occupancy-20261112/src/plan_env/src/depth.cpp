#include <ego_occupancy/depth.h>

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

DepthProjector::DepthProjector(const CameraModel& camera)
    : camera_(camera), rays_(calibratedRays(camera)) {}

RayObservation DepthProjector::project(const cv::Mat& depth,
                                       const Eigen::Isometry3d& pose,
                                       SourceStamp source,
                                       std::uint64_t frame_index,
                                       double timestamp_sec,
                                       TimePoint received) const {
  if (depth.cols != camera_.width || depth.rows != camera_.height ||
      (depth.type() != CV_16UC1 && depth.type() != CV_32FC1)) {
    throw std::invalid_argument("depth size/encoding differs from calibration");
  }

  if (!pose.matrix().allFinite() || !std::isfinite(timestamp_sec) || timestamp_sec < 0 ||
      (pose.linear().transpose() * pose.linear() - Eigen::Matrix3d::Identity()).norm() >
          1e-5 ||
      std::abs(pose.linear().determinant() - 1.0) > 1e-5 ||
      (pose.matrix().row(3) - Eigen::RowVector4d(0, 0, 0, 1)).norm() > 1e-8) {
    throw std::invalid_argument("invalid rigid pose or timestamp");
  }

  RayObservation observation;
  observation.source = source;
  observation.frame_index = frame_index;
  observation.timestamp_sec = timestamp_sec;
  observation.received = received;
  observation.origin = pose.translation();
  observation.rays.reserve(rays_.size());

  std::size_t ray_index = 0;
  for (int v = 0; v < camera_.height; v += camera_.stride) {
    for (int u = 0; u < camera_.width; u += camera_.stride, ++ray_index) {
      const double z = depth.type() == CV_16UC1
                           ? depth.at<std::uint16_t>(v, u) * camera_.depth_scale
                           : static_cast<double>(depth.at<float>(v, u));
      if (!std::isfinite(z) || z < camera_.min_depth || z > camera_.max_depth) {
        continue;
      }

      const Vec3 point = pose * (rays_[ray_index] * z);
      if (point.allFinite()) {
        observation.rays.push_back({point, true});
      }
    }
  }

  return observation;
}

Config readMapConfig(const std::string& path) {
  cv::FileStorage storage(path, cv::FileStorage::READ);
  if (!storage.isOpened()) {
    throw std::invalid_argument("cannot open map YAML: " + path);
  }

  const auto readVector = [&storage](const char* name) {
    const auto node = storage[name];
    if (!node.isSeq() || node.size() != 3) {
      throw std::invalid_argument(std::string("expected 3-vector: ") + name);
    }

    Vec3 value;
    for (int i = 0; i < 3; ++i) {
      if (!node[i].isInt() && !node[i].isReal()) {
        throw std::invalid_argument("nonnumeric vector");
      }
      value[i] = static_cast<double>(node[i]);
    }
    return value;
  };

  Config config;
  config.size = readVector("size_m");
  config.inflation = readVector("inflation_m");
  config.resolution = Number(storage, "resolution_m");
  config.min_ray_length = Number(storage, "min_ray_m");
  config.max_ray_length = Number(storage, "max_ray_m");
  config.max_age_sec = Number(storage, "max_age_sec");
  config.p_hit = Number(storage, "p_hit");
  config.p_miss = Number(storage, "p_miss");
  config.p_min = Number(storage, "p_min");
  config.p_max = Number(storage, "p_max");
  config.p_free = Number(storage, "p_free");
  config.p_occ = Number(storage, "p_occ");
  storage["frame_id"] >> config.frame_id;
  return config;
}

}  // namespace ego_occupancy
