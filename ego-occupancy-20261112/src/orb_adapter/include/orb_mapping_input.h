#pragma once

#include <ego_occupancy/worker.h>

#include <mutex>
#include <optional>

#include "odometry_frame.h"

namespace ego_planner::app {

// ORB 的回环、重定位通知只在应用边界处理。此对象必须先于建图线程销毁。
class OrbMappingInput {
 public:
  OrbMappingInput(ego_odometry::Odometry& odometry, ego_occupancy::MappingWorker& mapping)
      : odometry_(odometry), mapping_(mapping) {
    ego_pose_bridge::SetObserver(
        [](void* context, std::uint64_t, const char*) {
          static_cast<OrbMappingInput*>(context)->invalidateWorld();
        },
        this);
  }

  ~OrbMappingInput() {
    ego_pose_bridge::SetObserver(nullptr, nullptr);
  }

  OrbMappingInput(const OrbMappingInput&) = delete;
  OrbMappingInput& operator=(const OrbMappingInput&) = delete;

  // 返回本次深度图所属的世界系编号。失效样本只隔断插值，保留已建地图。
  std::optional<std::uint64_t> update(const TrackingFrame& frame, double timestamp) {
    std::lock_guard<std::mutex> lock(mutex_);
    const auto& pose = frame.pose;
    if (!frame.verified || !ego_pose_bridge::IsCurrent(pose)) {
      if (source_) {
        ego_odometry::OdometryState lost;
        lost.capture_sec = timestamp;
        lost.world_id = world_id_;
        odometry_.update(lost);
      }
      return std::nullopt;
    }

    const ego_occupancy::SourceStamp source{pose.session, pose.map_token, pose.revision};
    if (!source_ || source != *source_) {
      source_ = source;
      mapping_.resetWorld(++world_id_, source);
    }

    ego_odometry::OdometryState state;
    if (frame.odometry) {
      state = *frame.odometry;
    } else {
      // 兼容不带里程计配置的光学坐标系回放，此时机体与相机重合。
      const Eigen::Map<const Eigen::Matrix4f> T_W_C(pose.T_world_camera.data());
      state.capture_sec = timestamp;
      state.position_w_m = T_W_C.block<3, 1>(0, 3).cast<double>();
      state.orientation_w_body =
          Eigen::Quaterniond(T_W_C.block<3, 3>(0, 0).cast<double>()).normalized();
      state.pose_valid = true;
    }
    state.world_id = world_id_;
    odometry_.update(state);
    mapping_.notifyOdometry();
    return world_id_;
  }

 private:
  void invalidateWorld() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (source_) {
      source_.reset();
      mapping_.resetWorld(++world_id_);
      odometry_.reset();
    }
  }

  std::mutex mutex_;
  ego_odometry::Odometry& odometry_;
  ego_occupancy::MappingWorker& mapping_;
  std::uint64_t world_id_ = 0;
  std::optional<ego_occupancy::SourceStamp> source_;
};

}  // namespace ego_planner::app
