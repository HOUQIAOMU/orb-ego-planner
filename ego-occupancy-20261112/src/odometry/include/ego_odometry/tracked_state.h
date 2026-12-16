#pragma once

#include <ego_odometry/state.h>
#include <ego_occupancy/source_stamp.h>

#include <chrono>
#include <cstdint>
#include <optional>

namespace ego_odometry {

enum class OdometryStatus {
  InvalidPose,
  AwaitingVelocity,
  SourceChanged,
  TimestampDiscontinuity,
  SampleGap,
  PoseJump,
  Ready,
};

// 旧在线预览和 CSV 使用的帧信息。通用 Odometry 仅读写基类中的机体状态。
struct TrackedOdometry : OdometryState {
  ego_occupancy::SourceStamp source;
  std::uint64_t state_id = 0;
  std::chrono::steady_clock::time_point received{};
  OdometryStatus status = OdometryStatus::InvalidPose;
  double dt_sec = 0.0;
  std::optional<double> raw_speed_mps;
};

}  // namespace ego_odometry
