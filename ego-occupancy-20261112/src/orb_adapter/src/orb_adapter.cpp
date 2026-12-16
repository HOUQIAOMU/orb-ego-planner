#include "orb_adapter.h"

#include "orb_mapping_input.h"
#include "orb_rgbd_recording.h"
#include "System.h"

#include <unistd.h>

#include <chrono>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <limits>
#include <stdexcept>
#include <utility>

namespace ego_planner::app {
namespace fs = std::filesystem;
namespace {
using Clock = std::chrono::steady_clock;

// 读取速度滤波参数、安装外参和初始世界系姿态补偿。
OdometryFrameAdapter ReadOrbConfig(const cv::FileStorage& storage, Eigen::Isometry3d& T_B_C) {
  const auto number = [](const cv::FileNode& node) {
    if (!node.isReal() && !node.isInt()) {
      throw std::invalid_argument("odometry config expects a number for " + node.name());
    }
    const double value = node.real();
    if (!std::isfinite(value)) {
      throw std::invalid_argument("odometry config expects finite values");
    }
    return value;
  };
  const auto optional_number = [&](const char* key, double fallback) {
    const auto node = storage[key];
    return node.empty() ? fallback : number(node);
  };
  ego_odometry::OdometryConfig config;
  const auto speed = storage["max_plausible_speed_mps"];
  if (speed.empty()) {
    throw std::invalid_argument("odometry config requires max_plausible_speed_mps");
  }
  config.max_plausible_speed_mps = number(speed);
  config.filter_time_constant_sec = optional_number("filter_time_constant_sec", .1);
  config.max_sample_gap_sec = optional_number("max_sample_gap_sec", .5);
  const auto extrinsic = storage["T_C_B"];
  if (!extrinsic.empty()) {
    if (!extrinsic.isSeq() || extrinsic.size() != 16) {
      throw std::invalid_argument("T_C_B expects 16 row-major values");
    }
    int index = 0;
    for (const auto& entry : extrinsic) {
      config.T_C_B.matrix()(index / 4, index % 4) = number(entry);
      ++index;
    }
  }
  // T_C_B 把机体系坐标变到相机系。建图用其逆变换 T_B_C，复用同一份标定。
  T_B_C = config.T_C_B.inverse();
  return {config, optional_number("roll_deg", 0), optional_number("pitch_deg", 0)};
}

// 把估速器状态转换为日志字段，保留等待、跳变与样本间断等诊断。
const char* OdometryStatusName(ego_odometry::OdometryStatus status) {
  using ego_odometry::OdometryStatus;
  switch (status) {
    case OdometryStatus::InvalidPose:
      return "invalid_pose";
    case OdometryStatus::AwaitingVelocity:
      return "awaiting_velocity";
    case OdometryStatus::SourceChanged:
      return "source_changed";
    case OdometryStatus::TimestampDiscontinuity:
      return "timestamp_discontinuity";
    case OdometryStatus::SampleGap:
      return "sample_gap";
    case OdometryStatus::PoseJump:
      return "pose_jump";
    case OdometryStatus::Ready:
      return "ready";
  }
  return "unknown";
}

}  // namespace

struct OrbAdapter::Impl {
  Eigen::Isometry3d T_B_C = Eigen::Isometry3d::Identity();
  std::optional<OdometryFrameAdapter> estimator;
  std::optional<OrbMappingInput> mapping_input;
  // 板端 ORB 的 Shutdown 未等待全部后台线程，沿用原先的进程级生命周期。
  ORB_SLAM3::System* slam = nullptr;
  std::ofstream tracking;
  std::ofstream odometry_log;

  void writeLogs(const orb_live::RGBDFrame& frame, const ego_pose_bridge::Record& record,
                 const TrackingFrame& tracked, bool bound, bool live,
                 Clock::time_point before, Clock::time_point after);
};

OrbAdapter::OrbAdapter(const cv::FileStorage& config) : impl_(std::make_unique<Impl>()) {
  if (config.isOpened()) {
    impl_->estimator.emplace(ReadOrbConfig(config, impl_->T_B_C));
  }
}

OrbAdapter::~OrbAdapter() = default;

const Eigen::Isometry3d& OrbAdapter::cameraToBody() const { return impl_->T_B_C; }

void OrbAdapter::start(const fs::path& vocabulary, const fs::path& camera, const fs::path& output,
                       ego_odometry::Odometry& odometry, ego_occupancy::MappingWorker& mapping) {
  const std::uint64_t session =
      static_cast<std::uint64_t>(Clock::now().time_since_epoch().count()) ^
      static_cast<std::uint64_t>(getpid());
  ego_pose_bridge::Initialize(session ? session : 1);

  impl_->mapping_input.emplace(odometry, mapping);
  impl_->slam = new ORB_SLAM3::System(vocabulary.string(), camera.string(),
                                     ORB_SLAM3::System::RGBD, false);
  auto& tracking = impl_->tracking;
  tracking.open(output / "poses.csv");
  tracking.exceptions(std::ios::failbit | std::ios::badbit);
  tracking
      << "capture_index,orb_frame,timestamp_sec,depth_timestamp_sec,state,captured,"
         "pose_frame_verified,session,map_token,revision,track_ms,tx_m,ty_m,tz_m,slam_input_host_age_ms\n"
      << std::setprecision(std::numeric_limits<double>::max_digits10);
  if (impl_->estimator) {
    auto& odometry_log = impl_->odometry_log;
    odometry_log.exceptions(std::ios::failbit | std::ios::badbit);
    odometry_log.open(output / "odometry.csv");
    odometry_log
        << "capture_index,timestamp_sec,session,map_token,revision,pose_valid,velocity_valid,"
           "status,dt_sec,raw_speed_mps,x_m,y_m,z_m,qx,qy,qz,qw,vx_mps,vy_mps,vz_mps\n"
        << std::setprecision(std::numeric_limits<double>::max_digits10);
  }
}

OrbResult OrbAdapter::track(const orb_live::RGBDFrame& frame, bool live) {
  const auto before = Clock::now();
  impl_->slam->TrackRGBD(frame.color, frame.depth, frame.color_sec);
  const auto after = Clock::now();
  const auto record = ego_pose_bridge::Last();

  TrackingFrame tracked{record, false, std::nullopt};
  if (impl_->estimator) {
    tracked = impl_->estimator->update(record, frame.color_sec, frame.index, frame.received);
  } else {
    tracked.verified = record.captured && record.timestamp_sec == frame.color_sec &&
                       ego_pose_bridge::IsCurrent(record);
  }
  const auto world = impl_->mapping_input->update(tracked, frame.color_sec);
  const bool bound = world.has_value();
  impl_->writeLogs(frame, record, tracked, bound, live, before, after);
  return {toCameraPose(tracked.pose), std::move(tracked.odometry), world, record.tracking_state};
}

void OrbAdapter::Impl::writeLogs(const orb_live::RGBDFrame& frame,
                                 const ego_pose_bridge::Record& record,
                                 const TrackingFrame& tracked, bool bound, bool live,
                                 Clock::time_point before, Clock::time_point after) {
  const Eigen::Map<const Eigen::Matrix4f> transform(tracked.pose.T_world_camera.data());
  tracking << frame.index << ',' << record.frame_id << ',' << frame.color_sec << ','
           << frame.depth_sec << ',' << record.tracking_state << ',' << record.captured << ','
           << bound << ',' << record.session << ',' << record.map_token << ','
           << record.revision << ','
           << std::chrono::duration<double, std::milli>(after - before).count() << ','
           << transform(0, 3) << ',' << transform(1, 3) << ',' << transform(2, 3) << ',';
  if (live) {
    tracking << std::chrono::duration<double, std::milli>(before - frame.received).count();
  }
  tracking << '\n';
  tracking.flush();

  if (tracked.odometry) {
    const auto& state = *tracked.odometry;
    odometry_log << state.state_id << ',' << state.capture_sec << ',' << state.source.session
                 << ',' << state.source.map << ',' << state.source.revision << ','
                 << (bound && state.pose_valid) << ',' << (bound && state.velocity_valid) << ','
                 << OdometryStatusName(state.status) << ',' << state.dt_sec << ',';
    if (state.raw_speed_mps) {
      odometry_log << *state.raw_speed_mps;
    }
    const auto writeVector = [&](const Eigen::Vector3d& p) {
      odometry_log << ',' << p.x() << ',' << p.y() << ',' << p.z();
    };
    writeVector(state.position_w_m);
    const auto& q = state.orientation_w_body;
    odometry_log << ',' << q.x() << ',' << q.y() << ',' << q.z() << ',' << q.w();
    writeVector(state.velocity_w_mps);
    odometry_log << '\n';
  }
}

void OrbAdapter::closeLogs() {
  impl_->tracking.close();
  if (impl_->odometry_log.is_open()) {
    impl_->odometry_log.close();
  }
}

}  // namespace ego_planner::app
