#include <ego_occupancy/worker.h>

#include <chrono>
#include <iostream>

#include "odometry_frame.h"
#include "test_support.h"

int main() {
  try {
    namespace occ = ego_occupancy;
    using namespace std::chrono_literals;
    ego_pose_bridge::Initialize(789);
    ego_odometry::OdometryConfig reference;
    reference.max_plausible_speed_mps = 4;
    ego_planner::app::OdometryFrameAdapter frames(reference, 0, 0);
    occ::CameraModel camera;
    camera.width = camera.height = camera.stride = 1;
    camera.fx = camera.fy = 1;
    camera.depth_scale = .001;
    occ::Config config;
    config.size = {4, 4, 4};
    config.inflation.setZero();
    config.resolution = .1;
    occ::MappingWorker worker(config, camera);
    const cv::Mat depth(1, 1, CV_16UC1, cv::Scalar(850));
    int map_identity = 0;
    auto frame = [&](std::uint64_t id, double t, float x_optical) {
      Eigen::Matrix4f raw = Eigen::Matrix4f::Identity();
      raw(0, 3) = x_optical;
      ego_pose_bridge::BeginFrame(t);
      ego_pose_bridge::Capture(id, t, &map_identity, raw.data(), 2, true);
      return frames.update(ego_pose_bridge::Last(), t, id, occ::Clock::now());
    };
    for (int i = 1; i <= 2; ++i) {
      const auto still = frame(i, .06 * i, 0.f);
      CHECK(still.verified);
      CHECK(worker.submit(depth, still.pose, i, still.odometry->received));
      CHECK(worker.waitFor(i, 2s));
    }
    const auto first_map = worker.reader().acquire();
    CHECK(first_map);
    CHECK(first_map->query(occ::Vec3(.85, 0, 0)).state == occ::VoxelState::Occupied);
    CHECK(first_map->query(occ::Vec3(0, 0, .85)).state == occ::VoxelState::Unknown);

    const auto jump = frame(3, .18, .30f);
    CHECK(!jump.verified && jump.odometry->status == ego_odometry::OdometryStatus::PoseJump);
    CHECK(jump.odometry->source == first_map->metadata().source);
    CHECK(!worker.submit(depth, jump.pose, 3, jump.odometry->received));
    worker.trackingLost("odometry pose jump");
    CHECK(!worker.reader().isUsable(first_map));
    const auto recovery = frame(4, .24, .30f);
    CHECK(recovery.verified && !recovery.odometry->velocity_valid);
    CHECK(worker.submit(depth, recovery.pose, 4, recovery.odometry->received));
    CHECK(worker.waitFor(4, 2s));
    const auto new_map = worker.reader().acquire();
    CHECK(new_map && new_map->metadata().epoch != first_map->metadata().epoch);
    CHECK(new_map->metadata().source == first_map->metadata().source);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
