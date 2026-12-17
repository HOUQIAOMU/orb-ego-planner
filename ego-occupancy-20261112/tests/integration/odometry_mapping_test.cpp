#include <ego_occupancy/worker.h>

#include <chrono>
#include <iostream>

#include "orb_mapping_input.h"
#include "test_support.h"

int main() {
  try {
    namespace occ = ego_occupancy;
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
    ego_odometry::Odometry odometry(0.1);
    occ::MappingWorker worker(config, camera, odometry, reference.T_C_B.inverse());
    ego_planner::app::OrbMappingInput input(odometry, worker);
    const cv::Mat depth(1, 1, CV_16UC1, cv::Scalar(850));
    int map_identity = 0;
    auto frame = [&](std::uint64_t id, double t, float x_optical) {
      Eigen::Matrix4f raw = Eigen::Matrix4f::Identity();
      raw(0, 3) = x_optical;
      ego_pose_bridge::BeginFrame(t);
      ego_pose_bridge::Capture(id, t, &map_identity, raw.data(), 2, true);
      return frames.update(ego_pose_bridge::Last(), t, id, occ::Clock::now());
    };
    // 首帧先于世界系建立到达，第二张深度图没有对应的 ORB 帧。
    CHECK(worker.submit({depth, .06, 1, occ::Clock::now()}));
    worker.waitUntilIdle();
    CHECK(worker.stats().fused == 0);
    CHECK(input.update(frame(1, .06, 0.f), .06));
    worker.waitUntilIdle();
    CHECK(worker.stats().fused == 1);
    CHECK(worker.submit({depth, .09, 2, occ::Clock::now()}));
    worker.waitUntilIdle();
    CHECK(worker.stats().fused == 1);
    CHECK(input.update(frame(3, .12, 0.f), .12));
    worker.waitUntilIdle();
    CHECK(worker.stats().fused == 2);
    const auto first_map = worker.reader().acquire();
    CHECK(first_map && first_map->metadata().frame_index == 2);
    CHECK(first_map->query(occ::Vec3(.85, 0, 0)).state == occ::VoxelState::Occupied);
    CHECK(first_map->query(occ::Vec3(0, 0, .85)).state == occ::VoxelState::Unknown);

    CHECK(worker.submit({depth, .18, 4, occ::Clock::now()}));
    const auto jump = frame(4, .18, .30f);
    CHECK(!jump.verified && jump.odometry->status == ego_odometry::OdometryStatus::PoseJump);
    CHECK(jump.odometry->source == first_map->metadata().source);
    CHECK(!input.update(jump, .18));
    CHECK(worker.reader().isUsable(first_map));
    CHECK(worker.submit({depth, .24, 5, occ::Clock::now()}));
    const auto recovery = frame(5, .24, .30f);
    CHECK(recovery.verified && !recovery.odometry->velocity_valid);
    CHECK(input.update(recovery, .24));
    worker.waitUntilIdle();
    CHECK(worker.stats().fused == 3);
    const auto same_map = worker.reader().acquire();
    CHECK(same_map && same_map->metadata().epoch == first_map->metadata().epoch);

    {
      ego_pose_bridge::CorrectionScope correction("test correction");
      CHECK(!worker.reader().isUsable(same_map));
    }
    CHECK(!input.update(recovery, .24));
    CHECK(worker.submit({depth, .30, 6, occ::Clock::now()}));
    CHECK(input.update(frame(6, .30, .30f), .30));
    worker.waitUntilIdle();
    const auto new_map = worker.reader().acquire();
    CHECK(new_map && new_map->metadata().epoch != first_map->metadata().epoch);
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
