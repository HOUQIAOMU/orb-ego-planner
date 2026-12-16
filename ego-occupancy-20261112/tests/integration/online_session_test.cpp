#include <ego_occupancy/io.h>
#include <unistd.h>

#include <cstdlib>
#include <fstream>
#include <thread>

#include "online_planning_session.h"
#include "odometry_frame.h"
#include "test_support.h"
using namespace ego_planner;
using namespace planning_test;

int main() {
  try {
    ego_pose_bridge::Initialize(8765);
    static int identity = 0;
    float t[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    ego_pose_bridge::BeginFrame(1);
    ego_pose_bridge::Capture(1, 1, &identity, t, 2, true);
    auto record = ego_pose_bridge::Last();
    ego_occupancy::Config mc;
    mc.size = {3, 3, 3};
    mc.resolution = .1;
    mc.max_age_sec = 3;
    mc.inflation.setZero();
    ego_occupancy::OccupancyMapper map(mc);
    ego_occupancy::SourceStamp source{record.session, record.map_token, record.revision};
    map.reset(source, Vec3::Zero());
    for (int i = 1; i <= 3; ++i) {
      ego_occupancy::RayObservation o;
      o.source = source;
      o.frame_index = i;
      o.timestamp_sec = i;
      o.received = Clock::now();
      for (int x = -4; x <= 4; ++x) {
        for (int y = -4; y <= 4; ++y) {
          o.rays.push_back({Vec3(x * .1, y * .1, 1.3), false});
        }
      }
      CHECK(map.integrate(o).published);
    }
    PlanningConfig cfg;
    cfg.half_extent.setZero();
    cfg.roi_margin = .2;
    auto root =
        std::filesystem::temp_directory_path() / ("ego-online-session-" + std::to_string(getpid()));
    app::OnlinePlanningSession session(map.reader(), cfg, root, .5, .9);
    session.update(app::toCameraPose(record), 7, Clock::now(), true);
    CHECK(session.trigger());
    auto deadline = Clock::now() + std::chrono::seconds(3);
    while (!session.layer().ready && Clock::now() < deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(session.layer().ready);
    CHECK(session.layer().trajectory.size() > 2);
    session.stop();
    bool csv = false, mode = false;
    for (const auto& e : std::filesystem::recursive_directory_iterator(root)) {
      if (e.path().filename() == "trajectory.csv") {
        std::ifstream f(e.path());
        std::string s;
        int lines = 0;
        while (std::getline(f, s)) {
          ++lines;
        }
        csv = lines > 2;
      }
      if (e.path().filename() == "planning-report.json") {
        std::ifstream f(e.path());
        std::string s((std::istreambuf_iterator<char>(f)), {});
        mode = s.find("OnlineStaticPreview") != std::string::npos;
      }
    }
    CHECK(csv && mode);
    CHECK(std::filesystem::file_size(root / "events.jsonl") > 0);
    CHECK(std::filesystem::exists(root / "request-1-candidate-1/artifact-complete.json"));
    CHECK(std::filesystem::exists(root / "request-1-candidate-1/sampled-trajectory.csv"));
    CHECK(std::filesystem::exists(root / "request-1-candidate-1/trajectory-output.json"));
    const auto faultroot = root.string() + "-io-fault";
    app::OnlinePlanningSession broken(map.reader(), cfg, faultroot, .5, .9);
    std::filesystem::create_directory(std::filesystem::path(faultroot) / "request-1-candidate-1");
    broken.update(app::toCameraPose(record), 9, Clock::now(), true);
    CHECK(broken.trigger());
    const auto failed_deadline = Clock::now() + std::chrono::seconds(3);
    while (broken.error().empty() && Clock::now() < failed_deadline) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    CHECK(broken.error().find("refusing planning artifact overwrite") != std::string::npos);
    CHECK(!broken.layer().ready);
    CHECK(!broken.trigger());
    broken.stop();
    ego_odometry::OdometryConfig odometry_config;
    odometry_config.max_plausible_speed_mps = 4.0;
    app::OdometryFrameAdapter frames(odometry_config, 0, 0);
    const auto initial = frames.update(record, 1., 30, Clock::now());
    CHECK(initial.verified && initial.odometry && !initial.odometry->velocity_valid);
    const Eigen::Map<const Eigen::Matrix4f> world(initial.pose.T_world_camera.data());
    CHECK((world.block<3, 1>(0, 2).isApprox(Eigen::Vector3f::UnitX())));
    CHECK((world.block<3, 1>(0, 1).isApprox(-Eigen::Vector3f::UnitZ())));

    // Existing free corridor is along +Z. Point the aligned camera down the corridor.
    const Eigen::Matrix4f inverse_world = world.transpose();
    ego_pose_bridge::BeginFrame(1.1);
    ego_pose_bridge::Capture(2, 1.1, &identity, inverse_world.data(), 2, true);
    const auto reoriented = frames.update(ego_pose_bridge::Last(), 1.1, 31, Clock::now());
    CHECK(reoriented.verified && reoriented.odometry->velocity_valid);
    auto moving_pose = inverse_world;
    moving_pose(1, 3) = -.005f;
    ego_pose_bridge::BeginFrame(1.2);
    ego_pose_bridge::Capture(3, 1.2, &identity, moving_pose.data(), 2, true);
    const auto moving = frames.update(ego_pose_bridge::Last(), 1.2, 32, Clock::now());
    CHECK(moving.verified && moving.odometry->velocity_w_mps.z() > 0);

    const auto odom_root = root.string() + "-odometry";
    app::OnlinePlanningSession measured(map.reader(), cfg, odom_root, .5, .9, true);
    measured.update(app::toCameraPose(initial.pose), 30, Clock::now(), initial.verified, initial.odometry);
    CHECK(!measured.trigger());
    measured.update(app::toCameraPose(moving.pose), 32, moving.odometry->received, moving.verified, moving.odometry);
    CHECK(measured.trigger());
    CHECK(measured.layer().start.isApprox(moving.odometry->position_w_m));

    // Synthetic corridor. Exercise automatic XYZ submission without a viewer or a trigger.
    auto mission_root = root.string() + "-mission";
    auto mission_file = mission_root + ".yaml";
    const std::string valid_mission =
        "frame_id: slam_local\ngoal_m: [0.02, 0, 0.9]\nplanning_horizon_m: 1.5\n"
        "replan_distance_m: 0.5\nno_replan_distance_m: 0.75\nyaw_rad: 0.2\n"
        "start_from_rest: true\n";
    for (const auto& invalid :
         {std::string("frame_id: camera\ngoal_m: [0,0,1]\n"),
          std::string("frame_id: slam_local\ngoal_m: [0,nan,1]\n"),
          std::string("frame_id: slam_local\ngoal_m: [0,0,1]\nreplan_distance_m: 0\n")}) {
      std::ofstream(mission_file) << invalid;
      bool rejected = false;
      try {
        app::loadMissionConfig(mission_file);
      } catch (const std::invalid_argument&) {
        rejected = true;
      }
      CHECK(rejected);
    }
    std::ofstream(mission_file) << valid_mission;
    const auto mission_cfg = app::loadMissionConfig(mission_file);
    CHECK(mission_cfg.start_from_rest && mission_cfg.yaw_rad == .2);
    CHECK(mission_cfg.replan_distance_m == .5 && mission_cfg.no_replan_distance_m == .75);
    ego_occupancy::OccupancyMapper mission_map(mc);
    mission_map.reset(source, Vec3::Zero());
    app::OnlinePlanningSession automatic(mission_map.reader(), cfg, mission_root, .5, .9, true,
                                         mission_cfg);
    const auto waitFor = [&](const auto& predicate) {
      const auto end = Clock::now() + std::chrono::seconds(2);
      while (!predicate() && Clock::now() < end) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      CHECK(predicate());
    };
    waitFor([&] { return automatic.layer().reason.find("odometry") != std::string::npos; });
    auto mission_pose = moving.pose;
    mission_pose.T_world_camera[14] = .35f;
    automatic.update(app::toCameraPose(mission_pose), 32, Clock::now(), false);
    auto mission_odom = *moving.odometry;
    mission_odom.position_w_m.z() = .35;
    mission_odom.velocity_valid = false;
    const auto publish = [&](int frame_id, bool cover_start) {
      ego_occupancy::RayObservation o;
      o.source = source;
      o.frame_index = frame_id;
      o.timestamp_sec = frame_id;
      o.received = Clock::now();
      for (int x = -4; x <= 4; ++x) {
        for (int y = -4; y <= 4; ++y) {
          o.rays.push_back(
              {Vec3(cover_start ? x * .1 : 1.3, y * .1, cover_start ? 1.3 : 0.), false});
        }
      }
      CHECK(mission_map.integrate(o).published);
    };
    publish(1, false);
    mission_odom.received = Clock::now();
    automatic.update(app::toCameraPose(mission_pose), 32, mission_odom.received, true, mission_odom);
    waitFor([&] {
      return automatic.layer().reason.find("odometry pose and velocity") != std::string::npos;
    });
    mission_odom.velocity_valid = true;
    mission_odom.received = Clock::now();
    automatic.update(app::toCameraPose(mission_pose), 32, mission_odom.received, true, mission_odom);
    // 起点/通道未经观测而为 Unknown；膨胀层为空时应直接启动，无须强刷 Free。
    CHECK(mission_map.reader().acquire()->query(mission_odom.position_w_m).state ==
          ego_occupancy::VoxelState::Unknown);
    waitFor([&] { return automatic.layer().has_task; });
    CHECK(automatic.layer().goal.isApprox(mission_cfg.goal_m));
    waitFor([&] {
      mission_odom.received = Clock::now();
      automatic.update(app::toCameraPose(mission_pose), 32, mission_odom.received, true, mission_odom);
      return automatic.layer().ready;
    });
    CHECK(automatic.layer().status.find("EXEC_TRAJ") != std::string::npos);
    CHECK(std::filesystem::exists(std::filesystem::path(mission_root) / "active_trajectory.csv"));
    CHECK(!automatic.trigger());
    automatic.clear();
    automatic.update(app::toCameraPose(mission_pose), 32, mission_odom.received, true, mission_odom);
    automatic.stop();
    // Hand mode must not submit before p/Plan P, even with usable inputs.
    auto hand_odom = mission_odom;
    auto hand_pose = mission_pose;
    const auto hand_root = root.string() + "-hand";
    app::OnlinePlanningSession hand(mission_map.reader(), cfg, hand_root, .5, .9, true, mission_cfg,
                                    true);
    hand_odom.received = Clock::now();
    hand.update(app::toCameraPose(hand_pose), 32, hand_odom.received, true, hand_odom);
    waitFor([&] { return hand.layer().status.find("INIT") != std::string::npos; });
    std::this_thread::sleep_for(std::chrono::milliseconds(150));
    CHECK(!hand.layer().has_task && hand.layer().trajectory.empty());
    CHECK(hand.layer().reason.find("p") != std::string::npos);
    // Tracking/map changes while waiting must not bind the initial mission epoch.
    mission_map.reset(source, Vec3::Zero());
    publish(1, true);
    // A trigger before valid odometry latches; data readiness still gates solving.
    hand_odom.state_id = 33;
    hand_odom.velocity_valid = false;
    hand_odom.position_w_m.z() = .4;
    hand_pose.T_world_camera[14] = .4f;
    hand_odom.received = Clock::now();
    hand.update(app::toCameraPose(hand_pose), 33, hand_odom.received, true, hand_odom);
    CHECK(hand.trigger());
    CHECK(!hand.trigger());
    waitFor([&] { return hand.layer().reason.find("odometry") != std::string::npos; });
    CHECK(!hand.layer().has_task);
    hand_odom.velocity_valid = true;
    waitFor([&] {
      hand_odom.received = Clock::now();
      hand.update(app::toCameraPose(hand_pose), 33, hand_odom.received, true, hand_odom);
      return hand.layer().ready;
    });
    CHECK(hand.layer().start.isApprox(Vec3(0, 0, .4), 1e-6));
    CHECK(hand.layer().goal.isApprox(mission_cfg.goal_m));
    const auto active_version = hand.layer().version;
    CHECK(!hand.trigger());
    CHECK(hand.layer().version == active_version);
    hand.clear();
    CHECK(!hand.trigger() && !hand.layer().ready);
    hand.stop();
    std::filesystem::remove_all(hand_root);

    std::ifstream mission_events(std::filesystem::path(mission_root) / "events.jsonl");
    const std::string mission_log((std::istreambuf_iterator<char>(mission_events)), {});
    const auto submitted = mission_log.find("\"kind\":\"MissionSubmitted\"");
    CHECK(submitted != std::string::npos);
    CHECK(mission_log.find("\"kind\":\"MissionSubmitted\"", submitted + 1) == std::string::npos);
    CHECK(mission_log.find("\"kind\":\"Accepted\"") != std::string::npos);
    CHECK(mission_log.find("\"kind\":\"TrajectoryActivated\"") != std::string::npos);
    CHECK(mission_log.find("\"kind\":\"RuntimeStopped\"") != std::string::npos);
    std::ifstream attitude(std::filesystem::path(mission_root) /
                           "request-1-candidate-1/attitude-reference.json");
    const std::string attitude_log((std::istreambuf_iterator<char>(attitude)), {});
    CHECK(attitude_log.find("\"yaw_rad\":0.2") != std::string::npos);
    // 局部目标筛选失败必须保存当次版本，而不是日志落盘时的新地图。
    const char* retained_failure = std::getenv("EGO_TARGET_FAILURE_ARTIFACT_DIR");
    const auto failure_root = retained_failure
                                  ? std::filesystem::path(retained_failure)
                                  : std::filesystem::path(root.string() + "-target-failure");
    ego_occupancy::Config failure_mc = mc;
    failure_mc.max_age_sec = 10;
    failure_mc.inflation = Vec3::Constant(.1);
    ego_occupancy::OccupancyMapper failure_map(failure_mc);
    failure_map.reset(source, Vec3::Zero());
    const Vec3 blocked_goal(.85, .05, .05);
    for (int i = 1; i <= 5; ++i) {
      ego_occupancy::RayObservation o;
      o.source = source;
      o.origin = Vec3::Constant(.05);
      o.frame_index = i;
      o.timestamp_sec = i;
      o.received = Clock::now();
      o.rays.push_back({blocked_goal, true});
      CHECK(failure_map.integrate(o).published);
    }
    CHECK(failure_map.reader().acquire()->query(blocked_goal).state ==
          ego_occupancy::VoxelState::Occupied);
    auto failure_mission = mission_cfg;
    failure_mission.goal_m = blocked_goal;
    failure_mission.planning_horizon_m = .02;  // 小于一格，确定触发无前进量的选点失败。
    app::OnlinePlanningSession failing(failure_map.reader(), cfg, failure_root, .5, .9, true,
                                       failure_mission);
    auto failure_pose = mission_pose;
    failure_pose.T_world_camera[12] = .05f;
    failure_pose.T_world_camera[13] = .05f;
    failure_pose.T_world_camera[14] = .05f;
    auto failure_odom = mission_odom;
    failure_odom.position_w_m = Vec3::Constant(.05);
    failure_odom.velocity_w_mps.setZero();
    failure_odom.received = Clock::now();
    failing.update(app::toCameraPose(failure_pose), 32, failure_odom.received, true, failure_odom);
    waitFor([&] {
      return failing.layer().reason.find("NoTraversableLocalTarget") != std::string::npos;
    });
    // 失败后立即发布新版本；已保存的租约仍须精确对应 sequence=5。
    ego_occupancy::RayObservation newer;
    newer.source = source;
    newer.origin = Vec3::Constant(.05);
    newer.frame_index = 6;
    newer.timestamp_sec = 6;
    newer.received = Clock::now();
    newer.rays.push_back({Vec3(1.2, .05, .05), false});
    CHECK(failure_map.integrate(newer).published);
    const auto failure_dir = failure_root / "target-selection-failure-1";
    waitFor([&] { return std::filesystem::exists(failure_dir / "artifact-complete.json"); });
    failing.stop();
    const auto saved_failure = ego_occupancy::loadSnapshot(failure_dir / "map.egovox");
    CHECK(saved_failure->metadata().sequence == 5);
    CHECK(saved_failure->metadata().source == source);
    CHECK(saved_failure->query(blocked_goal).state == ego_occupancy::VoxelState::Occupied);
    CHECK(saved_failure->query(blocked_goal).inflated);
    std::ifstream failure_json(failure_dir / "diagnostics.json");
    const std::string failure_log((std::istreambuf_iterator<char>(failure_json)), {});
    CHECK(failure_log.find("NoTraversableLocalTarget") != std::string::npos);
    CHECK(failure_log.find("\"voxel_state\":\"Occupied\"") != std::string::npos);
    CHECK(failure_log.find("\"inflated\":true") != std::string::npos);
    CHECK(failure_log.find("\"point_free\":false") != std::string::npos);
    std::ifstream failure_events(failure_root / "events.jsonl");
    const std::string failure_event_log((std::istreambuf_iterator<char>(failure_events)), {});
    CHECK(failure_event_log.find("target-selection-failure-1/map.egovox") != std::string::npos);
    CHECK(failing.error().empty());
    if (!retained_failure) {
      std::filesystem::remove_all(failure_root);
    }
    std::filesystem::remove_all(mission_root);
    std::filesystem::remove(mission_file);
    moving_pose(1, 3) = -.5f;
    ego_pose_bridge::BeginFrame(1.26);
    ego_pose_bridge::Capture(4, 1.26, &identity, moving_pose.data(), 2, true);
    const auto jump = frames.update(ego_pose_bridge::Last(), 1.26, 33, Clock::now());
    CHECK(!jump.verified && jump.odometry->status == ego_odometry::OdometryStatus::PoseJump);
    measured.update(app::toCameraPose(jump.pose), 33, jump.odometry->received, jump.verified, jump.odometry);
    CHECK(!measured.trigger() && !measured.layer().ready);
    measured.stop();
    // A level forward camera maps FLU body axes into optical camera axes.
    odometry_config.T_C_B.linear() = world.block<3, 3>(0, 0).cast<double>().transpose();
    for (const auto& axis : {Eigen::Vector3d::UnitY().eval(), Eigen::Vector3d::UnitZ().eval()}) {
      app::OdometryFrameAdapter rotated(odometry_config, 0, 0);
      const Eigen::Matrix3d expected =
          Eigen::AngleAxisd(.5235987755982988, axis).toRotationMatrix();
      const Eigen::Matrix4f camera_pose = [&] {
        Eigen::Matrix4f result = Eigen::Matrix4f::Identity();
        result.block<3, 3>(0, 0) =
            (odometry_config.T_C_B.linear() * expected * odometry_config.T_C_B.linear().transpose())
                .cast<float>();
        return result;
      }();
      ego_pose_bridge::BeginFrame(2.0);
      ego_pose_bridge::Capture(5, 2.0, &identity, camera_pose.data(), 2, true);
      const auto sample = rotated.update(ego_pose_bridge::Last(), 2.0, 40, Clock::now());
      CHECK(sample.verified);
      CHECK(sample.odometry->orientation_w_body.toRotationMatrix().isApprox(expected, 1e-6));
      const Eigen::Map<const Eigen::Matrix4f> camera_world(sample.pose.T_world_camera.data());
      CHECK((camera_world.block<3, 1>(0, 2).cast<double>().isApprox(
          expected * Eigen::Vector3d::UnitX(), 1e-6)));
    }
    std::filesystem::remove_all(odom_root);
    std::filesystem::remove_all(faultroot);
    std::filesystem::remove_all(root);
    std::cout << "PASS online adapter, static layer and historical trajectory files\n";
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
