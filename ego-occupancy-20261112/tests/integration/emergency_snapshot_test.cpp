#include <ego_occupancy/io.h>
#include <unistd.h>

#include <cstdlib>
#include <fstream>
#include <thread>

#include "online_planning_session.h"
#include "test_support.h"

using namespace ego_planner;
using namespace planning_test;

int main(int argc, char** argv) {
  try {
    const std::string mode = argc > 1 ? argv[1] : "fresh";
    ego_pose_bridge::Initialize(8891);
    static int identity = 0;
    const float pose[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, .05f, .05f, .05f, 1};
    ego_pose_bridge::BeginFrame(1.);
    ego_pose_bridge::Capture(1, 1., &identity, pose, 2, true);
    const auto record = ego_pose_bridge::Last();
    const ego_occupancy::SourceStamp source{record.session, record.map_token, record.revision};
    ego_occupancy::Config mc;
    mc.size = {3, 3, 3};
    mc.resolution = .1;
    mc.inflation.setZero();
    mc.max_age_sec = mode == "stale" ? .8 : 10.;
    ego_occupancy::OccupancyMapper map(mc);
    map.reset(source, Vec3::Zero());
    ego_occupancy::RayObservation observation;
    observation.source = source;
    observation.origin = Vec3::Constant(.05);
    observation.frame_index = 1;
    observation.timestamp_sec = 1.;
    observation.received = Clock::now();
    observation.rays.push_back({Vec3(1.25, .05, .05), false});
    CHECK(map.integrate(observation).published);
    PlanningConfig config;
    config.half_extent.setZero();
    app::MissionConfig mission;
    mission.goal_m = {.85, .05, .05};
    ego_odometry::OdometryState odom;
    odom.source = source;
    odom.state_id = 77;
    odom.position_w_m = Vec3::Constant(.05);
    odom.pose_valid = odom.velocity_valid = true;
    odom.status = ego_odometry::OdometryStatus::Ready;
    const char* retained = std::getenv("EGO_EMERGENCY_ARTIFACT_DIR");
    const auto root = retained
                          ? std::filesystem::path(retained) / mode
                          : std::filesystem::temp_directory_path() /
                                ("ego-emergency-snapshot-" + std::to_string(getpid()) + "-" + mode);
    if (retained) {
      std::filesystem::create_directories(root.parent_path());
    }
    app::OnlinePlanningSession session(map.reader(), config, root, .5, .9, true, mission);
    const auto update = [&](bool valid) {
      odom.received = Clock::now();
      session.update(record, 77, odom.received, valid, odom);
    };
    const auto wait = [&](const auto& predicate, bool pump) {
      const auto end = Clock::now() + std::chrono::seconds(3);
      while (!predicate() && Clock::now() < end && session.error().empty()) {
        if (pump) {
          update(true);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      CHECK(session.error().empty());
      CHECK(predicate());
    };
    wait([&] { return session.layer().ready; }, true);
    if (mode == "normal") {
      session.clear();
      session.stop();
      CHECK(!std::filesystem::exists(root / "emergency-stop"));
    } else {
      if (mode == "fresh") {
        update(false);
      } else if (mode == "no_map") {
        map.reset(source, Vec3::Zero());
      }
      const auto directory = root / "emergency-stop";
      wait([&] { return std::filesystem::exists(directory / "artifact-complete.json"); },
           mode != "fresh");
      session.stop();
      CHECK(session.layer().status.find("EMERGENCY_STOP") != std::string::npos);
      std::ifstream file(directory / "diagnostics.json");
      const std::string diagnostic((std::istreambuf_iterator<char>(file)), {});
      CHECK(diagnostic.find("\"state\":\"EMERGENCY_STOP\"") != std::string::npos);
      CHECK(diagnostic.find("\"reason\":") != std::string::npos);
      if (mode == "no_map") {
        CHECK(!std::filesystem::exists(directory / "map.egovox"));
        CHECK(diagnostic.find("\"snapshot_available\":false") != std::string::npos);
      } else {
        const auto snapshot = ego_occupancy::loadSnapshot(directory / "map.egovox");
        CHECK(snapshot->metadata().sequence == 1);
        CHECK(snapshot->metadata().source == source);
        CHECK(diagnostic.find("\"snapshot_available\":true") != std::string::npos);
        CHECK(diagnostic.find(mode == "fresh" ? "\"snapshot_usable_at_stop\":true"
                                              : "\"snapshot_usable_at_stop\":false") !=
              std::string::npos);
      }
      CHECK(std::filesystem::exists(directory / "active-trajectory/sampled-trajectory.csv"));
      CHECK(std::filesystem::exists(directory / "last-candidate/planning-report.json"));
      std::ifstream events(root / "events.jsonl");
      const std::string event_log((std::istreambuf_iterator<char>(events)), {});
      CHECK(event_log.find("emergency-stop/diagnostics.json") != std::string::npos);
    }
    CHECK(session.error().empty());
    if (!retained) {
      std::filesystem::remove_all(root);
    }
    std::cout << "PASS emergency snapshot " << mode << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
