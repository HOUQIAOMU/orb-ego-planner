#include <ego_planner/ego_replan_fsm.h>

#include <atomic>
#include <iostream>
#include <mutex>
#include <thread>

#include "test_support.h"
#include "planning_io.h"
#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <sstream>
using namespace ego_planner;
using namespace planning_test;
namespace occ = ego_occupancy;

namespace {
RuntimeState State(occ::SourceStamp source) {
  RuntimeState s;
  s.source = source;
  s.valid = true;
  s.state_id = 42;
  s.received = Clock::now();
  auto& odom = s.odometry.emplace();
  odom.source = source;
  odom.state_id = s.state_id;
  odom.received = s.received;
  odom.pose_valid = odom.velocity_valid = true;
  odom.position_w_m = {0, .05, .05};
  odom.velocity_w_mps = {.02, 0, 0};
  odom.orientation_w_body = Eigen::Quaterniond::Identity();
  return s;
}

void Fill(occ::OccupancyMapper& map, occ::SourceStamp source, int index) {
  occ::RayObservation o;
  o.source = source;
  o.frame_index = static_cast<std::uint64_t>(index);
  o.timestamp_sec = index;
  o.received = Clock::now();
  o.origin = {-.6, .05, .05};
  for (int y = -8; y <= 8; ++y) {
    for (int z = -8; z <= 8; ++z) {
      o.rays.push_back({Vec3(3.4, .05 + y * .08, .05 + z * .08), false});
    }
  }
  CHECK(map.integrate(o).published);
}

template <class F>
void Await(F predicate, double seconds = 15) {
  const auto end = Clock::now() + std::chrono::duration<double>(seconds);
  while (!predicate() && Clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  CHECK(predicate());
}
}  // namespace

int main(int argc, char** argv) {
  try {
    occ::Config mc;
    mc.size = {8, 3, 3};
    mc.resolution = .1;
    mc.max_age_sec = 30;
    mc.inflation.setZero();
    occ::SourceStamp source{10, 20, 30};
    occ::OccupancyMapper map(mc);
    map.reset(source, Vec3::Zero());
    for (int i = 1; i <= 3; ++i) {
      Fill(map, source, i);
    }
    PlanningConfig config;
    config.half_extent.setZero();
    config.nominal_speed = .7;
    config.max_velocity = 1.5;
    config.max_acceleration = 3;
    ReplanParameters params;
    params.planning_horizon_m = 1.2;
    params.replan_distance_m = .3;
    params.no_replan_distance_m = .4;
    params.start_from_rest = true;
    ReplanRuntimeOptions options;
    options.planning.max_state_age_sec = 30;
    options.planning.retry_interval_ms = 50;
    if (argc > 1) {
      const bool pump_state = std::string(argv[1]) == "fresh";
      std::atomic<int> solve_count{0};
      std::atomic<bool> arrived{false};
      EGOReplanFSM terminal(map.reader(), config,
                            MissionStart{Vec3(.55, .05, .05), "slam_local", .2}, params, options,
                            [&](const RuntimeEvent& event) {
                              if (event.kind == "SolveStarted") {
                                ++solve_count;
                              }
                              if (event.kind == "ReachedGoal") {
                                arrived = true;
                              }
                            });
      terminal.updateState(State(source));

      // 合法输入更新可以恰好发生在快线程取时钟和获取状态锁之间。
      struct Pump {
        std::atomic<bool> done{false};
        std::thread thread;

        ~Pump() {
          done = true;
          if (thread.joinable()) {
            thread.join();
          }
        }
      } pump;

      if (pump_state) {
        pump.thread = std::thread([&] {
          while (!pump.done) {
            terminal.updateState(State(source));
            std::this_thread::yield();
          }
        });
      }
      Await([&] { return arrived || terminal.view().execution_state == "EMERGENCY_STOP"; }, 6);
      CHECK(arrived && terminal.error().empty());
      terminal.stop();
      CHECK(solve_count == 1);
      std::cout << "PASS terminal completion and fresh concurrent odometry, solves=" << solve_count
                << '\n';
      return 0;
    }
    MissionStart mission{Vec3(2.5, .05, .05), "slam_local", .2};
    const char* retain = std::getenv("EGO_REPLAN_ARTIFACT_DIR");
    const auto artifact_root = retain ? std::filesystem::path(retain)
                                      : std::filesystem::temp_directory_path() /
                                            ("ego-replan-output-" + std::to_string(getpid()));
    CHECK(std::filesystem::create_directory(artifact_root));
    app::ActiveTrajectoryWriter writer(artifact_root, "slam_local");
    std::ofstream audit(artifact_root / "events.jsonl");
    audit.exceptions(std::ios::failbit | std::ios::badbit);
    std::mutex mutex;
    std::vector<RuntimeEvent> events;
    std::atomic<int> calls{0}, samples_during_delay{0};
    std::atomic<bool> delaying{false};
    EGOReplanFSM runtime(
        map.reader(), config, mission, params, options,
        [&](const RuntimeEvent& event) {
          if ((event.kind == "TrajectoryActivated" || event.kind == "TrajectorySwitched") &&
              event.view.active_trajectory) {
            writer.activate(event.view.active_trajectory->trajectory);
          }
          if (event.kind == "TrajectorySample") {
            writer.write(event.sample->t_run_s);
          }
          if (event.kind == "StopRequested") {
            writer.stop(event.t_run_s, event.view.reason);
          }
          if (event.kind == "Accepted" && event.view.candidate) {
            const auto& candidate = *event.view.candidate;
            const auto directory =
                artifact_root / ("candidate-" + std::to_string(candidate.candidate_id));
            CHECK(std::filesystem::create_directory(directory));
            app::savePlanningResult(directory, candidate.plan, candidate.request, config,
                                    "SyntheticTask3Contract");
          }
          if (event.kind != "TrajectorySample") {
            audit << std::setprecision(17) << "{\"kind\":\"" << event.kind
                  << "\",\"t_run_s\":" << event.t_run_s;
            if (event.view.active_trajectory) {
              const auto& active = *event.view.active_trajectory;
              audit << ",\"trajectory_id\":" << active.trajectory.trajectoryId()
                    << ",\"parent_trajectory_id\":" << active.parent_trajectory_id
                    << ",\"switch_at\":" << active.trajectory.startRunSeconds();
            }
            if (event.sample && event.previous_sample) {
              audit << ",\"p_error\":"
                    << (event.sample->position - event.previous_sample->position).norm()
                    << ",\"v_error\":"
                    << (event.sample->velocity - event.previous_sample->velocity).norm()
                    << ",\"a_error\":"
                    << (event.sample->acceleration - event.previous_sample->acceleration).norm();
            }
            audit << "}\n";
            audit.flush();
            std::cerr << event.kind << " " << event.view.execution_state << " " << event.view.reason
                      << '\n';
          }
          if (event.kind == "TrajectorySample" && delaying) {
            ++samples_during_delay;
          }
          std::lock_guard<std::mutex> lock(mutex);
          events.push_back(event);
        },
        [&](auto snapshot, const auto& global, const auto& start, const auto& parameters,
            const auto& cfg, WorkBudget budget) {
          const int call = ++calls;
          if (call == 2) {
            delaying = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(650));
            delaying = false;
          }
          return EGOPlannerManager{}.reboundReplan(snapshot, global, start, parameters, cfg,
                                                   budget);
        });
    auto state = State(source);
    runtime.updateState(state);
    Await([&] { return bool(runtime.view().active_trajectory) || !runtime.error().empty(); }, 3);
    CHECK(runtime.error().empty());
    auto first = runtime.view();
    CHECK(first.execution_state == "EXEC_TRAJ");
    CHECK(first.initial_velocity_clamped);
    CHECK(first.measured_start_velocity.isApprox(Vec3(.02, 0, 0)));
    CHECK(first.active_trajectory->candidate->request.start.velocity.isZero());
    CHECK(first.active_trajectory->candidate->frozen_state_id == 42);
    // 接续必须用旧样条，不应重新取下面这份故意改变的实测位置和速度。
    state.odometry->position_w_m = {.1, .05, .05};
    state.odometry->velocity_w_mps = {.11, .02, 0};
    state.received = state.odometry->received = Clock::now();
    runtime.updateState(state);
    Await(
        [&] {
          std::lock_guard<std::mutex> lock(mutex);
          for (const auto& event : events) {
            if (event.kind == "ReachedGoal") {
              return true;
            }
          }
          if (!runtime.error().empty()) {
            throw std::runtime_error(runtime.error());
          }
          return false;
        },
        20);
    runtime.stop();
    CHECK(runtime.error().empty());
    CHECK(samples_during_delay >= 20);
    std::ifstream recorded(artifact_root / "active_trajectory.csv");
    std::string row;
    CHECK(bool(std::getline(recorded, row)));
    double csv_time = -1;
    while (std::getline(recorded, row)) {
      std::istringstream fields(row);
      std::string field;
      std::vector<double> values;
      while (std::getline(fields, field, ',')) {
        values.push_back(std::stod(field));
      }
      CHECK(values.size() == 20 && values[2] > csv_time);
      for (double value : values) {
        CHECK(std::isfinite(value));
      }
      csv_time = values[2];
    }
    std::size_t switches = 0, late = 0, reached = 0, samples = 0;
    double last_t = -1;
    std::uint64_t rejected_id = 0;
    std::lock_guard<std::mutex> lock(mutex);
    for (const auto& event : events) {
      if (event.kind == "CandidateRejected" && event.view.reason == "MissedSwitchDeadline") {
        ++late;
        if (event.view.candidate) {
          rejected_id = event.view.candidate->candidate_id;
        }
      }
      if (event.kind == "TrajectorySwitched") {
        ++switches;
        CHECK(event.sample && event.previous_sample);
        CHECK(event.sample->t_rel_s == 0);
        CHECK((event.sample->position - event.previous_sample->position).norm() <=
              config.boundary_tolerance);
        CHECK((event.sample->velocity - event.previous_sample->velocity).norm() <=
              config.boundary_tolerance);
        CHECK((event.sample->acceleration - event.previous_sample->acceleration).norm() <=
              config.boundary_tolerance);
        CHECK(event.sample->velocity.norm() > 0.01);
      }
      if (event.kind == "TrajectorySample") {
        ++samples;
        CHECK(event.sample && event.sample->t_run_s > last_t);
        last_t = event.sample->t_run_s;
        CHECK(event.sample->trajectory_id != rejected_id || rejected_id == 0);
        CHECK(event.sample->position.allFinite() && event.sample->velocity.allFinite());
        CHECK(event.sample->acceleration.allFinite() && event.sample->jerk.allFinite());
        CHECK(std::abs(event.sample->orientation.norm() - 1) < 1e-9);
      }
      if (event.kind == "ReachedGoal") {
        ++reached;
        CHECK(event.sample &&
              (event.sample->position - mission.goal_m).norm() <= config.boundary_tolerance);
      }
    }
    CHECK(switches >= 1 && late >= 1 && reached == 1 && samples > 100);
    std::cout << "PASS real rolling solve: switches=" << switches << " late=" << late
              << " samples=" << samples << " samples_during_delay=" << samples_during_delay << '\n';
    // 失效后停止并禁止自动重启，明确验证与控制器无关的流生命周期。
    EGOReplanFSM invalidated(map.reader(), config, mission, params, options);
    invalidated.updateState(State(source));
    Await([&] { return bool(invalidated.view().active_trajectory); }, 3);
    map.invalidate("test tracking loss");
    Await([&] { return invalidated.view().execution_state == "EMERGENCY_STOP"; }, 2);
    CHECK(invalidated.view().validity == TrajectoryValidity::Invalid);
    invalidated.stop();
    if (!retain) {
      std::filesystem::remove_all(artifact_root);
    } else {
      std::cout << "ARTIFACT_DIR=" << artifact_root << '\n';
    }
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
