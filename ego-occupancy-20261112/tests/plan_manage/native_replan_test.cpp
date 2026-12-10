#include <ego_planner/ego_replan_fsm.h>

#include <atomic>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <set>
#include <thread>
#include <unistd.h>

#include "planning_io.h"
#include "test_support.h"

using namespace ego_planner;
using namespace planning_test;
namespace occ = ego_occupancy;

namespace {
template <class F>
void Await(F predicate, double seconds = 5) {
  const auto end = Clock::now() + std::chrono::duration<double>(seconds);
  while (!predicate() && Clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(2));
  }
  CHECK(predicate());
}

RuntimeState State(occ::SourceStamp source) {
  RuntimeState state;
  state.valid = true;
  state.source = source;
  state.state_id = 1;
  state.received = Clock::now();
  auto& odom = state.odometry.emplace();
  odom.source = source;
  odom.state_id = state.state_id;
  odom.received = state.received;
  odom.pose_valid = odom.velocity_valid = true;
  odom.position_w_m = {.05, .05, .05};
  odom.velocity_w_mps = {.2, 0, 0};
  return state;
}

LocalPlanResult Result(const std::shared_ptr<const occ::MapSnapshot>& map,
                       const BoundaryState& start, const PlanningConfig& config, bool success,
                       bool lateral = false) {
  LocalPlanResult result;
  result.request.start = start;
  result.request.goal.position = {3.05, lateral ? 1.05 : .05, .05};
  result.target.valid = true;
  result.target.boundary = result.request.goal;
  result.plan.planned_on = map->metadata();
  result.plan.status = success ? PlanStatus::Success : PlanStatus::NoPath;
  result.plan.reason = success ? "SyntheticSuccess" : "SyntheticNoPath";
  if (success) {
    // Synthetic manager results need >1.6 s for the near/far collision decision fixture.
    // Keep this timing independent of production seed-time changes.
    result.plan.trajectory = SeedBuilder{}.build(result.request, config).spline.scaledTime(3.);
    result.plan.validation.status = ValidationStatus::Valid;
  }
  return result;
}
}  // namespace

int main(int argc, char** argv) {
  try {
    const bool recovery = argc > 1 && std::string(argv[1]) == "recovery";
    occ::Config map_config;
    map_config.size = {8, 4, 4};
    map_config.resolution = .05;
    map_config.inflation.setZero();
    map_config.p_hit = .97;
    map_config.p_miss = .01;
    map_config.max_age_sec = .01;  // 旧图仍可查询，不应成为额外 FSM 急停原因。
    occ::OccupancyMapper map(map_config);
    const occ::SourceStamp source{901, 1, 1};
    map.reset(source, Vec3::Zero());
    int frame = 0;
    const auto publish = [&](const Vec3& point, bool hit) {
      occ::RayObservation observation;
      observation.source = source;
      observation.frame_index = ++frame;
      observation.timestamp_sec = frame;
      observation.received = Clock::now();
      observation.origin = point + Vec3(0, -.25, 0);
      observation.rays.push_back({point, hit});
      CHECK(map.integrate(observation).published);
    };
    publish({-.5, .05, .05}, false);
    PlanningConfig config;
    config.half_extent.setZero();
    config.max_velocity = 3;
    config.max_acceleration = 8;
    ReplanParameters parameters;
    parameters.planning_horizon_m = 3.8;
    parameters.replan_distance_m = 3.5;
    parameters.no_replan_distance_m = .1;
    std::atomic<int> calls{0}, samples_while_solving{0};
    std::atomic<bool> no_deadline{true}, solving{false}, allow{true};
    std::mutex mutex;
    std::vector<std::string> initializations;
    std::vector<RuntimeEvent> transitions;
    BoundaryState recovered_start;
    std::set<std::uint64_t> sampled_ids;
    std::uint64_t hover_id = 0, recovered_id = 0;
    std::atomic<bool> block_next{false}, release_block{false}, blocked{false};
    std::atomic<std::int64_t> clear_ns{0};
    std::atomic<int> samples_after_clear{0}, activations_after_clear{0};
    bool hover_export_ok = true;
    const auto root = std::filesystem::temp_directory_path() /
                      ("ego-native-contract-" + std::to_string(getpid()));
    CHECK(std::filesystem::create_directory(root));
    app::ActiveTrajectoryWriter writer(root, "slam_local");
    EGOReplanFSM runtime(
        map.reader(), config, MissionStart{Vec3(3.05, .05, .05), "slam_local", 0.}, parameters, {},
        [&](const RuntimeEvent& event) {
          if (event.kind == "TrajectoryActivated" || event.kind == "TrajectorySwitched") {
            writer.activate(event.view.active_trajectory->trajectory);
          }
          if (event.kind == "TrajectorySample") {
            writer.write(event.sample->t_run_s);
            if (solving) {
              ++samples_while_solving;
            }
          }
          const auto clear_time = clear_ns.load();
          if (clear_time &&
              std::chrono::duration_cast<std::chrono::nanoseconds>(event.time.time_since_epoch())
                      .count() > clear_time) {
            if (event.kind == "TrajectorySample") {
              ++samples_after_clear;
            }
            if (event.kind == "TrajectorySwitched") {
              ++activations_after_clear;
            }
          }
          std::lock_guard<std::mutex> lock(mutex);
          if (event.sample && event.kind == "TrajectorySample") {
            sampled_ids.insert(event.sample->trajectory_id);
          }
          if (event.kind.rfind("Init", 0) == 0) {
            initializations.push_back(event.kind);
          }
          if (event.kind == "StateChanged" || event.kind == "StopRequested") {
            transitions.push_back(event);
          }
        },
        [&](auto snapshot, const auto&, const BoundaryState& start, const auto&, const auto& cfg,
            WorkBudget budget) {
          if (budget.deadline != Clock::time_point::max()) {
            no_deadline = false;
          }
          const int call = ++calls;
          if (recovery) {
            if (block_next) {
              blocked = true;
              while (!release_block && budget.status() == WorkStatus::Ready) {
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
              }
              blocked = false;
            }
            if (allow && call > 1) {
              std::lock_guard<std::mutex> lock(mutex);
              recovered_start = start;
            }
            return Result(snapshot, start, cfg, allow);
          }
          if (call == 4) {
            solving = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(250));
            solving = false;
          }
          return Result(snapshot, start, cfg, call == 1 || call == 4, call == 4);
        });
    auto state = State(source);
    runtime.updateState(state);
    Await([&] { return calls.load() > 0; });
    if (!recovery) {
      CHECK(no_deadline.load());
    }
    Await([&] { return bool(runtime.view().active_trajectory); });
    const auto first = runtime.view().active_trajectory;
    if (recovery) {
      allow = false;
    }
    const Vec3 first_obstacle = first->trajectory.sample(.9).position;
    publish(first_obstacle, true);
    if (!recovery) {
      Await([&] {
        auto active = runtime.view().active_trajectory;
        return active && active != first;
      });
      publish(first_obstacle, false);
      CHECK(calls == 4);
      CHECK(samples_while_solving >= 5);
      Await([&] {
        std::lock_guard<std::mutex> lock(mutex);
        return initializations.size() >= 4;
      });
      {
        std::lock_guard<std::mutex> lock(mutex);
        CHECK(initializations[1] == "InitPrevious");
        CHECK(initializations[2] == "InitPolynomial");
        CHECK(initializations[3] == "InitRandomPolynomial");
      }
      const auto second = runtime.view().active_trajectory;
      publish(second->trajectory.sample(1.6).position, true);
    }
    Await([&] { return runtime.view().execution_state == "EMERGENCY_STOP"; });
    if (recovery) {
      Await([&] {
        auto active = runtime.view().active_trajectory;
        return active && active->candidate->plan.trajectory->controlPoints().cols() == 6;
      });
      const auto hover = runtime.view().active_trajectory;
      hover_id = hover->trajectory.trajectoryId();
      std::filesystem::create_directory(root / "hover-export");
      try {
        app::saveSampledTrajectory(root / "hover-export", hover->trajectory,
                                   hover->candidate->plan.planned_on.frame_id);
      } catch (const std::invalid_argument&) {
        hover_export_ok = false;
      }
      Await([&] {
        std::lock_guard<std::mutex> lock(mutex);
        return sampled_ids.count(hover_id);
      });
      {
        std::lock_guard<std::mutex> lock(mutex);
        int stops = 0;
        for (const auto& event : transitions) {
          if (event.kind == "StopRequested") {
            ++stops;
            CHECK(event.emergency_stop_diagnostic && event.emergency_stop_diagnostic->snapshot);
            CHECK(event.emergency_stop_diagnostic->episode == 1);
          }
        }
        CHECK(stops == 1);
      }
      const auto sample = hover->trajectory.sample(.1);
      CHECK(sample.position.isApprox(state.odometry->position_w_m));
      CHECK(sample.velocity.isZero() && sample.acceleration.isZero() && sample.jerk.isZero());
      CHECK(runtime.view().execution_state == "EMERGENCY_STOP");
      publish(first_obstacle, false);
      allow = true;
      state.odometry->position_w_m = {.25, .15, .05};
      state.odometry->velocity_w_mps = {.05, 0, 0};
      state.received = state.odometry->received = Clock::now();
      runtime.updateState(state);
      Await([&] {
        const auto view = runtime.view();
        return view.execution_state == "EXEC_TRAJ" && view.active_trajectory != hover;
      });
      {
        std::lock_guard<std::mutex> lock(mutex);
        CHECK(recovered_start.position.isApprox(state.odometry->position_w_m));
      }
      const auto recovered = runtime.view().active_trajectory;
      recovered_id = recovered->trajectory.trajectoryId();
      Await([&] {
        std::lock_guard<std::mutex> lock(mutex);
        return sampled_ids.count(recovered_id);
      });
      // 显式 C 清除是保留的输入接口：求解尚未结束也不能继续输出或发布旧任务。
      block_next = true;
      publish(recovered->trajectory.sample(.9).position, true);
      Await([&] { return blocked.load(); });
      runtime.clear();
      clear_ns =
          std::chrono::duration_cast<std::chrono::nanoseconds>(Clock::now().time_since_epoch())
              .count();
      CHECK(!runtime.trigger());
      std::this_thread::sleep_for(std::chrono::milliseconds(50));
      release_block = true;
      Await([&] { return !blocked.load(); });
      std::this_thread::sleep_for(std::chrono::milliseconds(40));
    } else {
      std::lock_guard<std::mutex> lock(mutex);
      bool retried = false;
      for (const auto& event : transitions) {
        retried |= event.view.execution_state == "REPLAN_TRAJ";
      }
      CHECK(retried);
    }
    runtime.stop();
    CHECK(runtime.error().empty());
    if (recovery) {
      std::ifstream csv(root / "active_trajectory.csv");
      std::string line;
      bool hover_rows = false, recovered_rows = false;
      while (std::getline(csv, line)) {
        hover_rows |= line.rfind("1," + std::to_string(hover_id) + ",", 0) == 0;
        recovered_rows |= line.rfind("1," + std::to_string(recovered_id) + ",", 0) == 0;
      }
      CHECK(hover_rows && recovered_rows);
      std::cerr << "hover_export_ok=" << hover_export_ok
                << " samples_after_clear=" << samples_after_clear
                << " activations_after_clear=" << activations_after_clear << '\n';
      CHECK(hover_export_ok);
      CHECK(samples_after_clear == 0 && activations_after_clear == 0);
    }
    CHECK(std::filesystem::file_size(root / "active_trajectory.csv") > 1000);
    std::filesystem::remove_all(root);
    std::cout << "PASS native " << (recovery ? "hover/recovery" : "decision chain") << '\n';
  } catch (const std::exception& error) {
    std::cerr << error.what() << '\n';
    return 1;
  }
}
