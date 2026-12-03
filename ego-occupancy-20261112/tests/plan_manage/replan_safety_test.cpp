#include <ego_planner/ego_replan_fsm.h>
#include "test_support.h"
#include "planning_io.h"
#include <sstream>
#include <atomic>
#include <mutex>
#include <thread>
#include <fstream>
#include <cstdlib>
using namespace ego_planner;
using namespace planning_test;
namespace occ = ego_occupancy;

template <class F>
void Await(F f, double seconds = 5) {
  auto end = Clock::now() + std::chrono::duration<double>(seconds);
  while (!f() && Clock::now() < end) {
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  CHECK(f());
}

int main(int argc, char** argv) {
  try {
    const std::string mode = argc > 1 ? argv[1] : "front";
    const double initial_y = (mode == "tight" || mode == "priority") ? .03999 : .039;
    occ::Config mc;
    mc.size = {10, 4, 3};
    mc.resolution = .04;
    mc.max_age_sec = 30;
    mc.inflation.setZero();
    mc.p_hit = .97;
    occ::OccupancyMapper map(mc);
    occ::SourceStamp source{1, 2, 3};
    map.reset(source, Vec3::Zero());
    int frame = 0;
    auto publish = [&](Vec3 point, bool hit) {
      occ::RayObservation ray;
      ray.source = source;
      ray.frame_index = ++frame;
      ray.timestamp_sec = frame;
      ray.received = Clock::now();
      ray.origin = point + Vec3(0, -.3, 0);
      ray.rays.push_back({point, hit});
      CHECK(map.integrate(ray).published);
    };
    publish({-.5, .039, .02}, false);
    PlanningConfig cfg;
    cfg.half_extent.setZero();
    cfg.max_velocity = 3;
    cfg.max_acceleration = 8;
    cfg.nominal_speed = 1;
    ReplanParameters params;
    params.planning_horizon_m = 3;
    params.replan_distance_m = mode == "priority" ? .05 : 100;
    params.no_replan_distance_m = .1;
    ReplanRuntimeOptions opts;
    opts.planning.max_state_age_sec = 30;
    opts.planning.retry_interval_ms = 500;
    RuntimeState state;
    state.source = source;
    state.state_id = 42;
    state.valid = true;
    state.received = Clock::now();
    auto& odom = state.odometry.emplace();
    odom.source = source;
    odom.state_id = 42;
    odom.received = state.received;
    odom.pose_valid = odom.velocity_valid = true;
    odom.position_w_m = {.02, initial_y, .02};
    odom.velocity_w_mps.setZero();
    odom.orientation_w_body = Eigen::Quaterniond::Identity();
    std::mutex mutex;
    std::vector<RuntimeEvent> events;
    std::atomic<int> calls{0}, during{0};
    std::atomic<bool> normal_busy{false}, urgent_busy{false};
    const char* retain = std::getenv("EGO_SAFETY_ARTIFACT_DIR");
    const auto root = retain ? std::filesystem::path(retain) / mode
                             : std::filesystem::temp_directory_path() /
                                   ("ego-safety-" + mode + "-" + std::to_string(getpid()));
    CHECK(std::filesystem::create_directories(root));
    app::ActiveTrajectoryWriter writer(root, "slam_local");
    std::ofstream audit;
    if (const char* dir = std::getenv("EGO_SAFETY_ARTIFACT_DIR")) {
      std::filesystem::create_directories(dir);
      audit.open(std::filesystem::path(dir) / (mode + ".log"));
    }
    EGOReplanFSM runtime(
        map.reader(), cfg, MissionStart{Vec3(3.02, initial_y, .02), "slam_local", 0}, params, opts,
        [&](const RuntimeEvent& e) {
          std::lock_guard<std::mutex> lock(mutex);
          events.push_back(e);
          if (e.kind == "TrajectoryActivated" || e.kind == "TrajectorySwitched") {
            writer.activate(e.view.active_trajectory->trajectory);
          }
          if (e.kind == "TrajectorySample") {
            writer.write(e.sample->t_run_s);
          }
          if (e.kind == "StopRequested" && e.view.active_trajectory) {
            writer.stop(e.t_run_s, e.view.reason);
          }
          if (e.kind == "TrajectorySample" && urgent_busy) {
            ++during;
          }
          if (e.kind != "TrajectorySample") {
            std::cerr << mode << " " << e.kind << " " << e.t_run_s << " " << e.view.reason << '\n';
            if (audit) {
              audit << e.kind << " " << e.t_run_s << " " << e.view.reason << '\n';
            }
          }
        },
        [&](auto snapshot, const auto&, const BoundaryState& start, const auto&, const auto& config,
            WorkBudget budget) {
          int call = ++calls;
          if (mode == "priority" && call == 2) {
            normal_busy = true;
            while (budget.status() == WorkStatus::Ready) {
              std::this_thread::sleep_for(std::chrono::milliseconds(2));
            }
            normal_busy = false;
          }
          if ((mode == "late" || mode == "invalidate") && call > 1) {
            urgent_busy = true;
            std::this_thread::sleep_for(std::chrono::milliseconds(600));
            urgent_busy = false;
          }
          LocalPlanResult result;
          result.request.start = start;
          result.request.goal.position =
              call == 1 ? Vec3(3.02, initial_y, .02) : start.position + Vec3(.6, .8, 0);
          result.target.valid = true;
          result.target.final_target = call == 1;
          result.target.boundary = result.request.goal;
          // 可复现的真实样条；运行时仍做全候选几何/动力学/pva 验收。
          auto seed = SeedBuilder{}.build(result.request, config);
          result.plan.trajectory = seed.spline;
          result.plan.status = PlanStatus::Success;
          result.plan.planned_on = snapshot->metadata();
          result.plan.reason = "SyntheticSafetyContract";
          return result;
        });
    runtime.updateState(state);
    Await([&] { return bool(runtime.view().active_trajectory); });
    auto old = runtime.view().active_trajectory;
    const double activated = old->trajectory.startRunSeconds();
    auto run_now = [&] {
      return std::chrono::duration<double>(Clock::now().time_since_epoch()).count() -
             runtime.view().clock_origin_steady_ns / 1e9;
    };
    if (mode == "priority") {
      Await([&] { return normal_busy.load(); });
    } else {
      Await([&] { return run_now() - activated > .95; });
    }
    const double injected = run_now();
    double relative = injected - activated +
                      (mode == "behind"  ? -.35
                       : mode == "close" ? .1
                       : mode == "tight" ? .27
                                         : .45);
    Vec3 obstacle = old->trajectory.sample(relative).position;
    publish(obstacle, true);
    CHECK(map.reader().acquire()->query(obstacle).state == occ::VoxelState::Occupied);
    if (mode == "behind") {
      std::this_thread::sleep_for(std::chrono::milliseconds(250));
      CHECK(runtime.view().execution_state != "EMERGENCY_STOP");
      CHECK(calls == 1);
    } else if (mode == "front" || mode == "priority" || mode == "tight") {
      Await([&] {
        auto active = runtime.view().active_trajectory;
        return (active && active != old) || runtime.view().execution_state == "EMERGENCY_STOP";
      });
      auto next = runtime.view().active_trajectory;
      CHECK(next && next != old);
      CHECK(next->trajectory.startRunSeconds() - injected < opts.switch_lead_s);
      auto expected = old->trajectory.sample(next->trajectory.startRunSeconds() - activated);
      const auto& start = next->candidate->request.start;
      CHECK((start.position - expected.position).norm() < cfg.boundary_tolerance);
      CHECK((start.velocity - expected.velocity).norm() < cfg.boundary_tolerance);
      CHECK((start.acceleration - expected.acceleration).norm() < cfg.boundary_tolerance);
      if (mode == "priority") {
        CHECK(calls >= 3);
      }
    } else {
      if (mode == "invalidate") {
        Await([&] { return urgent_busy.load(); });
        map.invalidate("map lost during urgent solve");
      }
      Await([&] { return runtime.view().execution_state == "EMERGENCY_STOP"; });
      CHECK(runtime.view().active_trajectory == old);
    }
    map.invalidate("safety contract invalidation");
    Await([&] { return runtime.view().execution_state == "EMERGENCY_STOP"; });
    runtime.stop();
    CHECK(runtime.error().empty());
    std::lock_guard<std::mutex> lock(mutex);
    bool stopped = false;
    double last = -1;
    int reports = 0, queued = 0;
    for (const auto& e : events) {
      if (e.kind == "StopRequested") {
        stopped = true;
      }
      if (e.kind == "SafetyChecked") {
        ++reports;
      }
      if (e.kind == "SafetyReplanQueued") {
        ++queued;
        if (mode == "tight") {
          CHECK(e.view.solve_budget_ms < opts.planning.budget_ms &&
                e.view.solve_budget_ms >= opts.minimum_replan_budget_ms);
        }
      }
      if (e.kind == "TrajectorySample") {
        CHECK(!stopped && e.sample && e.sample->t_run_s > last);
        CHECK(e.sample->position.allFinite() && e.sample->velocity.allFinite());
        CHECK(e.sample->acceleration.allFinite() && e.sample->jerk.allFinite());
        CHECK(std::abs(e.sample->orientation.norm() - 1) < 1e-9);
        CHECK(e.view.safety_certificate);
        const auto& proof = *e.view.safety_certificate;
        CHECK(proof.trajectory_id == e.sample->trajectory_id);
        CHECK(proof.map.sequence == e.view.observed_map.sequence);
        CHECK(e.sample->t_run_s <=
              proof.verified_until_run_s -
                  (proof.report.status == ValidationStatus::Valid ? 0 : opts.safety_margin_s));
        last = e.sample->t_run_s;
      }
    }
    std::ifstream csv(root / "active_trajectory.csv");
    std::string row;
    CHECK(bool(std::getline(csv, row)));
    double csv_time = -1;
    while (std::getline(csv, row)) {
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
    CHECK(csv_time == last);
    if (!retain) {
      std::filesystem::remove_all(root);
    }
    CHECK(stopped && reports > 0);
    if (mode != "behind" && mode != "close") {
      CHECK(queued >= 1);
    }
    if (mode == "late") {
      CHECK(during >= 2);
    }
    std::cout << "PASS " << mode << " calls=" << calls << " safety_reports=" << reports
              << " samples_during_late=" << during << '\n';
  } catch (const std::exception& e) {
    std::cerr << e.what() << '\n';
    return 1;
  }
}
