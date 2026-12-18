#include "../../common/thread_name.h"
#include <ego_planner/ego_replan_fsm.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace ego_planner {
namespace occ = ego_occupancy;

const char* toString(FSMExecState state) {
  switch (state) {
    case FSMExecState::INIT:
      return "INIT";
    case FSMExecState::WAIT_TARGET:
      return "WAIT_TARGET";
    case FSMExecState::GEN_NEW_TRAJ:
      return "GEN_NEW_TRAJ";
    case FSMExecState::REPLAN_TRAJ:
      return "REPLAN_TRAJ";
    case FSMExecState::EXEC_TRAJ:
      return "EXEC_TRAJ";
    case FSMExecState::EMERGENCY_STOP:
      return "EMERGENCY_STOP";
  }
  return "UNKNOWN";
}

struct EGOReplanFSM::Impl {
  occ::MapReader reader;
  PlanningConfig config;
  MissionStart mission;
  ReplanParameters parameters;
  ReplanRuntimeOptions options;
  EventSink sink;
  SolveFunction solve;
  EGOPlannerManager manager;
  const Clock::time_point origin = Clock::now();

  // ROS 单线程回调由 planner 线程替代；轨迹服务和文件 IO 各自独立。
  mutable std::mutex mutex;
  std::condition_variable wake, output_wake;
  std::atomic<bool> finish{false}, mission_cleared{false};
  std::thread planner_thread, sample_thread, output_thread;
  RuntimeView output;
  RuntimeState incoming, measured;
  bool input_pending = false, start_requested = false, clear_requested = false;
  bool output_done = false;
  std::deque<RuntimeEvent> events;
  std::string fatal_error;

  // 以下状态仅由 planner 线程修改，不在求解期间持有 mutex。
  FSMExecState exec = FSMExecState::INIT;
  bool have_odom = false, have_target = true, trigger_received = false;
  bool have_new_target = true, flag_escape_emergency = false;
  bool mission_submitted = false, safety_replan = false;
  unsigned consecutive_gen_failures = 0;
  std::uint64_t next_candidate = 0, next_trajectory = 0, emergency_episode = 0;
  std::optional<GlobalTrajData> global;
  BoundaryState start;
  std::shared_ptr<const RuntimeTrajectory> parent;
  double parent_time = 0, boundary_sample_run_s = 0, last_sample_run_s = -1, yaw = 0;

  Impl(occ::MapReader r, PlanningConfig c, MissionStart m, ReplanParameters p,
       ReplanRuntimeOptions o, EventSink s, SolveFunction f)
      : reader(std::move(r)),
        config(std::move(c)),
        mission(std::move(m)),
        parameters(p),
        options(o),
        sink(std::move(s)),
        solve(std::move(f)),
        trigger_received(o.auto_start) {
    validateConfig(config);
    if (!mission.goal_m.allFinite() || mission.frame_id.empty() ||
        !std::isfinite(options.emergency_time_s) || options.emergency_time_s <= 0 ||
        !std::isfinite(parameters.planning_horizon_m) || parameters.planning_horizon_m <= 0 ||
        !std::isfinite(parameters.replan_distance_m) || parameters.replan_distance_m <= 0 ||
        !std::isfinite(parameters.no_replan_distance_m) || parameters.no_replan_distance_m < 0 ||
        (mission.yaw_rad && !std::isfinite(*mission.yaw_rad))) {
      throw std::invalid_argument("invalid replanning mission/options");
    }
    output.execution_state = toString(exec);
    output.final_goal = mission.goal_m;
    output.clock_origin_steady_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(origin.time_since_epoch()).count();
    output_thread = std::thread([this] { outputLoop(); });
    sample_thread = std::thread([this] { sampleLoop(); });
    planner_thread = std::thread([this] { plannerLoop(); });
  }

  double nowSeconds() const {
    return std::chrono::duration<double>(Clock::now() - origin).count();
  }

  // 调用方持短锁；文件输出绝不阻塞规划回调或采样时钟。
  void emitLocked(const std::string& kind, std::optional<TrajectorySample> sample = {},
                  std::optional<TrajectorySample> previous = {},
                  std::shared_ptr<const occ::MapSnapshot> failure_map = {},
                  std::shared_ptr<const EmergencyStopDiagnostic> diagnostic = {}) {
    if (kind == "TrajectorySample" && events.size() >= 4096) {
      return;
    }
    RuntimeEvent event;
    event.kind = kind;
    event.view = output;
    event.time = Clock::now();
    event.t_run_s = std::chrono::duration<double>(event.time - origin).count();
    event.sample = std::move(sample);
    event.previous_sample = std::move(previous);
    event.target_failure_snapshot = std::move(failure_map);
    event.emergency_stop_diagnostic = std::move(diagnostic);
    events.push_back(std::move(event));
    output_wake.notify_one();
  }

  std::shared_ptr<const RuntimeTrajectory> activeTrajectory() const {
    std::lock_guard<std::mutex> lock(mutex);
    return output.active_trajectory;
  }

  void changeFSMExecState(FSMExecState next, const std::string& reason) {
    if (exec == next) {
      return;
    }
    exec = next;
    std::shared_ptr<EmergencyStopDiagnostic> diagnostic;
    if (next == FSMExecState::EMERGENCY_STOP) {
      diagnostic = std::make_shared<EmergencyStopDiagnostic>();
      diagnostic->snapshot = reader.latestForDisplay();
      diagnostic->reader_status = reader.status();
      diagnostic->snapshot_usable = diagnostic->snapshot && reader.isUsable(diagnostic->snapshot);
      diagnostic->measured_state = measured;
      diagnostic->episode = ++emergency_episode;
    }
    std::lock_guard<std::mutex> lock(mutex);
    output.execution_state = toString(exec);
    output.reason = reason;
    emitLocked("StateChanged");
    if (diagnostic) {
      emitLocked("StopRequested", {}, {}, {}, diagnostic);
    }
  }

  void consumeInputs() {
    std::lock_guard<std::mutex> lock(mutex);
    if (input_pending) {
      input_pending = false;
      const auto& odom = incoming.odometry;
      if (!mission_submitted) {
        have_odom = false;
      }
      if (incoming.valid && odom && odom->pose_valid && odom->velocity_valid &&
          odom->position_w_m.allFinite() && odom->velocity_w_mps.allFinite()) {
        measured = incoming;
        have_odom = true;
      }
    }
    if (start_requested) {
      trigger_received = true;
    }
    if (exec == FSMExecState::INIT) {
      output.reason = !have_odom ? "waiting for odometry pose and velocity"
                                 : (!trigger_received ? "press p to start mission" : "InputsReady");
    }
    if (clear_requested) {
      clear_requested = false;
      have_target = false;
      exec = FSMExecState::WAIT_TARGET;
      output.execution_state = toString(exec);
      output.active_trajectory.reset();
      output.validity = TrajectoryValidity::Invalid;
      output.has_task = false;
      output.reason = "TaskCleared";
      emitLocked("TaskCleared");
    }
  }

  bool publishTrajectory(const std::shared_ptr<RuntimeCandidate>& candidate, bool hover = false) {
    std::lock_guard<std::mutex> lock(mutex);
    if (finish || mission_cleared) {
      return false;
    }
    // 与 traj_server 一样在发布时重新计时；切换误差只记录，不作为拒收条件。
    const double published = nowSeconds();
    candidate->switch_at_s = published;
    auto active = std::make_shared<RuntimeTrajectory>(
        RuntimeTrajectory{candidate,
                          TimedTrajectory(*candidate->plan.trajectory, 1, ++next_trajectory,
                                          published, candidate->reference_yaw_rad),
                          candidate->parent_trajectory_id, candidate->local_target_final,
                          candidate->local_target_reference_time_s});
    std::optional<TrajectorySample> previous;
    if (output.active_trajectory) {
      previous = output.active_trajectory->trajectory.sampleReference(published);
    }
    const auto initial = active->trajectory.sample(0);
    if (!hover) {
      output.candidate = candidate;
      output.state = PlanningState::Ready;
      emitLocked("Accepted");
    }
    output.active_trajectory = active;
    output.validity = TrajectoryValidity::Ready;
    output.reason = hover ? "EmergencyHover" : "TrajectoryPublished";
    emitLocked(previous ? "TrajectorySwitched" : "TrajectoryActivated", initial, previous);
    return true;
  }

  bool callReboundReplan(bool force_polynomial, bool random_polynomial) {
    if (finish || mission_cleared) {
      return false;
    }
    const auto snapshot = reader.latestForDisplay();
    if (!snapshot) {
      return false;
    }
    const bool polynomial = have_new_target || force_polynomial;
    have_new_target = false;
    auto candidate = std::make_shared<RuntimeCandidate>();
    candidate->candidate_id = ++next_candidate;
    candidate->frozen_state_id = measured.state_id;
    candidate->odometry_start = !parent;
    candidate->parent_trajectory_id = parent ? parent->trajectory.trajectoryId() : 0;
    try {
      if (!global) {
        global = manager.planGlobalTraj(start, mission.goal_m, config);
        const Vec3 direction = mission.goal_m - start.position;
        yaw = mission.yaw_rad.value_or(std::atan2(direction.y(), direction.x()));
      }
      candidate->reference_yaw_rad = yaw;
      {
        std::lock_guard<std::mutex> lock(mutex);
        output.solve_start = start;
        output.solve_boundary_run_s = boundary_sample_run_s;
        output.solve_switch_at_s = 0;
        output.solve_budget_ms = 0;  // 原版无求解截止时刻；只保留后端数值迭代上限。
        output.safety_replan = safety_replan;
        output.observed_map = snapshot->metadata();
        output.frozen_state_id = measured.state_id;
        output.state_age_ms =
            std::chrono::duration<double, std::milli>(Clock::now() - measured.received).count();
        output.map_age_ms =
            std::chrono::duration<double, std::milli>(Clock::now() - snapshot->metadata().received)
                .count();
        ++output.solve_count;
        emitLocked(polynomial ? (random_polynomial ? "InitRandomPolynomial" : "InitPolynomial")
                              : "InitPrevious");
        if (!mission_submitted) {
          mission_submitted = true;
          output.request_id = 1;
          output.has_task = true;
          output.measured_start_velocity = start.velocity;
          output.frozen_request = PlanningRequest{};
          output.frozen_request->start = start;
          output.frozen_request->goal.position = mission.goal_m;
          emitLocked("MissionSubmitted");
        }
        emitLocked("SolveStarted");
      }
      const WorkBudget budget{Clock::time_point::max(), &finish};
      const Bspline* previous = parent ? &*parent->candidate->plan.trajectory : nullptr;
      auto result =
          solve ? solve(snapshot, *global, start, parameters, config, budget)
                : manager.reboundReplan(snapshot, *global, start, parameters, config, budget,
                                        polynomial, random_polynomial, previous, parent_time);
      candidate->request = result.request;
      candidate->plan = std::move(result.plan);
      candidate->local_target_final = result.target.final_target;
      candidate->local_target_reference_time_s = result.target.reference_time_s;
      candidate->reduced_terminal_velocity = result.reduced_terminal_velocity;
      candidate->validated_on = snapshot->metadata();
      candidate->latest_validation = candidate->plan.validation;
      if (finish) {
        return false;
      }
      if (candidate->plan.status == PlanStatus::Success && candidate->plan.trajectory) {
        TimedTrajectory(*candidate->plan.trajectory, 1, next_trajectory + 1, nowSeconds(), yaw)
            .validateAttitude();
        global->last_progress_time_s = result.target.progress_time_s;
        return publishTrajectory(candidate);
      }
    } catch (const std::exception& error) {
      candidate->request.start = start;
      candidate->plan.status = PlanStatus::InvalidInput;
      candidate->plan.reason = error.what();
    }
    std::lock_guard<std::mutex> lock(mutex);
    output.candidate = candidate;
    output.reason = candidate->plan.reason;
    ++output.discarded_count;
    emitLocked("CandidateRejected", {}, {},
               candidate->plan.reason == "NoTraversableLocalTarget" ? snapshot : nullptr);
    return false;
  }

  bool planFromCurrentTraj() {
    parent = activeTrajectory();
    if (!parent) {
      return false;
    }
    boundary_sample_run_s = nowSeconds();
    parent_time = std::clamp(boundary_sample_run_s - parent->trajectory.startRunSeconds(), 0.,
                             parent->trajectory.duration());
    const auto state = parent->trajectory.sample(parent_time);
    start = {state.position, state.velocity, state.acceleration};
    // 三次尝试使用同一组旧轨迹 p/v/a：复用旧段、普通多项式、随机多项式。
    return callReboundReplan(false, false) || (!finish && callReboundReplan(true, false)) ||
           (!finish && callReboundReplan(true, true));
  }

  void callEmergencyStop(const Vec3& position) {
    auto candidate = std::make_shared<RuntimeCandidate>();
    candidate->candidate_id = ++next_candidate;
    candidate->request.start.position = candidate->request.goal.position = position;
    candidate->emergency_hover = true;
    candidate->reference_yaw_rad = yaw;
    candidate->plan.status = PlanStatus::Success;
    candidate->plan.reason = "EmergencyHover";
    candidate->plan.planned_on.frame_id = mission.frame_id;  // 输出坐标系，不伪造地图验证版本。
    candidate->plan.trajectory = manager.EmergencyStop(position);
    publishTrajectory(candidate, true);
  }

  void execFSMCallback() {
    switch (exec) {
      case FSMExecState::INIT:
        if (have_odom && trigger_received) {
          changeFSMExecState(FSMExecState::WAIT_TARGET, "InputsReady");
        }
        break;
      case FSMExecState::WAIT_TARGET:
        if (have_target) {
          changeFSMExecState(FSMExecState::GEN_NEW_TRAJ, "TargetReady");
        }
        break;
      case FSMExecState::GEN_NEW_TRAJ:
        start = {measured.odometry->position_w_m, measured.odometry->velocity_w_mps, Vec3::Zero()};
        parent.reset();
        boundary_sample_run_s = nowSeconds();
        if (callReboundReplan(true, consecutive_gen_failures > 0)) {
          consecutive_gen_failures = 0;
          flag_escape_emergency = true;
          changeFSMExecState(FSMExecState::EXEC_TRAJ, "NewTrajectory");
        } else {
          ++consecutive_gen_failures;
        }
        break;
      case FSMExecState::REPLAN_TRAJ:
        safety_replan = false;
        if (planFromCurrentTraj()) {
          changeFSMExecState(FSMExecState::EXEC_TRAJ, "ReplanSuccess");
        }
        break;
      case FSMExecState::EXEC_TRAJ: {
        const auto active = activeTrajectory();
        if (!active) {
          break;
        }
        const double t = std::clamp(nowSeconds() - active->trajectory.startRunSeconds(), 0.,
                                    active->trajectory.duration());
        const Vec3 position = active->trajectory.sample(t).position;
        if (t > active->trajectory.duration() - .01) {
          have_target = false;
          {
            std::lock_guard<std::mutex> lock(mutex);
            output.has_task = false;
          }
          changeFSMExecState(FSMExecState::WAIT_TARGET, "TrajectoryFinished");
        } else if ((position - mission.goal_m).norm() < parameters.no_replan_distance_m ||
                   (position - active->candidate->request.start.position).norm() <
                       parameters.replan_distance_m) {
          break;
        } else {
          changeFSMExecState(FSMExecState::REPLAN_TRAJ, "ReplanDistance");
        }
        break;
      }
      case FSMExecState::EMERGENCY_STOP:
        // 原版 escape 标志保证每次急停只发布一次六点常值样条。
        if (flag_escape_emergency) {
          callEmergencyStop(measured.odometry->position_w_m);
        } else if (measured.odometry->velocity_w_mps.norm() < .1) {
          changeFSMExecState(FSMExecState::GEN_NEW_TRAJ, "StoppedReplanFromOdometry");
        }
        flag_escape_emergency = false;
        break;
    }
  }

  void checkCollisionCallback() {
    const auto active = activeTrajectory();
    const auto snapshot = reader.latestForDisplay();
    if (exec == FSMExecState::WAIT_TARGET || !active || !snapshot) {
      return;
    }
    const auto& trajectory = active->trajectory;
    const double t_cur = nowSeconds() - trajectory.startRunSeconds();
    const double duration = trajectory.duration(), t_2_3 = duration * 2. / 3.;
    occ::EgoGridMapAdapter grid(snapshot, occ::UnknownPolicy::Allow);
    for (double t = std::max(0., t_cur); t < duration; t += .01) {
      if (t_cur < t_2_3 && t >= t_2_3) {
        break;
      }
      if (grid.getInflateOccupancy(trajectory.sample(t).position) != 1) {
        continue;
      }
      {
        std::lock_guard<std::mutex> lock(mutex);
        output.collision_remaining_at_check_s = t - t_cur;
        output.observed_map = snapshot->metadata();
        emitLocked("CollisionDetected");
      }
      // 与原版顺序一致：先同步求解；全部失败才按本次检查的 t-t_cur 决定急停。
      safety_replan = true;
      if (planFromCurrentTraj()) {
        changeFSMExecState(FSMExecState::EXEC_TRAJ, "CollisionReplanSuccess");
      } else if (!finish && !mission_cleared) {
        changeFSMExecState(t - t_cur < options.emergency_time_s ? FSMExecState::EMERGENCY_STOP
                                                                : FSMExecState::REPLAN_TRAJ,
                           "CollisionReplanFailed");
      }
      safety_replan = false;
      return;
    }
  }

  void reportError(const std::exception& error) {
    std::lock_guard<std::mutex> lock(mutex);
    fatal_error = error.what();
    finish = true;
    wake.notify_all();
  }

  void plannerLoop() {
    ego::nameThread("plan-replan");
    try {
      auto next_fsm = Clock::now(), next_safety = next_fsm;
      while (!finish) {
        consumeInputs();
        if (Clock::now() >= next_fsm) {
          execFSMCallback();
          next_fsm = Clock::now() + std::chrono::milliseconds(10);
        }
        if (!finish && Clock::now() >= next_safety) {
          checkCollisionCallback();
          next_safety = Clock::now() + std::chrono::milliseconds(50);
        }
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait_until(lock, std::min(next_fsm, next_safety),
                        [this] { return finish || input_pending || clear_requested; });
      }
    } catch (const std::exception& error) {
      reportError(error);
    }
  }

  void sampleLoop() {
    ego::nameThread("plan-sample");
    try {
      while (!finish) {
        const auto next = Clock::now() + std::chrono::milliseconds(10);
        std::unique_lock<std::mutex> lock(mutex);
        if (output.active_trajectory) {
          const double run = nowSeconds();
          if (run > last_sample_run_s) {
            emitLocked("TrajectorySample",
                       output.active_trajectory->trajectory.sampleReference(run));
            last_sample_run_s = run;
          }
        }
        wake.wait_until(lock, next, [this] { return finish.load(); });
      }
    } catch (const std::exception& error) {
      reportError(error);
    }
  }

  void outputLoop() {
    ego::nameThread("plan-output");
    try {
      for (;;) {
        RuntimeEvent event;
        {
          std::unique_lock<std::mutex> lock(mutex);
          output_wake.wait(lock, [this] { return output_done || !events.empty(); });
          if (events.empty() && output_done) {
            return;
          }
          event = std::move(events.front());
          events.pop_front();
        }
        if (sink) {
          sink(event);
        }
      }
    } catch (const std::exception& error) {
      reportError(error);
    }
  }

  void stop() {
    finish = true;
    wake.notify_all();
    if (planner_thread.joinable()) {
      planner_thread.join();
    }
    if (sample_thread.joinable()) {
      sample_thread.join();
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!output_done) {
        emitLocked("RuntimeStopped");
        output_done = true;
      }
    }
    output_wake.notify_all();
    if (output_thread.joinable()) {
      output_thread.join();
    }
  }
};

EGOReplanFSM::EGOReplanFSM(occ::MapReader r, PlanningConfig c, MissionStart m, ReplanParameters p,
                           ReplanRuntimeOptions o, EventSink s, SolveFunction f)
    : impl_(std::make_unique<Impl>(std::move(r), std::move(c), std::move(m), p, o, std::move(s),
                                   std::move(f))) {
}

EGOReplanFSM::~EGOReplanFSM() {
  stop();
}

void EGOReplanFSM::updateState(const RuntimeState& state) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->incoming = state;
  impl_->input_pending = true;
  impl_->wake.notify_all();
}

bool EGOReplanFSM::trigger() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->finish || impl_->mission_cleared || impl_->clear_requested ||
      impl_->options.auto_start || impl_->start_requested || impl_->output.has_task ||
      impl_->output.active_trajectory || impl_->output.execution_state != "INIT") {
    return false;
  }
  impl_->start_requested = true;
  impl_->wake.notify_all();
  return true;
}

void EGOReplanFSM::clear() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  // 显式 C 清除立即撤下参考；正在同步求解的旧任务允许返回，但不能再发布。
  impl_->mission_cleared = true;
  impl_->clear_requested = true;
  impl_->output.active_trajectory.reset();
  impl_->output.validity = TrajectoryValidity::Invalid;
  impl_->output.has_task = false;
  impl_->output.reason = "TaskCleared";
  impl_->wake.notify_all();
}

RuntimeView EGOReplanFSM::view() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  auto view = impl_->output;
  if (impl_->clear_requested) {
    view.active_trajectory.reset();
    view.validity = TrajectoryValidity::Invalid;
    view.has_task = false;
  }
  return view;
}

std::string EGOReplanFSM::error() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->fatal_error;
}

void EGOReplanFSM::stop() {
  if (impl_) {
    impl_->stop();
  }
}
}  // namespace ego_planner
