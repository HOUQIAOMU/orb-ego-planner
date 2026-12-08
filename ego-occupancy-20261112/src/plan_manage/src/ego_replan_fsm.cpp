#include <ego_planner/ego_replan_fsm.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <deque>
#include <mutex>
#include <thread>

namespace ego_planner {
namespace occ = ego_occupancy;

namespace {
bool SameEpoch(const occ::Metadata& a, const occ::Metadata& b) {
  return a.source == b.source && a.epoch == b.epoch;
}

bool SameVersion(const occ::Metadata& a, const occ::Metadata& b) {
  return SameEpoch(a, b) && a.sequence == b.sequence;
}

const char* StateIssue(const RuntimeState& state, const occ::Metadata& map, Clock::time_point now,
                       double max_age) {
  const double age = std::chrono::duration<double>(now - state.received).count();
  if (!state.valid || age < 0 || age > max_age || state.source != map.source) {
    return "fresh matching camera state required";
  }
  const auto& odom = state.odometry;
  if (!odom || !odom->pose_valid || !odom->velocity_valid || !odom->position_w_m.allFinite() ||
      !odom->velocity_w_mps.allFinite()) {
    return "waiting for valid odometry pose and velocity";
  }
  if (odom->source != map.source || odom->state_id != state.state_id) {
    return "odometry does not match the current frame and map";
  }
  const double odom_age = std::chrono::duration<double>(now - odom->received).count();
  return odom_age < 0 || odom_age > max_age ? "odometry stale" : nullptr;
}

Roi BoundsRoi(const occ::MapSnapshot& map, const Vec3& low, const Vec3& high) {
  Roi roi;
  for (int k = 0; k < 3; ++k) {
    roi.minimum[k] =
        static_cast<int>(std::clamp(std::floor((low[k] - map.origin()[k]) / map.resolution()), 0.,
                                    double(map.dimensions()[k])));
    roi.maximum_exclusive[k] =
        static_cast<int>(std::clamp(std::ceil((high[k] - map.origin()[k]) / map.resolution()) + 1.,
                                    0., double(map.dimensions()[k])));
  }
  return roi;
}

ValidationReport Validate(const std::shared_ptr<const occ::MapSnapshot>& snapshot,
                          const RuntimeCandidate& candidate, const PlanningConfig& config,
                          WorkBudget budget, std::optional<double> suffix_begin = std::nullopt) {
  ValidationReport report;
  try {
    const auto& curve = *candidate.plan.trajectory;
    const Vec3 margin = config.half_extent + Vec3::Constant(2 * snapshot->resolution());
    const auto roi = BoundsRoi(*snapshot, curve.controlPoints().rowwise().minCoeff() - margin,
                               curve.controlPoints().rowwise().maxCoeff() + margin);
    PlanningMapView view(snapshot, roi, config.half_extent, budget, config.max_roi_voxels);
    report = suffix_begin
                 ? TrajectoryValidator{}.validateCollisionSuffix(view, curve, *suffix_begin, config,
                                                                 budget)
                 : TrajectoryValidator{}.validate(view, curve, candidate.request, config, budget);
  } catch (const std::exception& e) {
    report.status = ValidationStatus::Unverified;
    report.reason = e.what();
  }
  if (budget.status() != WorkStatus::Ready) {
    report.status = budget.status() == WorkStatus::Cancelled ? ValidationStatus::Cancelled
                                                             : ValidationStatus::Timeout;
  }
  return report;
}
}  // namespace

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
  return "INIT";
}

struct EGOReplanFSM::Impl {
  occ::MapReader reader;
  PlanningConfig config;
  MissionStart mission;
  ReplanParameters parameters;
  ReplanRuntimeOptions options;
  EventSink sink;
  SolveFunction solve;
  const Clock::time_point origin = Clock::now();
  mutable std::mutex mutex;
  std::mutex stop_mutex;
  std::condition_variable wake;
  RuntimeState state;
  RuntimeView output;
  FSMExecState exec = FSMExecState::INIT;
  std::string fatal_error;
  std::optional<occ::Metadata> mission_map;
  std::optional<GlobalTrajData> global;
  std::shared_ptr<std::atomic<bool>> cancellation = std::make_shared<std::atomic<bool>>(false);
  std::uint64_t generation = 1, next_candidate = 0;
  bool mission_enabled = true, busy = false, stream_stopped = false;
  bool reached = false;
  double yaw = 0, last_sample_s = -1, next_attempt_s = 0, pending_map_since_s = -1;
  occ::Metadata active_certificate;
  std::uint64_t certified_id = 0;
  std::uint64_t hazard_trajectory_id = 0;
  occ::Metadata hazard_map;

  struct Job {
    std::uint64_t generation = 0, id = 0;
    RuntimeState measured;
    BoundaryState start;
    double switch_at_s = 0, solve_deadline_s = 0;
    bool urgent = false;
    int budget_ms = 0;
    std::optional<GlobalTrajData> global;
    std::shared_ptr<const RuntimeTrajectory> parent;
    std::shared_ptr<std::atomic<bool>> cancellation;
  };

  std::unique_ptr<Job> job;
  std::atomic<bool> finish{false};
  bool safety_requested = false;
  occ::Metadata last_safety_request;
  std::thread fast_thread, planning_thread, safety_thread, output_thread;
  std::mutex output_mutex;
  std::condition_variable output_wake;
  std::deque<RuntimeEvent> queue;
  bool output_done = false;
  std::atomic<bool> output_overflow{false};

  Impl(occ::MapReader r, PlanningConfig c, MissionStart m, ReplanParameters p,
       ReplanRuntimeOptions o, EventSink s, SolveFunction solver)
      : reader(std::move(r)),
        config(std::move(c)),
        mission(std::move(m)),
        parameters(p),
        options(o),
        sink(std::move(s)),
        solve(std::move(solver)) {
    validateConfig(config);
    const auto positive = [](double x) { return std::isfinite(x) && x > 0; };
    if (!mission.goal_m.allFinite() || mission.frame_id != "slam_local" ||
        (mission.yaw_rad && !std::isfinite(*mission.yaw_rad)) || !positive(p.planning_horizon_m) ||
        p.planning_horizon_m > 100 || !positive(p.replan_distance_m) ||
        !positive(p.no_replan_distance_m) || !positive(o.planning.max_state_age_sec) ||
        o.planning.budget_ms < 1 || o.planning.budget_ms > 10000 ||
        o.planning.retry_interval_ms < 1 || !positive(o.switch_lead_s) || o.switch_lead_s > 5 ||
        !positive(o.map_validation_timeout_s) || o.map_validation_timeout_s > 5 ||
        !positive(o.safety_margin_s) || !positive(o.delivery_margin_s) || o.safety_margin_s > 1 ||
        o.delivery_margin_s > 1 || o.minimum_replan_budget_ms < 1 ||
        o.minimum_replan_budget_ms > o.planning.budget_ms) {
      throw std::invalid_argument("invalid EGO replan mission/limits");
    }
    if (!solve) {
      solve = [](auto snapshot, const auto& reference, const auto& start, const auto& params,
                 const auto& cfg, WorkBudget budget) {
        return EGOPlannerManager{}.reboundReplan(std::move(snapshot), reference, start, params, cfg,
                                                 budget);
      };
    }
    output.clock_origin_steady_ns =
        std::chrono::duration_cast<std::chrono::nanoseconds>(origin.time_since_epoch()).count();
    output.final_goal = mission.goal_m;
    output.execution_state = toString(exec);
    EmitLocked("StateChanged");  // 在线程启动前排入初始状态，输出侧首先看到 INIT。
    try {
      output_thread = std::thread([this] { OutputLoop(); });
      planning_thread = std::thread([this] { PlanningLoop(); });
      safety_thread = std::thread([this] { SafetyLoop(); });
      fast_thread = std::thread([this] { FastLoop(); });
    } catch (...) {
      Stop();
      throw;
    }
  }

  double RunSeconds(Clock::time_point now = Clock::now()) const {
    return std::chrono::duration<double>(now - origin).count();
  }

  // 以下 Locked 函数均持状态锁；只复制值/共享指针，不运行算法或文件 I/O。
  void StateLocked(FSMExecState value) {
    if (exec == value) {
      return;
    }
    exec = value;
    output.execution_state = toString(value);
    EmitLocked("StateChanged");
  }

  void EmitLocked(const std::string& kind, std::optional<TrajectorySample> sample = std::nullopt,
                  std::optional<TrajectorySample> previous = std::nullopt,
                  std::shared_ptr<const occ::MapSnapshot> failure_snapshot = {},
                  std::shared_ptr<const EmergencyStopDiagnostic> emergency = {}) {
    const auto now = Clock::now();
    RuntimeEvent event{kind, output, now, std::move(sample), std::move(previous), RunSeconds(now),
                       std::move(failure_snapshot), std::move(emergency)};
    {
      std::lock_guard<std::mutex> lock(output_mutex);
      // 停止事件保留一个额外槽位；采样积压不能无限占用板端内存。
      if (queue.size() >= 4096 && kind != "StopRequested") {
        output_overflow = true;
        return;
      }
      queue.push_back(std::move(event));
    }
    output_wake.notify_one();
  }

  void StopLocked(const std::string& reason, FSMExecState target = FSMExecState::EMERGENCY_STOP) {
    if (stream_stopped) {
      return;
    }
    stream_stopped = true;
    mission_enabled = false;
    cancellation->store(true);
    ++generation;
    job.reset();
    output.pending_trajectory.reset();
    output.has_task = false;
    output.validity = TrajectoryValidity::Invalid;
    output.reason = reason;
    std::shared_ptr<EmergencyStopDiagnostic> diagnostic;
    if (target == FSMExecState::EMERGENCY_STOP) {
      diagnostic = std::make_shared<EmergencyStopDiagnostic>();
      // acquire() 会拒绝超龄/失效图；排查异常需要保留此刻仍可取得的历史图。
      diagnostic->snapshot = reader.latestForDisplay();
      diagnostic->reader_status = reader.status();
      diagnostic->snapshot_usable = reader.isUsable(diagnostic->snapshot, Clock::now());
      diagnostic->measured_state = state;
    }
    StateLocked(target);
    EmitLocked("StopRequested", std::nullopt, std::nullopt, {}, std::move(diagnostic));
  }

  bool CurrentLocked(const Job& value) const {
    return !finish && !stream_stopped && value.generation == generation &&
           value.cancellation == cancellation && !cancellation->load();
  }

  bool CertifiedLocked(const occ::Metadata& map) const {
    return output.active_trajectory &&
           certified_id == output.active_trajectory->trajectory.trajectoryId() &&
           SameVersion(active_certificate, map) && output.safety_certificate &&
           output.safety_certificate->trajectory_id == certified_id &&
           SameVersion(output.safety_certificate->map, map);
  }

  double SafeUntilLocked() const {
    if (!output.safety_certificate) {
      return -1;
    }
    const auto& proof = *output.safety_certificate;
    return proof.verified_until_run_s -
           (proof.report.status == ValidationStatus::Valid ? 0 : options.safety_margin_s);
  }

  bool HazardLocked() const {
    return output.safety_certificate &&
           output.safety_certificate->report.status != ValidationStatus::Valid;
  }

  void StatusLocked(const std::string& reason) {
    if (output.reason == reason) {
      return;
    }
    output.reason = reason;
    EmitLocked("Status");
  }

  void RejectLocked(const std::string& reason,
                    std::shared_ptr<const occ::MapSnapshot> failure_snapshot = {}) {
    output.pending_trajectory.reset();
    output.reason = reason;
    ++output.discarded_count;
    EmitLocked("CandidateRejected", std::nullopt, std::nullopt, std::move(failure_snapshot));
    StateLocked(output.active_trajectory ? FSMExecState::EXEC_TRAJ : FSMExecState::GEN_NEW_TRAJ);
  }

  // GEN_NEW_TRAJ 的实测边界与 REPLAN_TRAJ 的旧曲线边界在这里明确分离。
  void QueueSolveLocked(double now, bool urgent = false) {
    if ((!urgent && (busy || output.pending_trajectory)) || now < next_attempt_s ||
        !mission_enabled || stream_stopped) {
      return;
    }
    Job value;
    value.generation = generation;
    value.measured = state;
    value.parent = output.active_trajectory;
    value.global = global;
    value.switch_at_s = now + options.switch_lead_s;
    value.cancellation = cancellation;
    value.urgent = urgent;
    if (urgent) {
      // 给求解预算和交付留时间，也尽早进入新曲线，保留避让所需的运动时间。
      value.switch_at_s =
          std::min({value.switch_at_s, SafeUntilLocked() - options.delivery_margin_s,
                    now + options.planning.budget_ms / 1000. + options.delivery_margin_s});
      const double available = value.switch_at_s - now - options.delivery_margin_s;
      if (available * 1000 < options.minimum_replan_budget_ms) {
        StopLocked("InsufficientEmergencyHandoffTime");
        return;
      }
    }
    value.budget_ms =
        std::min(options.planning.budget_ms,
                 static_cast<int>((value.switch_at_s - now - options.delivery_margin_s) * 1000));
    if (value.budget_ms < 1) {
      StopLocked("InsufficientHandoffBudget");
      return;
    }
    value.solve_deadline_s = now + value.budget_ms / 1000.;
    if (value.parent) {
      const auto& old = value.parent->trajectory;
      if (value.switch_at_s >= old.startRunSeconds() + old.duration()) {
        StatusLocked("InsufficientHandoffTime");
        return;
      }
      const auto start = old.sample(value.switch_at_s - old.startRunSeconds());
      value.start = {start.position, start.velocity, start.acceleration};
      StateLocked(FSMExecState::REPLAN_TRAJ);
    } else {
      value.start = {state.odometry->position_w_m, state.odometry->velocity_w_mps, Vec3::Zero()};
      output.measured_start_velocity = value.start.velocity;
      output.initial_velocity_clamped =
          parameters.start_from_rest && value.start.velocity.norm() < .05;
      if (output.initial_velocity_clamped) {
        value.start.velocity.setZero();
      }
    }
    output.safety_replan = urgent;
    output.solve_switch_at_s = value.switch_at_s;
    output.solve_budget_ms = value.budget_ms;
    output.solve_start = value.start;
    if (urgent) {
      output.reason = "obstacle/unproved suffix: replan from old p/v/a at earlier switch_at";
      EmitLocked("SafetyReplanQueued");
    }
    job = std::make_unique<Job>(std::move(value));
    busy = true;
    next_attempt_s = now + (urgent ? .02 : options.planning.retry_interval_ms / 1000.);
    wake.notify_all();
  }

  void UrgentReplanLocked(double now, const occ::Metadata& map) {
    const auto id = output.active_trajectory->trajectory.trajectoryId();
    if (hazard_trajectory_id == id && SameVersion(hazard_map, map)) {
      return;
    }
    hazard_trajectory_id = id;
    hazard_map = map;
    cancellation->store(true);
    cancellation = std::make_shared<std::atomic<bool>>(false);
    ++generation;
    job.reset();
    if (output.pending_trajectory) {
      RejectLocked("SafetyPreemptedPendingCandidate");
    }
    next_attempt_s = 0;
    QueueSolveLocked(now, true);  // 单槽可覆盖，正在运行的普通任务协作取消。
  }

  void SampleLocked(double time) {
    if (time <= last_sample_s || !output.active_trajectory) {
      return;
    }
    const auto& trajectory = output.active_trajectory->trajectory;
    const double relative = time == trajectory.startRunSeconds() + trajectory.duration()
                                ? trajectory.duration()
                                : time - trajectory.startRunSeconds();
    const auto sample = trajectory.sample(relative);
    last_sample_s = time;
    EmitLocked("TrajectorySample", sample);
  }

  // 10 ms 快线程：输入门控、切换、参考采样与调度；没有求解、碰撞递归、写盘。
  void Tick() {
    std::lock_guard<std::mutex> lock(mutex);
    auto map = reader.acquire();
    // 状态更新与取时刻在同一锁序内：新 received 不会相对旧 now 被误判为未来。
    const auto now = Clock::now();
    const double run = RunSeconds(now);
    if (finish || stream_stopped) {
      return;
    }
    if (output_overflow) {
      StopLocked("OutputBackpressure");
      return;
    }
    if (!map) {
      if (output.has_task || output.active_trajectory) {
        StopLocked("map invalid/stale");
      } else {
        StatusLocked("map invalid/stale; waiting for current map");
      }
      return;
    }
    const auto meta = map->metadata();
    output.observed_map = meta;
    if (!SameVersion(last_safety_request, meta)) {
      last_safety_request = meta;
      safety_requested = true;
      wake.notify_all();
    }
    output.map_age_ms = std::chrono::duration<double, std::milli>(now - meta.received).count();
    output.state_age_ms = std::chrono::duration<double, std::milli>(now - state.received).count();
    if (mission.frame_id != meta.frame_id || (mission_map && !SameEpoch(*mission_map, meta))) {
      StopLocked("map frame/source/epoch changed; mission coordinates require confirmation");
      return;
    }
    mission_map = meta;
    if (const auto issue = StateIssue(state, meta, now, options.planning.max_state_age_sec)) {
      if (output.has_task || output.active_trajectory) {
        StopLocked(issue);
      } else {
        StatusLocked(issue);
      }
      return;
    }
    if (exec == FSMExecState::INIT) {
      StateLocked(FSMExecState::WAIT_TARGET);
    }
    if (!output.active_trajectory) {
      QueueSolveLocked(run);
    } else {
      const bool certified = CertifiedLocked(meta);
      output.validity =
          certified ? TrajectoryValidity::Ready : TrajectoryValidity::PendingValidation;
      if (!certified) {
        if (pending_map_since_s < 0) {
          pending_map_since_s = run;
          StatusLocked("active curve awaiting current-map certification");
        }
        if (run - pending_map_since_s > options.map_validation_timeout_s) {
          StopLocked("ActiveMapCertificationTimeout");
        }
        return;
      }
      pending_map_since_s = -1;
      if (run >= SafeUntilLocked() && HazardLocked()) {
        StopLocked("VerifiedSuffixExhausted");
        return;
      }
    }
    auto pending = output.pending_trajectory;
    if (pending && run >= pending->trajectory.startRunSeconds()) {
      const auto old = output.active_trajectory;
      const bool parent_matches =
          pending->parent_trajectory_id == (old ? old->trajectory.trajectoryId() : 0);
      const bool map_matches = SameVersion(pending->candidate->validated_on, meta);
      if (run - pending->trajectory.startRunSeconds() > options.delivery_margin_s) {
        RejectLocked("MissedSwitchDeadline");
      } else if (!parent_matches || !map_matches ||
                 (old && (!CertifiedLocked(meta) ||
                          pending->trajectory.startRunSeconds() > SafeUntilLocked()))) {
        RejectLocked(map_matches ? "ParentTrajectoryMismatch" : "SwitchMapVersionMismatch");
      } else {
        const double switch_at = pending->trajectory.startRunSeconds();
        std::optional<TrajectorySample> previous;
        const auto next = pending->trajectory.sample(0);
        if (old) {
          previous = old->trajectory.sample(switch_at - old->trajectory.startRunSeconds());
        }
        const bool continuous =
            !previous ||
            ((previous->position - next.position).norm() <= config.boundary_tolerance &&
             (previous->velocity - next.velocity).norm() <= config.boundary_tolerance &&
             (previous->acceleration - next.acceleration).norm() <= config.boundary_tolerance);
        if (!continuous || switch_at <= last_sample_s) {
          RejectLocked("BoundaryContinuityMismatch");
        } else {
          output.active_trajectory = pending;
          output.pending_trajectory.reset();
          output.candidate = pending->candidate;
          active_certificate = meta;
          certified_id = pending->trajectory.trajectoryId();
          RuntimeSafetyCertificate proof;
          proof.trajectory_id = certified_id;
          proof.map = meta;
          proof.checked_from_run_s = switch_at;
          proof.verified_until_run_s = switch_at + pending->trajectory.duration();
          proof.report = pending->candidate->latest_validation;
          proof.report.verified_until_s = pending->trajectory.duration();
          output.safety_certificate = proof;
          hazard_trajectory_id = 0;
          output.validity = TrajectoryValidity::Ready;
          output.state = PlanningState::Ready;
          output.reason = "virtual trajectory active";
          StateLocked(FSMExecState::EXEC_TRAJ);
          if (global) {
            global->last_progress_time_s =
                std::max(global->last_progress_time_s, pending->progress_time_s);
          }
          EmitLocked(old ? "TrajectorySwitched" : "TrajectoryActivated", next, previous);
          SampleLocked(switch_at);  // 同一时刻只输出新段 t_rel=0，保留精确切换样本。
        }
      }
    }
    const auto active = output.active_trajectory;
    if (!active) {
      return;
    }
    const double end = active->trajectory.startRunSeconds() + active->trajectory.duration();
    if (run >= end) {
      SampleLocked(end);
      const auto terminal = active->trajectory.sample(active->trajectory.duration());
      if (active->final_target &&
          (terminal.position - mission.goal_m).norm() <= config.boundary_tolerance) {
        reached = true;
        EmitLocked("ReachedGoal", terminal);
        StopLocked("ReachedGoal", FSMExecState::WAIT_TARGET);
      } else {
        StopLocked("LocalTrajectoryExhausted");
      }
      return;
    }
    SampleLocked(run);
    if (busy || output.pending_trajectory) {
      return;
    }
    const auto current = active->trajectory.sample(run - active->trajectory.startRunSeconds());
    const auto start = active->trajectory.sample(0);
    const bool progressed =
        (current.position - start.position).norm() >= parameters.replan_distance_m;
    const bool far_from_goal =
        (mission.goal_m - current.position).norm() >= parameters.no_replan_distance_m;
    const bool running_out =
        !active->final_target &&
        end - run <= options.switch_lead_s + options.planning.budget_ms / 1000. + .1;
    // 对应原版 EXEC_TRAJ 距离判定；局部段将耗尽时必须继续或明确停止，不能误报完成。
    if ((progressed && far_from_goal) || running_out) {
      QueueSolveLocked(run, HazardLocked());
    } else if (HazardLocked()) {
      QueueSolveLocked(run, true);
    }
  }

  void Fail(const std::exception& error) {
    std::lock_guard<std::mutex> lock(mutex);
    fatal_error = error.what();
    StopLocked("runtime failure: " + fatal_error);
    finish = true;
    wake.notify_all();
  }

  void FastLoop() {
    try {
      auto next = Clock::now();
      while (!finish) {
        Tick();
        next += std::chrono::milliseconds(10);
        if (next < Clock::now()) {
          next = Clock::now();
        }
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait_until(lock, next, [this] { return finish.load(); });
      }
    } catch (const std::exception& e) {
      Fail(e);
    }
  }

  // 后台求解：同一预算涵盖选目标、求解、最新地图复核与结果提交。
  void ProcessJob(Job& value) {
    auto snapshot = reader.acquire();
    if (!snapshot) {
      std::lock_guard<std::mutex> lock(mutex);
      if (CurrentLocked(value)) {
        StatusLocked("map invalid/stale; waiting for current map");
      }
      return;
    }
    const auto meta = snapshot->metadata();
    const auto begin = Clock::now();
    WorkBudget budget{origin + std::chrono::duration_cast<Clock::duration>(
                                   std::chrono::duration<double>(value.solve_deadline_s)),
                      value.cancellation.get()};
    auto reference = value.global;
    if (!value.parent) {
      MissionStartCheck check;
      check.map = meta;
      check.state_id = value.measured.state_id;
      check.position_m = value.start.position;
      check.voxel_state = snapshot->query(check.position_m).state;
      check.state_age_ms =
          std::chrono::duration<double, std::milli>(begin - value.measured.received).count();
      check.map_age_ms = std::chrono::duration<double, std::milli>(begin - meta.received).count();
      if (check.voxel_state == occ::VoxelState::Outside) {
        check.point_free = false;
      } else {
        const Vec3 margin = config.half_extent + Vec3::Constant(2 * snapshot->resolution());
        PlanningMapView view(
            snapshot, BoundsRoi(*snapshot, check.position_m - margin, check.position_m + margin),
            config.half_extent, budget, config.max_roi_voxels);
        check.point_free = view.pointFree(check.position_m);
      }
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!CurrentLocked(value) || !reader.isUsable(snapshot) ||
            StateIssue(state, meta, Clock::now(), options.planning.max_state_age_sec)) {
          return;
        }
        output.mission_start_check = check;
        if (!check.point_free.value_or(false)) {
          StatusLocked(
              "mission start blocked by occupied/inflated cells or view boundary: StartBlocked");
          return;
        }
      }
      // 首次只使用 ORB 的 p/v，a=0；声明静止启动时才允许已记录的速度死区。
      PlanningRequest initial;
      initial.start = value.start;
      initial.goal.position = mission.goal_m;
      validateRequest(initial, config);
      const auto& orientation = value.measured.odometry->orientation_w_body;
      const Vec3 heading = orientation * Vec3::UnitX();
      if (!mission.yaw_rad &&
          (!orientation.coeffs().allFinite() || std::abs(orientation.norm() - 1) > 1e-3 ||
           std::hypot(heading.x(), heading.y()) < 1e-6)) {
        std::lock_guard<std::mutex> lock(mutex);
        if (CurrentLocked(value)) {
          StopLocked("horizontal reference heading undefined");
        }
        return;
      }
      if (!reference) {
        reference = EGOPlannerManager{}.planGlobalTraj(value.start, mission.goal_m, config);
      }
      std::lock_guard<std::mutex> lock(mutex);
      if (!CurrentLocked(value)) {
        return;
      }
      if (!output.has_task) {
        yaw = mission.yaw_rad.value_or(std::atan2(heading.y(), heading.x()));
        global = reference;
        output.request_id = 1;
        output.frozen_state_id = value.measured.state_id;
        output.frozen_request = initial;
        output.has_task = true;
        output.reason = "mission submitted from odometry for virtual execution";
        EmitLocked("MissionSubmitted");
      }
      StateLocked(FSMExecState::GEN_NEW_TRAJ);
    }
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!CurrentLocked(value)) {
        return;
      }
      value.id = ++next_candidate;
      ++output.solve_count;
      output.state = PlanningState::Planning;
      output.reason = value.parent ? "planning from old trajectory p/v/a at switch_at"
                                   : "planning from measured odometry";
      EmitLocked("SolveStarted");
    }
    LocalPlanResult result;
    try {
      result = solve(snapshot, *reference, value.start, parameters, config, budget);
    } catch (const std::exception& e) {
      result.plan.status = PlanStatus::InvalidInput;
      result.plan.reason = e.what();
    }
    auto candidate = std::make_shared<RuntimeCandidate>();
    candidate->candidate_id = value.id;
    candidate->frozen_state_id = value.measured.state_id;
    candidate->odometry_start = !value.parent;
    candidate->reference_yaw_rad = yaw;
    candidate->parent_trajectory_id = value.parent ? value.parent->trajectory.trajectoryId() : 0;
    candidate->switch_at_s = value.switch_at_s;
    candidate->local_target_final = result.target.final_target;
    candidate->reduced_terminal_velocity = result.reduced_terminal_velocity;
    candidate->local_target_reference_time_s = result.target.reference_time_s;
    candidate->request = result.request;
    candidate->plan = std::move(result.plan);
    // 选点失败时保留原求解版本，不能在日志线程重新 acquire 最新图代替。
    auto failure_snapshot = !result.target.valid && candidate->plan.status == PlanStatus::GoalBlocked
                                ? snapshot
                                : std::shared_ptr<const occ::MapSnapshot>{};
    snapshot.reset();  // 正常路径释放租约；失败路径由诊断事件短暂保留。
    auto latest = reader.acquire();
    if (candidate->plan.status == PlanStatus::Success && candidate->plan.trajectory && latest &&
        budget.status() == WorkStatus::Ready) {
      candidate->validated_on = latest->metadata();
      const auto validation_began = Clock::now();
      candidate->latest_validation = Validate(latest, *candidate, config, budget);
      std::lock_guard<std::mutex> lock(mutex);
      if (CurrentLocked(value)) {
        output.last_validation_ms =
            std::chrono::duration<double, std::milli>(Clock::now() - validation_began).count();
      }
    }
    latest.reset();
    std::shared_ptr<RuntimeTrajectory> pending;
    std::string attitude_error;
    if (candidate->plan.status == PlanStatus::Success && candidate->plan.trajectory &&
        candidate->latest_validation.status == ValidationStatus::Valid &&
        budget.status() == WorkStatus::Ready) {
      try {
        pending = std::make_shared<RuntimeTrajectory>(RuntimeTrajectory{
            candidate,
            TimedTrajectory(*candidate->plan.trajectory, 1, value.id, value.switch_at_s, yaw),
            value.parent ? value.parent->trajectory.trajectoryId() : 0, result.target.final_target,
            result.target.progress_time_s});
        pending->trajectory.validateAttitude();
      } catch (const std::exception& e) {
        attitude_error = std::string("CandidateAttitudeInvalid: ") + e.what();
      }
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (!CurrentLocked(value)) {
      return;
    }
    output.candidate = candidate;
    if (RunSeconds() >= value.switch_at_s) {
      RejectLocked("MissedSwitchDeadline", std::move(failure_snapshot));
      return;
    }
    if (!attitude_error.empty()) {
      RejectLocked(attitude_error);
      return;
    }
    if (!pending || budget.status() != WorkStatus::Ready) {
      const auto reason = budget.status() != WorkStatus::Ready
                              ? "PlanningBudgetExceeded"
                              : (candidate->plan.status == PlanStatus::Success
                                     ? std::string("LatestMapValidation: ") +
                                           toString(candidate->latest_validation.status)
                                     : std::string(toString(candidate->plan.status)) + ": " +
                                           candidate->plan.reason);
      RejectLocked(reason, std::move(failure_snapshot));
      return;
    }
    ++output.revalidation_count;
    output.validity =
        output.active_trajectory ? output.validity : TrajectoryValidity::PendingValidation;
    output.state = PlanningState::Validating;
    output.reason = "candidate accepted; awaiting scheduled switch";
    EmitLocked("Accepted");
    output.pending_trajectory = std::move(pending);
  }

  void PlanningLoop() {
    try {
      while (!finish) {
        std::unique_ptr<Job> value;
        {
          std::unique_lock<std::mutex> lock(mutex);
          wake.wait(lock, [this] { return finish || bool(job); });
          if (finish) {
            break;
          }
          value = std::move(job);
          job.reset();
        }
        ProcessJob(*value);
        std::lock_guard<std::mutex> lock(mutex);
        busy = bool(job);
      }
    } catch (const std::exception& e) {
      Fail(e);
    }
  }

  // 50 ms 独立安全线程：活动轨迹裁剪后缀，候选仍完整验收。
  void CheckMap() {
    auto snapshot = reader.acquire();
    if (!snapshot) {
      return;
    }
    const auto meta = snapshot->metadata();
    std::shared_ptr<const RuntimeTrajectory> trajectory;
    std::shared_ptr<std::atomic<bool>> token;
    std::uint64_t g;
    bool active = false;
    double begin_s = 0;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (finish || stream_stopped) {
        return;
      }
      // 变化地图的候选先复核一次，避免活动后缀每轮检查使候选饥饿。
      if (output.pending_trajectory &&
          !SameVersion(output.pending_trajectory->candidate->validated_on, meta)) {
        trajectory = output.pending_trajectory;
      } else if (output.active_trajectory) {
        trajectory = output.active_trajectory;
        active = true;
        begin_s = std::clamp(RunSeconds() - trajectory->trajectory.startRunSeconds(), 0.,
                             trajectory->trajectory.duration());
      } else {
        return;
      }
      token = cancellation;
      g = generation;
    }
    const auto began = Clock::now();
    WorkBudget budget{began + std::chrono::milliseconds(options.planning.budget_ms), token.get()};
    const auto validation = Validate(snapshot, *trajectory->candidate, config, budget,
                                     active ? std::optional<double>(begin_s) : std::nullopt);
    snapshot.reset();
    auto latest = reader.acquire();
    const bool current = latest && SameVersion(latest->metadata(), meta);
    latest.reset();
    std::shared_ptr<RuntimeTrajectory> updated;
    if (!active && validation.status == ValidationStatus::Valid) {
      auto candidate = std::make_shared<RuntimeCandidate>(*trajectory->candidate);
      candidate->validated_on = meta;
      candidate->latest_validation = validation;
      updated = std::make_shared<RuntimeTrajectory>(*trajectory);
      updated->candidate = std::move(candidate);
    }
    std::lock_guard<std::mutex> lock(mutex);
    if (finish || stream_stopped || g != generation || token != cancellation || !current) {
      return;
    }
    const auto expected = active ? output.active_trajectory : output.pending_trajectory;
    if (expected != trajectory) {
      return;
    }
    ++output.revalidation_count;
    output.last_validation_ms =
        std::chrono::duration<double, std::milli>(Clock::now() - began).count();
    if (!active) {
      if (updated) {
        output.pending_trajectory = std::move(updated);
      } else {
        RejectLocked("CandidateMapValidationFailed");
      }
      return;
    }
    RuntimeSafetyCertificate proof;
    proof.trajectory_id = trajectory->trajectory.trajectoryId();
    proof.map = meta;
    proof.checked_from_run_s = trajectory->trajectory.startRunSeconds() + begin_s;
    proof.verified_until_run_s =
        trajectory->trajectory.startRunSeconds() + validation.verified_until_s;
    proof.report = validation;
    // 同一地图/同一轨迹的旧证明仍然成立；预算耗尽不能撤销已经证明的前缀。
    // 版本变化时绝不继承这个区间，防止新障碍被旧证书覆盖。
    if ((validation.status == ValidationStatus::Timeout ||
         validation.status == ValidationStatus::Unverified) &&
        CertifiedLocked(meta) &&
        output.safety_certificate->checked_from_run_s <= proof.checked_from_run_s &&
        output.safety_certificate->verified_until_run_s >= proof.verified_until_run_s &&
        output.safety_certificate->verified_until_run_s >= RunSeconds()) {
      output.reason = "suffix proof deferred; retaining applicable current-map certificate";
      EmitLocked("SafetyCheckDeferred");
      return;
    }
    output.safety_certificate = proof;
    active_certificate = meta;
    certified_id = proof.trajectory_id;
    output.validity = TrajectoryValidity::Ready;
    output.reason = validation.status == ValidationStatus::Valid
                        ? "current-map collision suffix verified"
                        : "collision/unproved suffix limits old trajectory execution";
    EmitLocked("SafetyChecked");
    if (validation.status != ValidationStatus::Valid) {
      if (RunSeconds() >= SafeUntilLocked()) {
        StopLocked("VerifiedSuffixExhausted");
      } else {
        UrgentReplanLocked(RunSeconds(), meta);
      }
    }
  }

  void SafetyLoop() {
    try {
      while (!finish) {
        CheckMap();
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait_for(lock, std::chrono::milliseconds(50),
                      [this] { return finish.load() || safety_requested; });
        safety_requested = false;
      }
    } catch (const std::exception& e) {
      Fail(e);
    }
  }

  // 唯一输出线程按队列顺序交付事件和样本；慢磁盘不能阻塞快线程/求解线程。
  void OutputLoop() {
    try {
      for (;;) {
        RuntimeEvent event;
        {
          std::unique_lock<std::mutex> lock(output_mutex);
          output_wake.wait(lock, [this] { return output_done || !queue.empty(); });
          if (queue.empty() && output_done) {
            return;
          }
          event = std::move(queue.front());
          queue.pop_front();
        }
        if (sink) {
          sink(event);
        }
      }
    } catch (const std::exception& e) {
      Fail(e);
    }
  }

  RuntimeView View() const {
    auto map = reader.acquire();
    std::lock_guard<std::mutex> lock(mutex);
    auto result = output;
    if (!map ||
        (map &&
         StateIssue(state, map->metadata(), Clock::now(), options.planning.max_state_age_sec)) ||
        stream_stopped || !fatal_error.empty()) {
      result.validity = TrajectoryValidity::Invalid;
    } else if (result.active_trajectory && !CertifiedLocked(map->metadata())) {
      result.validity = TrajectoryValidity::PendingValidation;
    }
    return result;
  }

  void Stop() {
    std::lock_guard<std::mutex> join_guard(stop_mutex);
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!stream_stopped && (output.has_task || output.active_trajectory)) {
        StopLocked("RuntimeStopped");
      }
      finish = true;
      cancellation->store(true);
    }
    wake.notify_all();
    if (fast_thread.joinable()) {
      fast_thread.join();
    }
    if (planning_thread.joinable()) {
      planning_thread.join();
    }
    if (safety_thread.joinable()) {
      safety_thread.join();
    }
    {
      std::lock_guard<std::mutex> lock(output_mutex);
      output_done = true;
    }
    output_wake.notify_all();
    if (output_thread.joinable()) {
      output_thread.join();
    }
  }
};

EGOReplanFSM::EGOReplanFSM(occ::MapReader reader, PlanningConfig config, MissionStart mission,
                           ReplanParameters parameters, ReplanRuntimeOptions options,
                           EventSink sink, SolveFunction solve)
    : impl_(std::make_unique<Impl>(std::move(reader), std::move(config), std::move(mission),
                                   parameters, options, std::move(sink), std::move(solve))) {
}

EGOReplanFSM::~EGOReplanFSM() {
  stop();
}

void EGOReplanFSM::updateState(const RuntimeState& state) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->finish || impl_->stream_stopped) {
    return;
  }
  impl_->state = state;
  if (impl_->output.has_task &&
      (!state.valid || (impl_->mission_map && state.source != impl_->mission_map->source))) {
    impl_->StopLocked("tracking/source invalid; mission stopped");
  }
}

void EGOReplanFSM::clear() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  impl_->StopLocked("TaskCleared", FSMExecState::WAIT_TARGET);
}

RuntimeView EGOReplanFSM::view() const {
  return impl_->View();
}

std::string EGOReplanFSM::error() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->fatal_error;
}

void EGOReplanFSM::stop() {
  if (impl_) {
    impl_->Stop();
  }
}
}  // namespace ego_planner
