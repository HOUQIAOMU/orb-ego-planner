#include "online_planning_session.h"

#include <ego_occupancy/io.h>
#include <ego_planner/planning_map_view.h>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <iostream>
#include <sstream>

#include "planning_state_adapter.h"

namespace ego_planner::app {
namespace {
std::string Json(const std::string& value) {
  std::ostringstream out;
  out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') {
      out << '\\' << c;
    } else if (c < 32) {
      out << "\\u" << std::hex << std::setw(4) << std::setfill('0') << int(c) << std::dec;
    } else {
      out << c;
    }
  }
  out << '"';
  return out.str();
}

void Stamp(std::ostream& out, const ego_occupancy::Metadata& m) {
  out << "{\"source\":[" << m.source.session << ',' << m.source.map << ',' << m.source.revision
      << "],\"epoch\":" << m.epoch << ",\"sequence\":" << m.sequence
      << ",\"frame_index\":" << m.frame_index << '}';
}

const char* VoxelName(ego_occupancy::VoxelState state) {
  switch (state) {
    case ego_occupancy::VoxelState::Free:
      return "Free";
    case ego_occupancy::VoxelState::Occupied:
      return "Occupied";
    case ego_occupancy::VoxelState::Unknown:
      return "Unknown";
    case ego_occupancy::VoxelState::Outside:
      return "Outside";
  }
  return "Outside";
}

void WriteVector(std::ostream& out, const Vec3& point) {
  out << '[';
  for (int axis = 0; axis < 3; ++axis) {
    if (axis) {
      out << ',';
    }
    if (std::isfinite(point[axis])) {
      out << point[axis];
    } else {
      out << "null";
    }
  }
  out << ']';
}

// 输出线程写盘；所有诊断均使用事件冻结的地图，不重新读取后续版本。
std::string SaveMapDiagnostic(const RuntimeEvent& event, const std::filesystem::path& root,
                              const PlanningConfig& config) {
  const auto& emergency = event.emergency_stop_diagnostic;
  const auto& snapshot = emergency ? emergency->snapshot : event.target_failure_snapshot;
  const auto& candidate = event.view.candidate;
  if (!emergency && (!snapshot || !candidate)) {
    throw std::logic_error("target failure missing snapshot/candidate");
  }
  const std::string name =
      emergency ? (emergency->episode == 1 ? "emergency-stop"
                                           : "emergency-stop-" + std::to_string(emergency->episode))
                : "target-selection-failure-" + std::to_string(candidate->candidate_id);
  const auto directory = root / name;
  if (!std::filesystem::create_directory(directory)) {
    throw std::runtime_error("refusing diagnostic artifact overwrite");
  }
  if (snapshot) {
    ego_occupancy::saveSnapshot(*snapshot, directory / "map.egovox");
  }
  std::ofstream out(directory / "diagnostics.json");
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out << std::setprecision(17) << "{\"schema_version\":1,\"kind\":"
      << Json(emergency ? "EmergencyStop" : "LocalTargetSelectionFailure")
      << ",\"candidate_id\":" << (candidate ? candidate->candidate_id : 0)
      << ",\"t_run_s\":" << event.t_run_s
      << ",\"reason\":" << Json(emergency ? event.view.reason : candidate->plan.reason)
      << ",\"plan_status\":" << (candidate ? Json(toString(candidate->plan.status)) : "null")
      << ",\"map\":";
  if (snapshot) {
    Stamp(out, snapshot->metadata());
    out << ",\"frame_id\":" << Json(snapshot->metadata().frame_id)
        << ",\"resolution_m\":" << snapshot->resolution();
  } else {
    out << "null";
  }
  if (emergency) {
    const auto& status = emergency->reader_status;
    const auto& measured = emergency->measured_state;
    out << ",\"state\":" << Json(event.view.execution_state)
        << ",\"validity\":" << Json(toString(event.view.validity))
        << ",\"snapshot_available\":" << (snapshot ? "true" : "false")
        << ",\"snapshot_usable_at_stop\":" << (emergency->snapshot_usable ? "true" : "false")
        << ",\"snapshot_age_ms_at_stop\":";
    if (snapshot) {
      out << std::chrono::duration<double, std::milli>(event.time - snapshot->metadata().received)
                 .count();
    } else {
      out << "null";
    }
    out << ",\"reader_status\":{\"accepting\":" << (status.accepting ? "true" : "false")
        << ",\"valid\":" << (status.valid ? "true" : "false") << ",\"epoch\":" << status.epoch
        << ",\"reason\":" << Json(status.reason) << '}'
        << ",\"measured_state_id\":" << measured.state_id
        << ",\"measured_state_valid\":" << (measured.valid ? "true" : "false")
        << ",\"camera_position_m\":";
    WriteVector(out, measured.T_world_camera.translation());
    out << ",\"odometry\":";
    if (measured.odometry) {
      const auto& odom = *measured.odometry;
      out << "{\"pose_valid\":" << (odom.pose_valid ? "true" : "false")
          << ",\"velocity_valid\":" << (odom.velocity_valid ? "true" : "false")
          << ",\"position_m\":";
      WriteVector(out, odom.position_w_m);
      out << ",\"velocity_mps\":";
      WriteVector(out, odom.velocity_w_mps);
      out << '}';
    } else {
      out << "null";
    }
    if (event.view.safety_certificate) {
      const auto& proof = *event.view.safety_certificate;
      out << ",\"safety_certificate\":{\"trajectory_id\":" << proof.trajectory_id
          << ",\"checked_from_run_s\":" << proof.checked_from_run_s
          << ",\"verified_until_run_s\":" << proof.verified_until_run_s
          << ",\"status\":" << Json(toString(proof.report.status))
          << ",\"first_unproved_begin_s\":" << proof.report.collision_begin
          << ",\"first_unproved_end_s\":" << proof.report.collision_end << ",\"map\":";
      Stamp(out, proof.map);
      out << '}';
    }
  }
  const auto query = [&](const char* label, const Vec3& point) {
    const auto voxel = snapshot->query(point);
    const auto index = snapshot->worldToIndex(point);
    bool point_free = false;
    if (index) {
      // 一圈相邻格覆盖 pointFree 的闭合接触检查。
      Roi roi;
      roi.minimum = (*index - Index::Ones()).cwiseMax(Index::Zero());
      roi.maximum_exclusive = (*index + Index::Constant(2)).cwiseMin(snapshot->dimensions());
      PlanningMapView view(snapshot, roi, config.half_extent,
                           WorkBudget{Clock::time_point::max(), nullptr});
      point_free = view.pointFree(point);
    }
    out << ',' << Json(label) << ":{\"position_m\":";
    WriteVector(out, point);
    out << ",\"voxel_index\":";
    if (index) {
      out << '[' << index->x() << ',' << index->y() << ',' << index->z() << ']';
    } else {
      out << "null";
    }
    out << ",\"voxel_state\":" << Json(VoxelName(voxel.state))
        << ",\"inflated\":" << (voxel.inflated ? "true" : "false")
        << ",\"point_free\":" << (point_free ? "true" : "false") << '}';
  };
  if (snapshot) {
    query("mission_goal", event.view.final_goal);
    if (candidate) {
      query("planning_start", candidate->request.start.position);
    }
    if (emergency && event.view.active_trajectory) {
      const auto& trajectory = event.view.active_trajectory->trajectory;
      const double relative =
          std::clamp(event.t_run_s - trajectory.startRunSeconds(), 0., trajectory.duration());
      query("reference_at_stop", trajectory.sample(relative).position);
    }
  }
  if (emergency) {
    // 同时保存最后候选和活动曲线；各自报告保留原验证版本，不能冒充停止地图版本。
    if (candidate) {
      const auto last = directory / "last-candidate";
      std::filesystem::create_directory(last);
      savePlanningResult(last, candidate->plan, candidate->request, config,
                         "EmergencyStopLastCandidate");
    }
    if (event.view.active_trajectory) {
      const auto& active = *event.view.active_trajectory;
      const auto path = directory / "active-trajectory";
      std::filesystem::create_directory(path);
      savePlanningResult(path, active.candidate->plan, active.candidate->request, config,
                         "EmergencyStopActiveReference");
      saveSampledTrajectory(path, active.trajectory, active.candidate->plan.planned_on.frame_id);
      out << ",\"active_trajectory_id\":" << active.trajectory.trajectoryId()
          << ",\"active_start_run_s\":" << active.trajectory.startRunSeconds()
          << ",\"active_duration_s\":" << active.trajectory.duration();
    }
  }
  out << ",\"collision_policy\":\"occupied_or_inflated;unknown_allowed\"}\n";
  out.close();
  std::ofstream complete(directory / "artifact-complete.json");
  complete.exceptions(std::ios::failbit | std::ios::badbit);
  complete << "{\"complete\":true,\"snapshot\":" << (snapshot ? "\"map.egovox\"" : "null")
           << ",\"diagnostics\":\"diagnostics.json\"}\n";
  complete.close();
  std::cout << "PLANNING_DIAGNOSTIC " << (emergency ? "emergency_stop=" : "target_failure=")
            << directory.string() << " snapshot_available=" << bool(snapshot) << std::endl;
  return snapshot ? name + "/map.egovox" : std::string{};
}

std::vector<Vec3> Sample(const Bspline& curve) {
  std::vector<Vec3> points;
  points.reserve(101);
  for (int i = 0; i <= 100; ++i) {
    points.push_back(curve.evaluate(curve.duration() * i / 100.));
  }
  return points;
}
}  // namespace

OnlinePlanningSession::OnlinePlanningSession(ego_occupancy::MapReader reader, PlanningConfig config,
                                             const std::filesystem::path& directory, double start,
                                             double goal, bool odometry_start,
                                             std::optional<MissionConfig> mission, bool hand)
    : config_(std::move(config)),
      directory_(directory),
      start_m_(start),
      goal_m_(goal),
      odometry_start_(odometry_start),
      mission_mode_(mission.has_value()) {
  if (!std::filesystem::create_directory(directory_)) {
    throw std::invalid_argument("planning output must be new");
  }
  events_.open(directory_ / "events.jsonl");
  events_.exceptions(std::ios::failbit | std::ios::badbit);
  const auto sink = [this](const RuntimeEvent& event) {
    try {
      recordEvent(event);
    } catch (const std::exception& error) {
      throw std::runtime_error("planning output " + directory_.string() + ": " + error.what());
    }
  };
  if (mission) {
    // YAML 提供目标、视距和 FSM 阈值，手动启动接口保持不变。
    active_writer_ = std::make_unique<ActiveTrajectoryWriter>(directory_, mission->frame_id);
    ReplanParameters parameters{mission->planning_horizon_m, mission->replan_distance_m,
                                mission->no_replan_distance_m};
    ReplanRuntimeOptions runtime_options;
    runtime_options.auto_start = !hand;
    runtime_options.emergency_time_s = mission->emergency_time_s;
    replan_runtime_ = std::make_unique<EGOReplanFSM>(
        std::move(reader), config_,
        MissionStart{mission->goal_m, mission->frame_id, mission->yaw_rad}, parameters,
        runtime_options, sink);
  } else {
    // 保留显式触发的几何/里程计预览，正式任务不经过旧静态运行时。
    runtime_ =
        std::make_unique<PlanningRuntime>(std::move(reader), config_, RuntimeOptions{}, sink);
  }
}

OnlinePlanningSession::~OnlinePlanningSession() {
  stop();
}

void OnlinePlanningSession::update(const ego_occupancy::CameraPose& pose, std::uint64_t id,
                                   Clock::time_point received, bool bound,
                                   const std::optional<ego_odometry::TrackedOdometry>& odometry) {
  auto state = cameraState(pose, id, received, bound);
  state.odometry = odometry;
  if (replan_runtime_) {
    replan_runtime_->updateState(state);
  } else {
    runtime_->updateState(state);
  }
}

bool OnlinePlanningSession::trigger() {
  if (mission_mode_) {
    return replan_runtime_->trigger();
  }
  if (!odometry_start_) {
    return runtime_->triggerProbe(start_m_, goal_m_);
  }
  const bool submitted = runtime_->triggerFromOdometry(goal_m_);
  if (!submitted) {
    std::cout << "PLANNING_TRIGGER " << runtime_->view().reason << '\n';
  }
  return submitted;
}

void OnlinePlanningSession::clear() {
  if (replan_runtime_) {
    replan_runtime_->clear();
  } else {
    runtime_->clear();
  }
}

std::string OnlinePlanningSession::error() const {
  return replan_runtime_ ? replan_runtime_->error() : runtime_->error();
}

RuntimeView OnlinePlanningSession::runtimeView() const {
  return replan_runtime_ ? replan_runtime_->view() : runtime_->view();
}

void OnlinePlanningSession::stop() {
  if (replan_runtime_) {
    replan_runtime_->stop();
  }
  if (runtime_) {
    runtime_->stop();
  }
}

ego_occupancy::PlanningLayer OnlinePlanningSession::layer() const {
  const auto v = runtimeView();
  ego_occupancy::PlanningLayer layer;
  layer.has_task = v.has_task;
  layer.ready = v.validity == TrajectoryValidity::Ready;
  layer.status = std::string(toString(v.validity)) + " / " +
                 (v.execution_state.empty() ? toString(v.state) : v.execution_state);
  layer.reason = v.reason;
  layer.version = v.request_id;
  if (v.frozen_request) {
    layer.start = v.frozen_request->start.position;
    layer.goal = v.frozen_request->goal.position;
  }
  if (mission_mode_) {
    layer.goal = v.final_goal;
    // 窗口只画已生效段；后台新候选不会提前替换正在显示的曲线。
    if (v.active_trajectory) {
      const auto& active = *v.active_trajectory;
      layer.version = active.trajectory.trajectoryId();
      layer.start = active.candidate->request.start.position;
      layer.trajectory = Sample(*active.candidate->plan.trajectory);
      layer.status += " / trajectory=" + std::to_string(layer.version);
    }
  } else if (v.candidate) {
    layer.version = v.candidate->candidate_id;
    if (v.candidate->plan.initial_spline) {
      layer.initial = Sample(*v.candidate->plan.initial_spline);
    }
    if (v.candidate->plan.trajectory) {
      layer.trajectory = Sample(*v.candidate->plan.trajectory);
    }
    for (const auto& span : v.candidate->plan.collision_segments) {
      layer.astar.push_back(span.astar_path);
    }
  }
  return layer;
}

void OnlinePlanningSession::recordEvent(const RuntimeEvent& e) {
  const auto& v = e.view;
  // 运行时只排队不可变状态快照；终端输出留在日志线程，避免阻塞 10 ms 快循环。
  if (!v.execution_state.empty() && v.execution_state != last_console_fsm_state_) {
    if (last_console_fsm_state_.empty()) {
      std::cout << "[FSM] state=" << v.execution_state << std::endl;
    } else {
      std::cout << "[FSM] " << last_console_fsm_state_ << " -> " << v.execution_state << std::endl;
    }
    last_console_fsm_state_ = v.execution_state;
  }
  if (e.kind == "TrajectorySample") {
    if (!active_writer_ || !e.sample) {
      throw std::logic_error("missing active trajectory sample");
    }
    active_writer_->write(e.sample->t_run_s);
    return;
  }
  if ((e.kind == "TrajectoryActivated" || e.kind == "TrajectorySwitched") && v.active_trajectory) {
    active_writer_->activate(v.active_trajectory->trajectory);
  }
  const bool has_diagnostic = e.target_failure_snapshot || e.emergency_stop_diagnostic;
  const std::string failure_snapshot_path =
      has_diagnostic ? SaveMapDiagnostic(e, directory_, config_) : std::string{};
  if (e.kind == "RuntimeStopped" && active_writer_ && v.active_trajectory) {
    active_writer_->stop(e.t_run_s, v.reason);
  }
  events_ << std::setprecision(17) << "{\"steady_ns\":"
          << std::chrono::duration_cast<std::chrono::nanoseconds>(e.time.time_since_epoch()).count()
          << ",\"collision_policy\":\"occupied_or_inflated;unknown_allowed\""
          << ",\"kind\":" << Json(e.kind) << ",\"validity\":" << Json(toString(v.validity))
          << ",\"state\":"
          << Json(v.execution_state.empty() ? toString(v.state) : v.execution_state)
          << ",\"reason\":" << Json(v.reason)
          << ",\"goal_version\":" << (v.frozen_request ? v.frozen_request->goal_version : 0)
          << ",\"frozen_state_id\":" << v.frozen_state_id << ",\"state_age_ms\":" << v.state_age_ms
          << ",\"map_age_ms\":" << v.map_age_ms << ",\"pending_ms\":" << v.pending_ms
          << ",\"validation_ms\":" << v.last_validation_ms << ",\"observed_map\":";
  Stamp(events_, v.observed_map);
  if (!failure_snapshot_path.empty()) {
    events_ << ",\"failure_snapshot\":" << Json(failure_snapshot_path);
  }
  if (e.emergency_stop_diagnostic) {
    events_ << ",\"emergency_diagnostic\":"
            << Json((e.emergency_stop_diagnostic->episode == 1
                         ? "emergency-stop"
                         : "emergency-stop-" +
                               std::to_string(e.emergency_stop_diagnostic->episode)) +
                    std::string("/diagnostics.json"));
  }
  events_ << ",\"request_id\":" << v.request_id << ",\"solves\":" << v.solve_count
          << ",\"revalidations\":" << v.revalidation_count
          << ",\"discarded\":" << v.discarded_count;
  events_ << ",\"clock_origin_steady_ns\":" << v.clock_origin_steady_ns
          << ",\"t_run_s\":" << e.t_run_s
          << ",\"initial_velocity_clamped\":" << (v.initial_velocity_clamped ? "true" : "false")
          << ",\"measured_start_velocity\":[" << v.measured_start_velocity.x() << ','
          << v.measured_start_velocity.y() << ',' << v.measured_start_velocity.z() << ']';
  if (v.active_trajectory) {
    const auto& active = *v.active_trajectory;
    events_ << ",\"trajectory_id\":" << active.trajectory.trajectoryId()
            << ",\"parent_trajectory_id\":" << active.parent_trajectory_id
            << ",\"switch_at\":" << active.trajectory.startRunSeconds();
  }
  events_ << ",\"safety_replan\":" << (v.safety_replan ? "true" : "false")
          << ",\"solve_boundary_run_s\":" << v.solve_boundary_run_s
          << ",\"collision_remaining_at_check_s\":" << v.collision_remaining_at_check_s
          << ",\"solve_switch_at\":" << v.solve_switch_at_s
          << ",\"solve_budget_ms\":" << v.solve_budget_ms << ",\"solve_start_p\":["
          << v.solve_start.position.x() << ',' << v.solve_start.position.y() << ','
          << v.solve_start.position.z() << ']' << ",\"solve_start_v\":["
          << v.solve_start.velocity.x() << ',' << v.solve_start.velocity.y() << ','
          << v.solve_start.velocity.z() << ']' << ",\"solve_start_a\":["
          << v.solve_start.acceleration.x() << ',' << v.solve_start.acceleration.y() << ','
          << v.solve_start.acceleration.z() << ']';
  if (v.safety_certificate) {
    const auto& proof = *v.safety_certificate;
    events_ << ",\"safety_certificate\":{\"trajectory_id\":" << proof.trajectory_id
            << ",\"checked_from_run_s\":" << proof.checked_from_run_s
            << ",\"verified_until_run_s\":" << proof.verified_until_run_s
            << ",\"status\":" << Json(toString(proof.report.status))
            << ",\"first_unproved_begin_s\":" << proof.report.collision_begin
            << ",\"first_unproved_end_s\":" << proof.report.collision_end << ",\"map\":";
    Stamp(events_, proof.map);
    events_ << '}';
  }
  if (e.previous_sample && e.sample) {
    const auto& old = *e.previous_sample;
    const auto& next = *e.sample;
    events_ << ",\"continuity_error\":{\"position\":" << (old.position - next.position).norm()
            << ",\"velocity\":" << (old.velocity - next.velocity).norm()
            << ",\"acceleration\":" << (old.acceleration - next.acceleration).norm() << '}';
    const auto vector = [&](const char* name, const Vec3& value) {
      events_ << ",\"" << name << "\":[" << value.x() << ',' << value.y() << ',' << value.z()
              << ']';
    };
    vector("previous_position", old.position);
    vector("previous_velocity", old.velocity);
    vector("previous_acceleration", old.acceleration);
    vector("previous_jerk", old.jerk);
    vector("next_jerk", next.jerk);
  }
  if (v.mission_start_check) {
    const auto& check = *v.mission_start_check;
    events_ << ",\"mission_start_check\":{\"state_id\":" << check.state_id
            << ",\"state_age_ms\":" << check.state_age_ms << ",\"map_age_ms\":" << check.map_age_ms
            << ",\"position_m\":[" << check.position_m.x() << ',' << check.position_m.y() << ','
            << check.position_m.z() << "],\"voxel_state\":" << Json(VoxelName(check.voxel_state))
            << ",\"point_free\":"
            << (check.point_free ? (*check.point_free ? "true" : "false") : "null") << ",\"map\":";
    Stamp(events_, check.map);
    events_ << '}';
  }
  if (e.kind == "MissionSubmitted" && v.frozen_request) {
    const auto& goal = v.frozen_request->goal.position;
    events_ << ",\"goal_m\":[" << goal.x() << ',' << goal.y() << ',' << goal.z() << ']';
  }
  if (v.candidate) {
    events_ << ",\"candidate_id\":" << v.candidate->candidate_id << ",\"planned_on\":";
    Stamp(events_, v.candidate->plan.planned_on);
    events_ << ",\"validated_on\":";
    Stamp(events_, v.candidate->validated_on);
    if (mission_mode_) {
      const auto& candidate = *v.candidate;
      events_ << ",\"candidate_parent_trajectory_id\":" << candidate.parent_trajectory_id
              << ",\"candidate_switch_at\":" << candidate.switch_at_s
              << ",\"local_target_final\":" << (candidate.local_target_final ? "true" : "false")
              << ",\"reduced_terminal_velocity\":"
              << (candidate.reduced_terminal_velocity ? "true" : "false")
              << ",\"local_target_reference_time_s\":" << candidate.local_target_reference_time_s
              << ",\"local_target_m\":[" << candidate.request.goal.position.x() << ','
              << candidate.request.goal.position.y() << ',' << candidate.request.goal.position.z()
              << ']';
    }
  }
  events_ << "}\n";
  events_.flush();
  if (e.kind != "Revalidated" && e.kind != "SafetyChecked") {
    std::cout << "PLANNING_EVENT " << e.kind << " request=" << v.request_id
              << " state=" << (v.execution_state.empty() ? toString(v.state) : v.execution_state)
              << " validity=" << toString(v.validity) << " " << v.reason << std::endl;
  }
  if (e.kind != "Accepted" || !v.candidate) {
    return;
  }
  const auto& c = *v.candidate;
  auto directory = directory_ / ("request-" + std::to_string(c.request.request_id) + "-candidate-" +
                                 std::to_string(c.candidate_id));
  if (!std::filesystem::create_directory(directory)) {
    throw std::runtime_error("refusing planning artifact overwrite");
  }
  savePlanningResult(directory, c.plan, c.request, config_,
                     mission_mode_
                         ? "OnlineDynamicCandidate"
                         : (c.odometry_start ? "OnlineOdometryPreview" : "OnlineStaticPreview"));
  saveSampledTrajectory(directory,
                        TimedTrajectory(*c.plan.trajectory, c.request.request_id, c.candidate_id,
                                        0., c.reference_yaw_rad),
                        c.plan.planned_on.frame_id);
  std::ofstream version(directory / "online-version.json");
  version.exceptions(std::ios::failbit | std::ios::badbit);
  const char* mode = mission_mode_
                         ? "HistoricalDynamicCandidateSeeActiveTimeline"
                         : (c.odometry_start ? "HistoricalOdometryPreviewNotExecutionPermission"
                                             : "HistoricalStaticPreviewNotExecutionPermission");
  version << "{\"mode\":" << Json(mode) << ",\"frozen_state_id\":" << c.frozen_state_id
          << ",\"candidate_id\":" << c.candidate_id << ",\"planned_on\":";
  Stamp(version, c.plan.planned_on);
  version << ",\"validated_on\":";
  Stamp(version, c.validated_on);
  version << ",\"latest_validation\":" << Json(toString(c.latest_validation.status))
          << ",\"validity_at_event\":" << Json(toString(v.validity)) << "}\n";
  version.close();
  std::ofstream request(directory / "request.yaml");
  request.exceptions(std::ios::failbit | std::ios::badbit);
  request << std::setprecision(17) << "request_id: " << c.request.request_id
          << "\ngoal_version: " << c.request.goal_version << '\n';
  const auto vector = [&](const char* name, const Vec3& p) {
    request << name << ": [" << p.x() << ", " << p.y() << ", " << p.z() << "]\n";
  };
  vector("start_position", c.request.start.position);
  vector("goal_position", c.request.goal.position);
  vector("start_velocity", c.request.start.velocity);
  vector("start_acceleration", c.request.start.acceleration);
  vector("goal_velocity", c.request.goal.velocity);
  vector("goal_acceleration", c.request.goal.acceleration);
  request.close();
  std::ofstream complete(directory / "artifact-complete.json");
  complete.exceptions(std::ios::failbit | std::ios::badbit);
  complete << "{\"complete\":true,\"historical_only\":true}\n";
  complete.close();
}
}  // namespace ego_planner::app
