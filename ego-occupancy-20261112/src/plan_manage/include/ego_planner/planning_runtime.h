#pragma once

#include <ego_odometry/tracked_state.h>
#include <ego_planner/planner_core.h>
#include <ego_planner/planning_fsm.h>
#include <ego_planner/timed_trajectory.h>

#include <Eigen/Geometry>
#include <functional>
#include <memory>

namespace ego_planner {

// 应用提供的当前输入，received 使用主机单调时钟，odometry 与相机帧绑定。
struct RuntimeState {
  ego_occupancy::SourceStamp source;
  Eigen::Isometry3d T_world_camera = Eigen::Isometry3d::Identity();
  Clock::time_point received{};  // 主机steady_clock，不能填传感器时间戳。
  std::uint64_t state_id = 0;
  bool valid = false;
  std::optional<ego_odometry::TrackedOdometry> odometry;
};

struct RuntimeOptions {
  double max_state_age_sec = 0.5;
  int budget_ms = 200;
  int retry_interval_ms = 500;
};

// 待自动提交的一次世界坐标任务，等待地图和里程计就绪后消费。
struct MissionStart {
  Vec3 goal_m;
  std::string frame_id;
  std::optional<double> yaw_rad;
};

// 保存实际检查起点的快照版本与自由空间结论，便于定位 StartBlocked。
struct MissionStartCheck {
  ego_occupancy::Metadata map;
  std::uint64_t state_id = 0;
  Vec3 position_m = Vec3::Zero();
  ego_occupancy::VoxelState voxel_state = ego_occupancy::VoxelState::Outside;
  std::optional<bool> point_free;
  double state_age_ms = 0;
  double map_age_ms = 0;
};
enum class TrajectoryValidity { Invalid, PendingValidation, Ready };
const char* toString(TrajectoryValidity validity);

// 候选冻结请求、求解版本和最新复核结果，不持有地图租约。
struct RuntimeCandidate {
  std::uint64_t candidate_id = 0;
  std::uint64_t frozen_state_id = 0;
  PlanningRequest request;
  PlanResult plan;
  ego_occupancy::Metadata validated_on;
  ValidationReport latest_validation;
  bool odometry_start = false;
  bool emergency_hover = false;
  double reference_yaw_rad = 0;
  std::uint64_t parent_trajectory_id = 0;
  double switch_at_s = 0;
  bool local_target_final = false;
  bool reduced_terminal_velocity = false;
  double local_target_reference_time_s = 0;
};

// 动态执行段与待切换段共用不可变值；快线程只交换共享指针。
struct RuntimeTrajectory {
  std::shared_ptr<const RuntimeCandidate> candidate;
  TimedTrajectory trajectory;
  std::uint64_t parent_trajectory_id = 0;
  bool final_target = false;
  double progress_time_s = 0;
};

// 仅对指定轨迹、指定地图版本有效，时间为任务单调时钟。
struct RuntimeSafetyCertificate {
  std::uint64_t trajectory_id = 0;
  ego_occupancy::Metadata map;
  double checked_from_run_s = 0;
  double verified_until_run_s = 0;
  ValidationReport report;
};

// 给显示和日志使用的值视图，读取时会重新评估地图与状态时效。
struct RuntimeView {
  PlanningState state = PlanningState::WaitMap;  // 旧预览/候选验收状态，与执行状态独立。
  std::int64_t clock_origin_steady_ns = 0;
  std::string execution_state;  // 动态模式为原版 INIT/WAIT_TARGET/...；预览模式为空。
  Vec3 final_goal = Vec3::Zero();
  Vec3 measured_start_velocity = Vec3::Zero();
  bool initial_velocity_clamped = false;
  std::optional<RuntimeSafetyCertificate> safety_certificate;
  bool safety_replan = false;
  double solve_switch_at_s = 0;
  int solve_budget_ms = 0;
  double solve_boundary_run_s = 0;
  double collision_remaining_at_check_s = -1;
  BoundaryState solve_start;
  std::shared_ptr<const RuntimeTrajectory> active_trajectory;
  std::shared_ptr<const RuntimeTrajectory> pending_trajectory;
  TrajectoryValidity validity = TrajectoryValidity::Invalid;
  std::string reason = "waiting for map/state/task";
  std::uint64_t request_id = 0;
  std::uint64_t frozen_state_id = 0;
  ego_occupancy::Metadata observed_map;
  double state_age_ms = -1;
  double map_age_ms = -1;
  double pending_ms = 0;
  double last_validation_ms = 0;
  bool has_task = false;
  std::optional<PlanningRequest> frozen_request;
  std::optional<MissionStartCheck> mission_start_check;
  std::shared_ptr<const RuntimeCandidate> candidate;
  std::size_t solve_count = 0;
  std::size_t revalidation_count = 0;
  std::size_t discarded_count = 0;
};

// 在停止入口冻结上下文；历史图可能超龄/失效，不能作为执行许可。
struct EmergencyStopDiagnostic {
  std::uint64_t episode = 1;
  std::shared_ptr<const ego_occupancy::MapSnapshot> snapshot;
  ego_occupancy::ReaderStatus reader_status;
  bool snapshot_usable = false;
  RuntimeState measured_state;
};

struct RuntimeEvent {
  std::string kind;
  RuntimeView view;
  Clock::time_point time;
  std::optional<TrajectorySample> sample{};
  std::optional<TrajectorySample> previous_sample{};  // 切换时旧段的同一绝对时刻。
  double t_run_s = 0;
  // 仅失败事件短暂持有原求解版本，日志线程落盘后释放，不进入 RuntimeView。
  std::shared_ptr<const ego_occupancy::MapSnapshot> target_failure_snapshot{};
  std::shared_ptr<const EmergencyStopDiagnostic> emergency_stop_diagnostic{};
};

/// 单worker、有界最新输入；算法与IO回调均不在状态锁内执行。
/// Ready仅对view()读取瞬间的最新地图/状态成立，不是控制执行许可。
class PlanningRuntime {
 public:
  using EventSink = std::function<void(const RuntimeEvent&)>;
  PlanningRuntime(ego_occupancy::MapReader reader, PlanningConfig config,
                  RuntimeOptions options = {}, EventSink sink = {},
                  std::optional<MissionStart> mission = std::nullopt);
  ~PlanningRuntime();
  PlanningRuntime(const PlanningRuntime&) = delete;
  PlanningRuntime& operator=(const PlanningRuntime&) = delete;
  // 由应用线程推送输入，失效状态会撤销当前任务。
  void updateState(const RuntimeState& state);
  bool submit(PlanningRequest request);
  // 目标保持世界坐标，起点位置和速度由当前里程计填充。
  bool submitFromOdometry(PlanningRequest request);
  bool triggerFromOdometry(double goal_depth_m = 0.9);
  /// 相机光轴前方短段，只作静止几何探针，起点不是相机原点。
  bool triggerProbe(double start_depth_m = 0.5, double goal_depth_m = 0.9);
  void clear();
  RuntimeView view() const;
  void stop();
  std::string error() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace ego_planner
