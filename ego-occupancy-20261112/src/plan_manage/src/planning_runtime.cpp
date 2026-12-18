#include "../../common/thread_name.h"
#include <ego_planner/planning_runtime.h>

#include <algorithm>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <thread>

namespace ego_planner {
namespace occ = ego_occupancy;

namespace {
// 来源和 epoch 共同标识同一次地图上下文，允许其中的 sequence 继续增长。
bool SameEpoch(const occ::Metadata& a, const occ::Metadata& b) {
  return a.source == b.source && a.epoch == b.epoch;
}

// 在同一地图上下文中进一步比较发布序号，用于候选提交和复核。
bool SameVersion(const occ::Metadata& a, const occ::Metadata& b) {
  return SameEpoch(a, b) && a.sequence == b.sequence;
}

// 使用主机单调时钟判断状态年龄，并拒绝未来时间戳。
bool Fresh(const RuntimeState& state, Clock::time_point now, double age) {
  const double elapsed = std::chrono::duration<double>(now - state.received).count();
  return state.valid && elapsed >= 0 && elapsed <= age;
}

// 把世界坐标包围盒转换为地图内的半开体素 ROI。
Roi BoundsRoi(const occ::MapSnapshot& map, const Vec3& low, const Vec3& high) {
  Roi roi;
  for (int axis = 0; axis < 3; ++axis) {
    // 先在浮点域限幅，避免异常几何导致浮点转int溢出。
    roi.minimum[axis] =
        static_cast<int>(std::clamp(std::floor((low[axis] - map.origin()[axis]) / map.resolution()),
                                    0., double(map.dimensions()[axis])));
    roi.maximum_exclusive[axis] = static_cast<int>(
        std::clamp(std::ceil((high[axis] - map.origin()[axis]) / map.resolution()) + 1., 0.,
                   double(map.dimensions()[axis])));
  }
  return roi;
}

// 按曲线控制点包围盒、机体外廓和体素余量构造复核区域。
Roi CurveRoi(const occ::MapSnapshot& map, const Bspline& curve, const PlanningConfig& cfg) {
  const Vec3 margin = cfg.half_extent + Vec3::Constant(2 * map.resolution());
  return BoundsRoi(map, curve.controlPoints().rowwise().minCoeff() - margin,
                   curve.controlPoints().rowwise().maxCoeff() + margin);
}

// 返回首个里程计就绪问题；空指针表示来源、帧绑定与新鲜度均符合要求。
const char* OdometryIssue(const RuntimeState& state, const occ::Metadata& map,
                          Clock::time_point now, double max_age_sec) {
  if (!Fresh(state, now, max_age_sec) || state.source != map.source) {
    return "fresh matching camera state required";
  }
  const auto& odometry = state.odometry;
  if (!odometry || !odometry->pose_valid || !odometry->velocity_valid ||
      !odometry->position_w_m.allFinite() || !odometry->velocity_w_mps.allFinite()) {
    return "waiting for valid odometry pose and velocity";
  }
  if (odometry->source != map.source || odometry->state_id != state.state_id) {
    return "odometry does not match the current frame and map";
  }
  const auto age = std::chrono::duration<double>(now - odometry->received).count();
  return age < 0 || age > max_age_sec ? "odometry stale" : nullptr;
}
}  // namespace

const char* toString(TrajectoryValidity v) {
  switch (v) {
    case TrajectoryValidity::Invalid:
      return "INVALID";
    case TrajectoryValidity::PendingValidation:
      return "PENDING";
    case TrajectoryValidity::Ready:
      return "READY";
  }
  return "INVALID";
}

struct PlanningRuntime::Impl {
  occ::MapReader reader;
  PlanningConfig config;
  RuntimeOptions options;
  EventSink sink;
  std::string fatal_error;
  // 状态锁保护任务、输入和视图；算法与应用 I/O 回调在锁外运行。
  mutable std::mutex mutex;
  std::condition_variable wake;
  RuntimeState state;
  RuntimeView output;
  PlanningFsm fsm;
  occ::Metadata current_map;
  bool have_map = false;
  std::optional<PlanningRequest> task;
  std::optional<MissionStart> mission;
  std::optional<occ::Metadata> mission_map;
  Clock::time_point next_mission_check{};
  bool task_from_odometry = false;
  double task_yaw_rad = 0;
  occ::Metadata task_map;
  // generation 与取消标志共同阻止旧任务计算结果覆盖新任务。
  std::uint64_t frozen_id = 0, generation = 0, next_request = 0, next_candidate = 0;
  std::shared_ptr<std::atomic<bool>> cancellation = std::make_shared<std::atomic<bool>>(false);
  std::atomic<bool> finish{false};
  std::thread worker;
  Clock::time_point next_solve{}, next_validation{}, pending_since{};
  bool needs_replan = false;
  occ::Metadata attempted_on;
  std::uint64_t attempted_generation = 0, saved_candidate = 0;

  // 校验运行参数后启动单 worker；线程只在对象完成必要状态初始化后运行。
  Impl(occ::MapReader r, PlanningConfig c, RuntimeOptions o, EventSink s,
       std::optional<MissionStart> start)
      : reader(std::move(r)),
        config(std::move(c)),
        options(o),
        sink(std::move(s)),
        mission(std::move(start)) {
    validateConfig(config);
    if (mission && (!mission->goal_m.allFinite() || mission->frame_id.empty() ||
                    (mission->yaw_rad && !std::isfinite(*mission->yaw_rad)))) {
      throw std::invalid_argument("invalid mission start");
    }
    if (!std::isfinite(o.max_state_age_sec) || o.max_state_age_sec <= 0 || o.budget_ms < 1 ||
        o.budget_ms > 10000 || o.retry_interval_ms < 1) {
      throw std::invalid_argument("invalid runtime limits");
    }
    worker = std::thread([this] { Run(); });
  }

  // 调用方持有 mutex；发出取消信号并撤销任务、候选和有效性。
  void Revoke(const std::string& reason) {  // mutex已持有；不等待worker才能撤销。
    cancellation->store(true);
    ++generation;
    task.reset();
    output.has_task = false;
    output.frozen_request.reset();
    output.candidate.reset();
    output.validity = TrajectoryValidity::Invalid;
    output.reason = reason;
    fsm.onEvent({EventType::TaskCleared, current_map});
    output.state = fsm.state();
  }

  // 调用方持有 mutex；校验起点和请求，冻结任务边界、航向与取消代次。
  bool SubmitLocked(PlanningRequest request, const occ::Metadata& map, bool from_odometry = false,
                    const RuntimeState* sampled_state = nullptr) {
    if (finish) {
      return false;
    }
    const auto now = Clock::now();
    const auto& start = sampled_state ? *sampled_state : state;
    if (!Fresh(state, now, options.max_state_age_sec) || state.source != map.source) {
      output.reason = "trigger rejected: fresh matching camera state required";
      return false;
    }
    if (from_odometry) {
      if (const auto issue = OdometryIssue(start, map, now, options.max_state_age_sec)) {
        output.reason = std::string("trigger rejected: ") + issue;
        return false;
      }
      request.start = {start.odometry->position_w_m, start.odometry->velocity_w_mps, Vec3::Zero()};
    } else if (!request.start.velocity.isZero() || !request.start.acceleration.isZero() ||
               !request.goal.velocity.isZero() || !request.goal.acceleration.isZero()) {
      output.reason = "static runtime requires zero endpoint velocity/acceleration";
      return false;
    }
    try {
      validateRequest(request, config);
    } catch (const std::exception& e) {
      output.reason = e.what();
      return false;
    }
    const Vec3 heading =
        from_odometry ? start.odometry->orientation_w_body * Vec3::UnitX() : Vec3::UnitX().eval();
    const auto specified_yaw = mission ? mission->yaw_rad : std::optional<double>{};
    if (!specified_yaw && (!heading.allFinite() || std::hypot(heading.x(), heading.y()) < 1e-6)) {
      output.reason = "trigger rejected: horizontal reference heading undefined";
      return false;
    }
    task_yaw_rad = specified_yaw.value_or(std::atan2(heading.y(), heading.x()));
    cancellation->store(true);
    cancellation = std::make_shared<std::atomic<bool>>(false);
    ++generation;
    request.request_id = ++next_request;
    request.goal_version = next_request;
    current_map = map;
    have_map = true;
    fsm.onEvent({EventType::MapAvailable, map});
    fsm.onEvent({EventType::StateValid, map});
    fsm.onEvent({EventType::TaskSet, map, request.request_id, request.goal_version});
    task = request;
    task_from_odometry = from_odometry;
    task_map = map;
    frozen_id = start.state_id;
    output.frozen_state_id = frozen_id;
    needs_replan = false;
    next_validation = {};
    pending_since = Clock::now();
    output.request_id = request.request_id;
    output.has_task = true;
    output.frozen_request = request;
    output.candidate.reset();
    output.state = fsm.state();
    output.validity = TrajectoryValidity::PendingValidation;
    output.reason = from_odometry ? "odometry task queued; start is frozen"
                                  : "static task queued; start is frozen";
    wake.notify_all();
    return true;
  }

  // 在锁外查询起点的障碍膨胀层，提交前重新检查状态，并让首轮求解复用同一快照。
  bool TryStartMission(const std::shared_ptr<const occ::MapSnapshot>& snapshot) {
    if (!snapshot) {
      return false;
    }
    const auto& meta = snapshot->metadata();
    RuntimeState sampled;
    std::shared_ptr<std::atomic<bool>> token;
    Clock::time_point began;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (finish || !mission || task) {
        return false;
      }
      if (mission->frame_id != meta.frame_id || (mission_map && !SameEpoch(*mission_map, meta))) {
        mission.reset();
        output.reason = "mission cancelled: map frame/source/epoch changed or mismatched";
        return false;
      }
      mission_map = meta;
      began = Clock::now();
      if (const auto issue = OdometryIssue(state, meta, began, options.max_state_age_sec)) {
        output.reason = std::string("mission awaiting state: ") + issue;
        return false;
      }
      if (began < next_mission_check) {
        return false;
      }
      next_mission_check = began + std::chrono::milliseconds(100);
      sampled = state;
      // Losing tracking cancels in-flight probes, including before the first task is submitted.
      if (cancellation->load()) {
        cancellation = std::make_shared<std::atomic<bool>>(false);
      }
      token = cancellation;
    }

    MissionStartCheck check;
    check.map = meta;
    check.state_id = sampled.state_id;
    check.position_m = sampled.odometry->position_w_m;
    check.voxel_state = snapshot->query(check.position_m).state;
    check.state_age_ms =
        std::chrono::duration<double, std::milli>(began - sampled.odometry->received).count();
    check.map_age_ms = std::chrono::duration<double, std::milli>(began - meta.received).count();
    std::string reason;
    try {
      const WorkBudget budget{began + std::chrono::milliseconds(options.budget_ms), token.get()};
      if (check.voxel_state == occ::VoxelState::Outside) {
        check.point_free = false;
      } else {
        const Vec3 margin = config.half_extent + Vec3::Constant(2 * snapshot->resolution());
        const auto roi = BoundsRoi(*snapshot, check.position_m - margin, check.position_m + margin);
        const PlanningMapView view(snapshot, roi, config.half_extent, budget,
                                   config.max_roi_voxels);
        check.point_free = view.pointFree(check.position_m);
      }
    } catch (const std::exception& error) {
      reason = std::string("mission start check incomplete: ") + error.what();
    }

    std::lock_guard<std::mutex> lock(mutex);
    if (finish || !mission || task || token != cancellation || token->load() ||
        !reader.isUsable(snapshot) ||
        OdometryIssue(state, meta, Clock::now(), options.max_state_age_sec)) {
      return false;
    }
    output.mission_start_check = check;
    if (!check.point_free.value_or(false)) {
      output.reason =
          reason.empty()
              ? "mission start blocked by occupied/inflated cells or view boundary: StartBlocked"
              : reason;
      return false;
    }
    PlanningRequest request;
    request.goal.position = mission->goal_m;
    if (!SubmitLocked(request, meta, true, &sampled)) {
      return false;
    }
    mission.reset();
    output.reason = "mission submitted from odometry";
    return true;
  }

  // 复制显示/日志视图，并按读取时的最新地图和状态重新判断候选有效性。
  RuntimeView View() const {
    auto map = reader.latestForDisplay();
    const auto now = Clock::now();
    const bool usable = reader.isUsable(map, now);
    std::lock_guard<std::mutex> lock(mutex);
    RuntimeView result = output;
    result.state_age_ms = std::chrono::duration<double, std::milli>(now - state.received).count();
    if (map) {
      result.observed_map = map->metadata();
      result.map_age_ms =
          std::chrono::duration<double, std::milli>(now - map->metadata().received).count();
    }
    if (!fatal_error.empty()) {
      result.validity = TrajectoryValidity::Invalid;
      result.reason = "runtime failure: " + fatal_error;
      return result;
    }
    if (finish || !usable || !Fresh(state, now, options.max_state_age_sec) ||
        (map && state.source != map->metadata().source) ||
        (task && map && !SameEpoch(task_map, map->metadata()))) {
      result.validity = TrajectoryValidity::Invalid;
      result.reason =
          finish ? "runtime stopped"
                 : (!usable ? "map invalid/stale" : "camera state invalid/stale or source changed");
    } else if (result.candidate && result.candidate->plan.trajectory &&
               !SameVersion(result.candidate->validated_on, map->metadata())) {
      if (result.validity == TrajectoryValidity::Ready) {
        result.reason = "new map requires curve revalidation";
      }
      result.validity = TrajectoryValidity::PendingValidation;
      result.state = PlanningState::Validating;
    }
    if (result.validity == TrajectoryValidity::PendingValidation) {
      const auto since = output.validity == TrajectoryValidity::Ready && map
                             ? map->metadata().published
                             : pending_since;
      result.pending_ms =
          std::max(0., std::chrono::duration<double, std::milli>(now - since).count());
    }
    return result;
  }

  // 在状态锁外调用应用回调，回调可保存历史产物并报告 I/O 错误。
  void Emit(const std::string& kind) {
    if (sink) {
      sink({kind, View(), Clock::now()});
    }
  }

  // 调用方持有 mutex；防止旧任务或已失效状态下的结果提交。
  bool Current(std::uint64_t g, const occ::Metadata& map) const {
    return !finish && task && generation == g && SameEpoch(task_map, map) &&
           Fresh(state, Clock::now(), options.max_state_age_sec) && state.source == map.source;
  }

  // 执行一轮输入检查、求解或复核；耗时算法在状态锁外运行。
  void Step() {
    auto snapshot = reader.acquire();
    // Pass the exact snapshot we checked into the first planning attempt below.
    if (TryStartMission(snapshot)) {
      Emit("MissionSubmitted");
    }
    std::optional<PlanningRequest> request;
    std::shared_ptr<const RuntimeCandidate> candidate;
    std::shared_ptr<std::atomic<bool>> token;
    std::uint64_t g = 0, state_id = 0;
    bool solve = false, from_odometry = false;
    double yaw_rad = 0;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!snapshot) {
        if (task) {
          Revoke("map invalid/stale; trigger a new task after recovery");
        }
        if (have_map) {
          fsm.onEvent({EventType::MapInvalid, current_map});
        }
        have_map = false;
        output.state = fsm.state();
        return;
      }
      const auto& meta = snapshot->metadata();
      if (have_map && !SameEpoch(current_map, meta)) {
        Revoke("map source/epoch changed; task cleared");
      }
      current_map = meta;
      have_map = true;
      fsm.onEvent({EventType::MapAvailable, meta});
      if (!Fresh(state, Clock::now(), options.max_state_age_sec) || state.source != meta.source) {
        if (task) {
          Revoke("camera invalid/stale; task cleared");
        }
        fsm.onEvent({EventType::StateInvalid, meta});
        output.state = fsm.state();
        return;
      }
      fsm.onEvent({EventType::StateValid, meta});
      output.state = fsm.state();
      if (!task) {
        return;
      }
      request = task;
      candidate = output.candidate;
      token = cancellation;
      g = generation;
      state_id = frozen_id;
      from_odometry = task_from_odometry;
      yaw_rad = task_yaw_rad;
      if (candidate && candidate->plan.trajectory) {
        if (SameVersion(candidate->validated_on, meta)) {
          return;
        }
        if (Clock::now() < next_validation) {
          return;  // 失败复核也合并/限流，不能每20ms重试。
        }
        if (output.validity == TrajectoryValidity::Ready) {
          pending_since = meta.published;
        }
        output.state = PlanningState::Validating;
        output.validity = TrajectoryValidity::PendingValidation;
      } else {
        // 同一失败版本不忙循环；新图合并后按有界频率重新尝试。
        if (g == attempted_generation &&
            ((SameVersion(attempted_on, meta) && !needs_replan) || Clock::now() < next_solve)) {
          return;
        }
        solve = true;
        needs_replan = false;
        attempted_generation = g;
        attempted_on = meta;
        next_solve = Clock::now() + std::chrono::milliseconds(options.retry_interval_ms);
        fsm.onEvent({EventType::SolveStarted, meta, request->request_id, request->goal_version});
        output.state = PlanningState::Planning;
        output.validity = TrajectoryValidity::PendingValidation;
        output.reason = "planning on one immutable snapshot";
        ++output.solve_count;
      }
    }
    const auto meta = snapshot->metadata();
    WorkBudget budget{Clock::now() + std::chrono::milliseconds(options.budget_ms), token.get()};
    if (solve) {
      auto result = PlannerCore{}.plan(snapshot, *request, config, budget);
      if (budget.status() != WorkStatus::Ready) {
        result.status =
            budget.status() == WorkStatus::Cancelled ? PlanStatus::Cancelled : PlanStatus::Timeout;
        result.reason = "budget exhausted before candidate commit";
        result.trajectory.reset();
      }
      snapshot.reset();  // 必须先释放S_n，下一步才能获取最新S_m；结果无地图租约。
      {
        std::lock_guard<std::mutex> lock(mutex);
        if (!Current(g, meta) || token->load()) {
          ++output.discarded_count;
          return;
        }
        if (result.status != PlanStatus::Success || !result.trajectory) {
          fsm.onEvent({EventType::SolveFailed, meta, request->request_id, request->goal_version});
          output.state = PlanningState::Failed;
          output.validity = TrajectoryValidity::Invalid;
          output.reason = std::string(toString(result.status)) + ": " + result.reason;
        } else {
          auto value = std::make_shared<RuntimeCandidate>();
          value->candidate_id = ++next_candidate;
          value->frozen_state_id = state_id;
          value->request = *request;
          value->odometry_start = from_odometry;
          value->reference_yaw_rad = yaw_rad;
          value->plan = std::move(result);
          // 分配/复制后仍须检查；候选不能越过整轮截止时间提交。
          if (budget.status() != WorkStatus::Ready) {
            fsm.onEvent({EventType::SolveFailed, meta, request->request_id, request->goal_version});
            output.state = PlanningState::Failed;
            output.validity = TrajectoryValidity::Invalid;
            output.reason = "Timeout: budget exhausted before candidate commit";
            return;
          }
          next_validation = {};
          output.candidate = value;
          output.validity = TrajectoryValidity::PendingValidation;
          output.reason = "candidate needs latest-map validation";
          fsm.onEvent(
              {EventType::SolveSucceeded, meta, request->request_id, request->goal_version});
          output.state = PlanningState::Validating;
        }
      }
      Emit("SolveFinished");
      return;
    }
    const auto validation_started = Clock::now();
    ValidationReport validation;
    try {
      PlanningMapView view(snapshot, CurveRoi(*snapshot, *candidate->plan.trajectory, config),
                           config.half_extent, budget, config.max_roi_voxels);
      validation = TrajectoryValidator{}.validate(view, *candidate->plan.trajectory, *request,
                                                  config, budget);
    } catch (const std::exception& e) {
      validation.status =
          budget.status() == WorkStatus::Ready
              ? ValidationStatus::Unverified
              : (budget.status() == WorkStatus::Cancelled ? ValidationStatus::Cancelled
                                                          : ValidationStatus::Timeout);
      validation.reason = e.what();
    }
    snapshot.reset();
    // IO与显示都只拿数值结果。提交时再看最新发布，不能把S_m永远当成“当前”。
    auto latest = reader.acquire();
    const bool same = latest && SameVersion(latest->metadata(), meta);
    latest.reset();
    // 大对象复制在状态锁外，复制时间仍计入本次复核预算。
    auto value = std::make_shared<RuntimeCandidate>(*candidate);
    value->validated_on = meta;
    value->latest_validation = validation;
    bool accepted = false;
    {
      std::lock_guard<std::mutex> lock(mutex);
      if (!Current(g, meta) || token->load()) {
        ++output.discarded_count;
        return;
      }
      ++output.revalidation_count;
      output.last_validation_ms =
          std::chrono::duration<double, std::milli>(Clock::now() - validation_started).count();
      // 最后一次算法检查之后仍可能被调度挂起；发布Ready前再检查一次。
      if (budget.status() != WorkStatus::Ready) {
        validation.status = budget.status() == WorkStatus::Cancelled ? ValidationStatus::Cancelled
                                                                     : ValidationStatus::Timeout;
        validation.reason = "budget exhausted before Ready commit";
      }
      if (validation.status == ValidationStatus::Valid) {
        next_validation = {};
        output.candidate = value;
        output.validity = same ? TrajectoryValidity::Ready : TrajectoryValidity::PendingValidation;
        output.reason = "map advanced during validation";
        if (same) {
          output.reason = value->odometry_start
                              ? "curve verified on latest map; odometry preview only"
                              : "curve verified on latest map; static preview only";
        }
        fsm.onEvent(
            {EventType::ValidationPassed, meta, request->request_id, request->goal_version});
        output.state = same ? PlanningState::Ready : PlanningState::Validating;
        accepted = same && saved_candidate != value->candidate_id;
        if (accepted) {
          saved_candidate = value->candidate_id;
        }
      } else if (validation.status == ValidationStatus::Timeout ||
                 validation.status == ValidationStatus::Cancelled ||
                 validation.status == ValidationStatus::Unverified) {
        next_validation = Clock::now() + std::chrono::milliseconds(options.retry_interval_ms);
        output.validity = TrajectoryValidity::PendingValidation;
        output.reason =
            std::string(toString(validation.status)) + ": latest-map validation incomplete";
      } else {
        fsm.onEvent(
            {EventType::ValidationFailed, meta, request->request_id, request->goal_version});
        output.candidate.reset();
        output.validity = TrajectoryValidity::Invalid;
        output.state = PlanningState::ReplanPending;
        output.reason = std::string(toString(validation.status)) + ": replan required";
        needs_replan = true;  // 保留attempted_generation，所有求解仍服从同一限流。
      }
    }
    Emit(accepted ? "Accepted" : "Revalidated");
  }

  // 执行 worker 循环并合并重复状态日志，捕获异常后撤销任务。
  void Run() {
    ego::nameThread("plan-static");
    try {
      std::string last_reason;
      while (!finish) {
        Step();
        auto v = View();
        if (v.reason != last_reason) {
          last_reason = v.reason;
          Emit("Status");
        }
        std::unique_lock<std::mutex> lock(mutex);
        wake.wait_for(lock, std::chrono::milliseconds(20));
      }
    } catch (const std::exception& e) {
      std::lock_guard<std::mutex> lock(mutex);
      fatal_error = e.what();
      Revoke(std::string("runtime failure: ") + fatal_error);
      output.state = PlanningState::Failed;
      finish = true;
    }
  }

  // 先标记结束并取消计算，再唤醒和等待 worker，保证回调结束后才能销毁资源。
  void Stop() {
    {
      std::lock_guard<std::mutex> lock(mutex);
      finish = true;
      cancellation->store(true);
    }
    wake.notify_all();
    if (worker.joinable()) {
      worker.join();
    }
  }
};

PlanningRuntime::PlanningRuntime(occ::MapReader r, PlanningConfig c, RuntimeOptions o,
                                 EventSink sink, std::optional<MissionStart> mission)
    : impl_(std::make_unique<Impl>(std::move(r), std::move(c), o, std::move(sink),
                                   std::move(mission))) {
}

PlanningRuntime::~PlanningRuntime() {
  stop();
}

// 更新最近状态，跟踪失效或地图来源变化时同步撤销现有任务。
void PlanningRuntime::updateState(const RuntimeState& value) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->finish) {
    return;
  }
  impl_->state = value;
  if (!value.valid || (impl_->task && value.source != impl_->task_map.source)) {
    impl_->Revoke("tracking/source invalid; task cleared");
  }
  impl_->wake.notify_all();
}

// 提交显式静态边界请求，地图不可用时返回失败。
bool PlanningRuntime::submit(PlanningRequest request) {
  auto map = impl_->reader.acquire();
  if (!map) {
    return false;
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->SubmitLocked(std::move(request), map->metadata());
}

// 保留请求中的世界坐标目标，用最新同源里程计替换起点。
bool PlanningRuntime::submitFromOdometry(PlanningRequest request) {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  auto map = impl_->reader.acquire();
  if (!map) {
    impl_->output.reason = "trigger rejected: no current map for odometry start";
    return false;
  }
  return impl_->SubmitLocked(std::move(request), map->metadata(), true);
}

// 把相机前方目标变换到世界系，再以最新里程计作为起点。
bool PlanningRuntime::triggerFromOdometry(double goal) {
  if (!std::isfinite(goal) || goal <= 0 || goal > 4.5) {
    return false;
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  auto map = impl_->reader.acquire();
  if (!map) {
    impl_->output.reason = "trigger rejected: no current map for odometry start";
    return false;
  }
  PlanningRequest request;
  request.goal.position = impl_->state.T_world_camera * Vec3(0, 0, goal);
  return impl_->SubmitLocked(request, map->metadata(), true);
}

// 创建相机光轴前方的零导数几何探针，两端都变换到世界坐标。
bool PlanningRuntime::triggerProbe(double start, double end) {
  if (!std::isfinite(start) || !std::isfinite(end) || start <= 0 || end <= start || end > 4.5) {
    return false;
  }
  auto map = impl_->reader.acquire();
  if (!map) {
    return false;
  }
  std::lock_guard<std::mutex> lock(impl_->mutex);
  PlanningRequest request;
  request.start.position = impl_->state.T_world_camera * Vec3(0, 0, start);
  request.goal.position = impl_->state.T_world_camera * Vec3(0, 0, end);
  return impl_->SubmitLocked(request, map->metadata());
}

// 取消待启动任务与当前任务；恢复输入后也不会自动重复提交该任务。
void PlanningRuntime::clear() {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  if (impl_->finish) {
    return;
  }
  impl_->mission.reset();
  impl_->Revoke("task cleared by user");
  impl_->wake.notify_all();
}

RuntimeView PlanningRuntime::view() const {
  return impl_->View();
}

std::string PlanningRuntime::error() const {
  std::lock_guard<std::mutex> lock(impl_->mutex);
  return impl_->fatal_error;
}

void PlanningRuntime::stop() {
  if (impl_) {
    impl_->Stop();
  }
}
}  // namespace ego_planner
