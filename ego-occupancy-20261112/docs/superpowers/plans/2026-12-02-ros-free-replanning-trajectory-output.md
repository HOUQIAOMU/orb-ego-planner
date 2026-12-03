# 去 ROS 滚动重规划与轨迹输出实施计划

> **执行方式** 使用 `superpowers:executing-plans` 按任务实施。每个任务的验收都对应一个接口或可观察行为。

**目标** 在板端 `ego-rgbd-map` 中用 ORB 里程计启动去 ROS 的 EGO 式滚动规划，在现有窗口中显示规划曲线，并输出带时间的位置、速度、加速度、参考姿态和 jerk，直到到达目标或记录明确的停止原因。

**架构** 应用接收世界坐标任务，飞行状态机负责调度，求解线程调用现有 `PlannerCore`。进程内虚拟执行端按单调时钟消费已激活的轨迹，异步记录真实发生的激活与切换。继续使用地图快照、地图版本和独立验证器。

**技术栈** 现有 C++17、Eigen、ORB 里程计、占据地图和 ARM64 构建。方案依据本次讨论和现有 `planning_runtime`、`PlannerCore`、原版 `EGOReplanFSM`、`traj_server` 的接口。控制器、飞控协议和飞行联调留在后续阶段。

## 公共约定

- 目标写成当前占据地图的 `slam_local` 世界系坐标，单位米。使用 ORB 里程计模式下的前、左、上约定。地图 `source/epoch` 改变时停止当前任务，并要求重新确认任务坐标。
- `replan_distance_m: 0.5`，`no_replan_distance_m: 0.75`。两者比较旧轨迹当前时刻的期望位置到本段起点、最终目标的直线距离。碰撞触发独立。局部视距单独配置，首个验收场景要留出能满足两项距离条件的区间。
- 调度初值取 FSM 与输出采样 10 ms，安全检查每 50 ms 或地图更新时请求一次。快循环只推进状态、采样、检查截止时间和切换指针。求解与候选复核交给规划 worker。旧轨迹后缀验证使用独立的有界安全 worker，各自合并积压请求到最新快照。虚拟执行验收先用 500 ms 接续提前量，记录各阶段耗时并注入一次错过切换截止的情况。
- 已激活轨迹和待切换候选分别保存。记录 `task_id`、`trajectory_id`、`parent_trajectory_id`、`switch_at`、`planned_on` 和 `validated_on`。同一任务的运行时间从应用启动后的单调时钟基准计算。
- 参考姿态首版采用固定任务航向。可显式配置 `yaw_rad`，缺省取任务开始时 ORB 机体前向在世界水平面的方向。用 `a_ref + g e_z` 确定参考机体 `+Z`，再与航向组合构造 `q_W_B`。该四元数把机体系向量旋转到世界系。姿态是基于简化多旋翼模型的参考量。近退化的姿态构造需拒绝并给出明确原因。
- 三次样条的 jerk 来自三阶导，分段常值。内部 knot 取右侧值，单段末端取左侧值。重规划切换验收 `p/v/a` 连续。记录两侧 jerk，允许发生跳变。

## 任务 1：统一的世界坐标任务入口

**文件** `apps/support/src/options.cpp`、`apps/support/include/ego_occupancy/options.h`、`apps/rgbd_map.cpp`、`apps/support/src/online_planning_session.cpp`，新增 `config/replanning-example.yaml`。

- [x] 增加 `--mission-config`，任务文件首版支持 `frame_id`、`goal_m`、`planning_horizon_m`、两个距离阈值和可选 `yaw_rad`。拒绝非有限坐标、未知坐标系和不合法阈值。保留当前无规划参数时的纯建图入口。
- [x] 在应用层读取同一份目标配置，窗口模式和 `--no-viewer` 共用任务提交逻辑。当前地图与 ORB 里程计满足同源、新鲜、位置和速度有效后，只提交一个任务。目标换算不使用触发时相机的方向。任务启动配置可显式声明 `start_from_rest`，用于任务 3 的静止死区。
- [x] 板端集成场景先确认起点的机体外廓在同一次规划快照上通过 `PlanningMapView::pointFree()`。使用已观测的真实地图或显式标记为合成测试的地图。真实地图若仍有未知区，等待或补采有效观测，并记录当次快照的原始体素、外廓检查结果与地图时序。
- [x] 通过板端原入口的 `--check` 验收参数解析。在板端合成地图中，在线会话无需窗口及键盘即可完成等待、提交和复核。实际录制的无窗口回放验证了等图、等有效状态和起点 Unknown 的分支。

板端验收目录为 `/tmp/ego-task1-check.1QQFiM`。ARM64 的 `online_options_contract` 和 `online_session_contract` 通过。合成地图在起点被观测为自由后只提交一次并通过复核。对既有 RGB-D 录制回放 140 帧，任务因起点外廓未通过检查而保持等待，`headless-replay/planning/events.jsonl` 记录了当次起点体素 `Unknown` 和 `point_free=false`。

## 任务 2：轨迹采样和输出契约

**文件** 新增 `src/plan_manage/include/ego_planner/timed_trajectory.h`、`src/plan_manage/src/timed_trajectory.cpp`，更新该目录的 `CMakeLists.txt`。应用写盘代码放在 `apps/support/src/planning_io.cpp` 和 `online_planning_session.cpp`。

- [x] `TimedTrajectory` 持有位置样条、三条导数样条、启动时间和轨迹标识。提供 `sample(double t_rel_s) const` 返回时间、`p/v/a/jerk` 和参考四元数。输出层显式检查时间区间，避免底层求值的自动夹取掩盖调用错误。
- [x] `ActiveTrajectoryWriter` 提供激活、切换、采样与停止写入接口，列为 `task_id,trajectory_id,t_run_s,t_rel_s,px_m,py_m,pz_m,vx_mps,vy_mps,vz_mps,ax_mps2,ay_mps2,az_mps2,qx,qy,qz,qw,jx_mps3,jy_mps3,jz_mps3`。元数据写明坐标系、时钟、四元数顺序、参考航向和 jerk 节点约定。保留控制点及 knots 导出。任务 3 的调度器负责实际调用活动写入接口。
- [x] 写入器的停止事件记录原轨迹 ID、`t_stop` 和原因。停止后拒绝采样，活动 CSV 最后一条样本严格早于停止时刻。任务 3/4 将 `EMERGENCY_STOP` 路径接入该契约。
- [x] 一个轻量接口测试核对已知三次样条的第三阶导、内部节点左右、末端取值、四元数归一化、`+Z` 方向、静止航向和退化姿态拒绝。覆盖输出时间顺序、切换事件及停止后写入拒绝。

现有在线候选保存路径已接入 `sampled-trajectory.csv`，按 10 ms 与精确末端采样完整 `p/v/a/q/jerk`。候选采样的 `t_run_s` 采用名义零时间原点，`trajectory-output.json` 标明预览语义。任务配置的 `yaw_rad` 或首次起点 ORB 机体航向在提交时冻结，并随候选保存。活动时间线由任务 3 的激活与切换驱动。

验收结果为本地 9 项相关测试通过。板端 `/tmp/ego-task1-check.1QQFiM` 中的 ARM64 应用构建完成，`planning_timed_trajectory` 和 `online_session_contract` 通过，包含候选采样导出及配置航向的传递检查。

## 任务 3：原版状态机、局部目标与接续

**文件** `src/plan_manage/include/ego_planner/planning_fsm.h`、`src/plan_manage/src/planning_fsm.cpp`、`src/plan_manage/include/ego_planner/planning_runtime.h`、`src/plan_manage/src/planning_runtime.cpp`。

- [x] 在线状态采用 `INIT / WAIT_TARGET / GEN_NEW_TRAJ / EXEC_TRAJ / REPLAN_TRAJ / EMERGENCY_STOP`。候选验收状态独立保存。首次求解读取 `OdometryState` 的有效实测 `p/v`，起始加速度置零。仅在任务声明 `start_from_rest` 的首段、且 `‖v_odom‖ < 0.05 m/s` 时将起始速度置零，同时记录实测值和采用值。滑行起步、重规划接续和旧轨迹取样保留原速度。
- [x] 动态请求绕开 `SubmitLocked()` 的静态零导数分支。首段和接续统一调用现有 `validateRequest()` 检查有限性及起终点 `‖v‖`、`‖a‖`。越界的接续状态使该候选失效，避免通过截断起点导数破坏连续性。保留的静态探针只在显式静态入口应用其限制。
- [x] 沿全局参考按规划视距选取局部目标。远端使用参考轨迹在选取时刻的切向速度，以配置的名义巡航速度和最大速度为上限。临近终点沿用原版减速区思路，在本段选到最终点或者进入终端制动区时使用零目标速度。首版所有局部请求显式设 `goal.acceleration = 0`。速度、加速度限幅与局部可通行性预检用于筛选，完整样条仍须通过动力学、端点与碰撞验收。
- [x] 局部目标预检与求解共用同一地图快照、机体外廓和 `PlanningMapView` 的可通行判据。若截取点占据、Unknown 或落在视图外，沿参考线以体素分辨率为步长、在本轮视距内向后选首个满足 `pointFree()` 的前进点，至少保留一个体素的参考进度。以该点对应的参考时刻重新取切向速度。若有明显的入段受阻或首次求解返回动力学或终端支撑碰撞失败，预算内允许一次更低目标速度的重试，直接用原起点边界和实际选中终点再验收。缺少合格局部目标时记录 `NoFreeLocalTarget`，按现有轨迹已验证区间决定是否等待地图更新或停止。邻域横向投影留给板端数据证明需要时再设计。最终目标保持原坐标，只有实际到达才报告完成。
- [x] 进度触发后选择 `switch_at`，用旧轨迹在该时刻的 `p/v/a` 构建本轮请求。规划 worker 执行局部目标选择、求解、候选复核，并通过短锁交付不可变结果。快循环核对任务、旧轨迹 ID、地图版本、旧轨迹已验证区间是否覆盖切换、以及约定时间是否仍可用，然后激活。参考姿态沿用任务航向。活动轨迹不随候选失败而被清除。
- [x] 虚拟执行端只消费已激活轨迹。到切换时刻，新段从 `t_rel_s=0` 开始，`t_run_s` 跨轨迹保持单调。导出包含切换时刻的样本。同一时刻使用新段样本，另在事件记录中报告旧段在该时刻的 `p/v/a` 和两侧 jerk。
- [x] 只有到最终目标才报告 `ReachedGoal`。局部段即将耗尽时，安排下一段或给出停止原因。原曲线剩余部分的热启动按板端求解成功率与耗时再安排。
- [x] 在板端集成场景验收同一任务在地图不变时至少激活两段。每次切换的 `p/v/a` 误差分别在现有 `boundary_tolerance` 内。迟到候选只产生拒绝事件，不能出现在活动轨迹 CSV 中。
- [x] 复用 `apps/support/src/online_planning_session.cpp` 的 `layer()` 及 `src/visualization/include/ego_occupancy/planning_layer.h`，在现有地图窗口绘制当前生效的轨迹，标出起点和目标。若展示待切换候选，使用可辨认的样式并标明为候选。窗口上的生效曲线随 `TrajectorySwitched` 切换，状态栏显示当前状态和轨迹 ID。

任务 3 已在板端正式工程完成。根据本轮结构要求，执行状态与调度迁入原版职责同名的 `ego_replan_fsm.h/.cpp`，全局参考和局部目标迁入 `planner_manager.h/.cpp`，数值容器在 `plan_container.h`。`PlanningRuntime` 仅保留显式探针/预览兼容路径。参见 `docs/task3-replanning.md`。

板端 ARM64 正式构建通过，任务 3 的 6 项相关验收通过。覆盖同任务多段接续、650 ms 迟到候选期间持续采样、终点不重复规划、并发新鲜里程计、20 列活动 CSV、末端浮点时刻及全 span 姿态退化检查。完整 51 项测试中，43 项通过、6 项因无显示环境跳过；`host_pair_gate_contract` 和 `app_preflight_contract` 因已有 RGB-D 配对阈值 30 ms 与旧测试 20 ms 断言不一致失败，此参数未在本任务修改。

任务 3 的地图证书采用独立 worker 做整曲线保守复核，尚未实现任务 4 的精确后缀安全重规划。窗口显示和活动 CSV 已接入正式应用；真实 ORB 有窗口动态联调留在任务 4。

## 任务 4：安全分支与一次板端集成验收

**文件** `src/plan_manage/src/planning_runtime.cpp`、`src/plan_manage/include/ego_planner/trajectory_validator.h`、`src/plan_manage/src/trajectory_validator.cpp`，以及 `tests/plan_manage/runtime_policy_test.cpp` 或同类现有运行入口测试。

- [x] 对新候选继续做完整验收。为 `TrajectoryValidator` 增加 `validateCollisionSuffix(view, spline, begin_s, config, budget)`，只处理几何碰撞。从 `begin_s` 所在的有效 span 开始，用真实节点时间算 `u=(begin_s-t_i)/(t_{i+1}-t_i)`。在 `0<u<1` 时用 de Casteljau 取右子段，通过原来的包围盒与递归二分检查，并把结果时间映射回原轨迹。正落在内部节点时从后一 span 开始，后续 span 直接复用。处于终点时检查终点，超出时域返回显式状态。返回最早碰撞或未证明区间及此前连续已验证到的时间。
- [x] 把后缀验证放入独立安全 worker，快循环以 50 ms 及地图更新为触发提交带轨迹 ID、地图版本、采样时刻的请求。安全报告超时或无法认证时只允许使用已有且仍适用的已验证区间。过期结果和不匹配的轨迹不得延长有效区间，特别是不得覆盖地图失效或换源事件。新障碍触发重规划独立于距离阈值。地图超龄、源变化、定位失效或已验证时间不足时，进入 `EMERGENCY_STOP` 并按任务 2 的输出契约结束。
- [x] 记录 `SolveStarted`、候选通过或拒绝、`TrajectoryActivated`、`TrajectorySwitched`、`ReachedGoal`、`StopRequested`。`StartBlocked` 记录当次地图版本、状态和地图年龄、起点原始体素状态及外廓查询结果。轨迹文件和日志由写出侧消费，避免占用切换路径。
- [x] 在同一个板端场景执行主动接续、前方新增占据、迟到候选和地图失效。检查预期状态转换、无效候选从未激活、停止后样本终止、所有输出字段有限。再用板端现有 ORB 数据与同一目标配置做一次有窗口的检查，验证首段使用 ORB 的状态 ID 和速度、曲线与地图叠合、切换前后显示的轨迹 ID 与日志一致。用现有 CMake/CTest 运行受影响的接口和运行时测试。
- [x] 在现有 validator 测试加一对同 span 的边界用例。障碍只在裁剪点之前时，后缀通过。只在裁剪点之后时，后缀被拒绝并给出原轨迹时间。板端集成场景增加一次受阻目标回退、一次含非零末速的接续，以及一次人为延迟求解。查看输出和安全检查事件在延迟期间继续推进，停止事件没有后继轨迹样本。

**板端交付物** 一个可通过 `EGO_OCCUPANCY_BINARY` 指向的 ARM64 构建。一份窗口和无窗口共用的任务 YAML。现有地图窗口中的活动轨迹显示。一组 `active_trajectory.csv`、轨迹样条文件和 `events.jsonl`，可据时间戳复原两段以上的切换，并有停止或到达事件作为结束条件。

## 后续策略更新：2026-12-03

用户决定与原 EGO 的障碍膨胀层查询对齐，替换上述历史计划中的 Unknown 阻挡策略。当前所有规划查询采用 `raw Occupied || inflated`；未膨胀 Unknown 可规划通过，地图原始三态不改变。`inflation_m` 是避障间距来源，取消视图按 `half_extent` 的重复膨胀。具体范围和验收见 `2026-12-03-inflated-query.md` 及 `docs/task3-replanning.md`。

## 任务 4 验收：2026-12-03

已在板端正式工程实施。精确后缀裁剪、版本绑定连续安全证书、突发障碍优先重规划、按安全窗口缩短预算和旧样条 switch_at 边界、失效/迟到停止已完成。新候选仍完整验收。独立审阅发现的窄窗口“先停止后切换”问题已通过 RED→GREEN 回归修复。

正式 ARM64 全目标构建通过；实际桌面环境完整61项测试中59项通过、无跳过，剩余两项为已有RGB-D20/30ms断言冲突。正式 ORB 窗口回放完成5段/4次切换，598条活动样本、139次安全检查，最终ReachedGoal，最大切换边界误差约1.1e-15。安全注入使用真实地图/验证器与确定样条，真实求解器由已有滚动契约及 ORB 正式入口验收，避免庞大离线算法测试。细节见 `docs/task4-safety.md` 与 `task4-progress.md`。
