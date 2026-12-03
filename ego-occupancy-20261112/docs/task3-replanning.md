# 任务 3：去 ROS 的 EGO 滚动重规划

实现位置是开发板正式工程 `/home/lckfb/orb-slam3/ego-occupancy-20261112`。控制器接入不属于本阶段；`active_trajectory.csv` 是虚拟执行端实际按时消费的参考量。

## 文件职责与原版对应

| 本工程文件 | 对应原版职责 |
| --- | --- |
| `src/plan_manage/include/ego_planner/plan_container.h` | 全局参考、局部目标和单次求解结果等数值容器 |
| `src/plan_manage/src/planner_manager.cpp` | `planGlobalTraj()`、`getLocalTarget()`、`reboundReplan()` |
| `src/plan_manage/src/ego_replan_fsm.cpp` | `INIT / WAIT_TARGET / GEN_NEW_TRAJ / REPLAN_TRAJ / EXEC_TRAJ / EMERGENCY_STOP`，取起点、调度、激活和切换 |
| `src/plan_manage/src/planner_core.cpp` | 已去 ROS 的 seed、rebound 优化、重定时及完整验收；原有数值核心继续复用 |
| `apps/support/src/online_planning_session.cpp` | ORB 状态输入、候选产物、活动时间线及窗口图层 |

`--mission-config` 直接进入 `EGOReplanFSM`；视距、两个距离阈值和 `start_from_rest` 均实际生效。没有 mission 的显式静态/里程计探针仍使用 `PlanningRuntime`，不会被当作自主执行链路。

## 运行流程

1. 在 `INIT` 等待同源、新鲜且有效的地图和 ORB 状态，进入 `WAIT_TARGET`。后台用同一快照检查起点障碍膨胀层；占据、膨胀区或视图外记录 `StartBlocked`，未膨胀的 Unknown 可启动。
2. 起点自由后只提交一次任务，进入 `GEN_NEW_TRAJ`。首段采用 ORB 实测位置、速度和零加速度；只有明确声明 `start_from_rest: true` 且速度小于 0.05 m/s 时，才将首段速度置零。日志同时记录测量值及是否启用死区。
3. `planGlobalTraj()` 构建世界系五次参考。`getLocalTarget()` 从单调参考进度寻找视距目标，远端保留切向速度并受名义/最大速度限制；进入终端制动区时用零末速，所有末端加速度均为零。
4. 目标占据、处于膨胀区或超出视图时，沿参考线回退到可通行前进点，重新获取该时刻的切向速度。终点支持控制点明显受阻时降低末速；完整求解若因动力学/边界支持碰撞失败，同一预算内至多重试一次零末速。最终世界坐标目标始终不变。
5. 候选通过完整最新地图验证和全时域姿态退化检查后进入待切换槽。只有到约定时刻才激活，窗口也在这一时刻切换曲线。
6. `EXEC_TRAJ` 按当前轨迹时间取得期望位置，再比较到本段起点、最终目标的距离。满足主动重规划条件时进入 `REPLAN_TRAJ`，选择未来 500 ms 的 `switch_at`，从旧段在这个时刻直接取得 `p/v/a` 作为新段起点。
7. 重规划和复核在后台进行，活动轨迹持续消费。切换检查父轨迹、地图证书、时域和 C2 误差；迟到求解不得重打时间戳后激活。10 ms 调度允许最多 30 ms 的到点调度抖动，超过则拒绝该次切换。精确切换时刻写新段的 `t_rel_s=0`，事件另记旧段状态及两侧 jerk。
8. 非终端局部段将耗尽时请求续段；终端段进入最终目标后才报告 `ReachedGoal`。输入失效、证书超时、活动曲线不再通过验证或无可用续段时，进入 `EMERGENCY_STOP` 并终止输出，不伪造悬停轨迹。

## 去 ROS 调度

- ROS odometry subscriber → `updateState()`，沿用现有 ORB `OdometryState`。
- ROS 10 ms FSM/轨迹发布 timer → 快线程：只推进状态、采样、查时间和交换共享指针。
- 同步求解 callback → 专用规划 worker，预算默认 200 ms；不会阻塞采样。
- ROS 50 ms safety timer → 独立安全 worker。任务 3 暂用整曲线保守复核；地图变更后暂停未认证版本的样本与切换，500 ms 内不能获得当前版本证书则停止。
- ROS trajectory publisher/日志 → 有界队列与独立输出线程，样本和切换事件按序写出，最多积压 4096 条；积压超限明确停止。

任务 4 尚需把整曲线复核替换为 de Casteljau 裁剪后缀，并接入基于碰撞时间的主动安全重规划。当前整曲线方案可能因已经经过的前缀障碍而保守停止，不能据此宣称已完成实飞避障。

## 输出与审阅

- `planning/events.jsonl`：原版执行状态、求解、候选接受/拒绝、激活/切换、到达和停止；包含父轨迹、`switch_at`、地图版本、起始测量速度、局部目标、切换 C2 误差及两侧 jerk。
- `planning/active_trajectory.csv`：活动段实际消费的 20 列时间、位置、速度、加速度、参考姿态和 jerk。整个任务的 `t_run_s` 严格递增，内部轨迹 ID 随激活变化。
- `planning/trajectory-events.jsonl`：活动写入器的激活、切换、停止记录。
- `planning/request-1-candidate-N/`：完整样条、控制点、knots、规划报告与候选预览。候选文件不代表已激活，活动时间线才反映最终采用情况。
- 当前窗口只绘制活动曲线，状态栏显示执行状态和活动轨迹 ID；求解中的候选不会提前替换曲线。

`clock_origin_steady_ns` 与事件 `steady_ns` 可核对时间原点；原点为规划会话创建时刻，采用主机 `steady_clock`。参考姿态保持任务航向，`q_W_B` 将机体 FLU 向量旋转到世界，不是 ORB 的实测姿态。

## 有效验证范围

新增测试仅覆盖直接影响集成的契约：真实局部求解与回退、同任务多段 C2 接续、650 ms 迟到求解期间持续采样、最终段不被反复续长、并发新鲜里程计、精确末端时间和段内姿态退化。沿用已有模块测试与正式 ARM64 构建，不增加大型离线算法评测。

## 2026-12-03：统一障碍膨胀查询

规划所有阶段统一使用 `raw Occupied || inflated`，未膨胀的 Unknown 可通行。`pointFree` 是保留兼容的 API 名称，含义为“规划可通行”，不是“原始体素已观测为 Free”。地图与显示保留原始三态，不把 Unknown 改写成 Free。

实际碰撞间距由 map-config 的 `inflation_m` 唯一提供；`half_extent` 用于 ROI、人工开口等几何约定，不再重复生成规划膨胀层。正式 `--check` 验证各轴 `inflation_m >= half_extent`。离线快照已有膨胀标记，但格式不保存膨胀尺寸，使用者需确保生成时的尺寸满足需求；离线工具不会追加膨胀。

起点、局部目标、A*、碰撞约束、最终验收及活动轨迹复核共享此策略。保留地图/ROI 外阻挡、体素边界闭合接触和禁止对角穿角。`GoalBlocked / NoTraversableLocalTarget` 表示当前没有合格可通行目标。

`EgoGridMapAdapter` 默认同样允许未膨胀 Unknown；显式传入 `UnknownPolicy::Block` 仍可用于其他保守查询。通用原始地图查询的三态和默认策略保持原契约。点查询与整曲线包围盒查询采用一致的尺度相关浮点余量，平移地图原点不会漏掉膨胀体素的闭合接触。
