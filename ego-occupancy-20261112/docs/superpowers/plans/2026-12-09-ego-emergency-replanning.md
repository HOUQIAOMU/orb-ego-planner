# 原版 EGO 控制流最小去 ROS 实现 Implementation Plan

> **For agentic workers:** REQUIRED SUB-SKILL: Use superpowers:executing-plans to implement this plan task-by-task. Steps use checkbox (`- [ ]`) syntax for tracking. 生产代码在板端核对、备份后逐步实施；本轮按用户授权在板端实施。

**Goal:** 用原版的直接控制流实现重规划、悬停急停和低速恢复，删除额外工程决策。

**Architecture:** 一个串行规划循环替代 ros::spin()，顺序执行 10 ms FSM 和 50 ms 碰撞检查，求解在回调中同步完成。一个独立的 10 ms 参考采样通道替代 traj_server；不可变轨迹指针用于线程间发布。现有记录通道只做旁路日志/文件 I/O。

**Tech Stack:** C++17、Eigen、steady_clock、现有建图/样条/PlannerCore、CMake/CTest。

**Spec:** `docs/superpowers/specs/2026-12-09-emergency-replanning-design.md`

## Global Constraints

- 以原版 src/planner/plan_manage/src/ego_replan_fsm.cpp 和 planner_manager.cpp 的控制流为基准。
- 删除三个余量参数、200 ms 总截止、预约切换、候选调度、安全证书决策及额外自动急停分支。
- 普通和紧急重规划采用同一成功发布路径；不新增激活模式、优先级框架或替代时间常数。
- emergency_time_s 默认 1.0 s，仅在三种初始化尝试都失败后，用检查开始时的 t-t_cur 判断。
- 急停生成悬停参考并持续输出，实测速度低于 0.1 m/s 后恢复；正常段到期按原版进入 WAIT_TARGET。
- 现有数值后端复用，WorkBudget 在本路径显式无时间截止；不删除其供其他工具使用的兼容接口。
- 日志、误差和快照只观察；仅保留两个自动用例和一次板端实拍，不另建细分测试矩阵。

## Review Focus

- 自动用例 A：重规划调用顺序及“先尝试、失败后判急停”；由任务 2 负责。
- 自动用例 B：悬停急停、低速恢复及输出不断流；由任务 3 负责。
- 一次板端实拍：观察突发障碍下的绕行/急停/恢复与诊断记录；由任务 4 负责，其余调度行为通过源码对照检查，不单独增加用例。

## Task 1: Replace ROS Callback Scheduling with One Serial Planning Loop

**Files:** `src/plan_manage/src/ego_replan_fsm.cpp`、`include/ego_planner/ego_replan_fsm.h`、`planning_runtime.h`、`apps/support/src/online_planning_session.cpp`。

**Interfaces:** 在现有 EGOReplanFSM::Impl 内使用原版对应函数名 `execFSMCallback()`、`checkCollisionCallback()`、`odometryCallback()`。保留应用的 `updateState()` 接口，改为投递最近输入。轨迹消费者读取不可变的最新轨迹；采样与文件写入不在规划状态锁中进行。

- [x] 核对板端 HEAD 和未提交改动，备份本次文件；记录所有会改变原版行为的现有分支。
- [x] 合并 FSM 和碰撞检查到一个串行定时循环，移除异步规划 Worker、紧急抢占和 pending 生效队列。重规划同步调用，输入生产端只短锁更新数据。
- [x] 删除三个参数、switch_lead_s、地图验证等待超时及其所有控制分支；删除证书截止和精确版本许可，不用新的数值门槛替代。
- [x] 规划使用最新已发布快照，不以地图年龄新增急停；无初始输入时等待。年龄和来源元数据继续记录，输入适配保证坐标系一致。
- [x] 移植原版 GEN_NEW_TRAJ/REPLAN_TRAJ/EXEC_TRAJ 的调用顺序、距离判据、段到期 WAIT_TARGET 行为；移除起步速度死区和终点误差急停。
- [x] YAML 任务仅在初始化时自动提交一次；正常清除目标标志进入 WAIT_TARGET 后不自动重复提交，急停恢复则沿用原目标。
- [x] 保持输出端独立采样；正常段结束后输出终点悬停参考，不关闭整个输出流。
- [x] 编译受影响模块并对照原版审阅 diff，确认没有遗留调度门槛；本任务不新增独立自动用例。

## Task 2: Port the Native Replanning and Collision Callback Chain

**Files:** `src/plan_manage/src/ego_replan_fsm.cpp`、`planner_manager.cpp` 及其头文件、`src/planner_common/src/seed_builder.cpp` 及其头文件、`src/plan_manage/src/planner_core.cpp` 及其头文件、配置解析相关文件、`tests/plan_manage/replan_manager_test.cpp`、`replan_safety_test.cpp`。

**Interfaces:** `planFromCurrentTraj()` 返回 bool；`callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)` 与原版含义一致。为现有后端增加最小的可选初始 Seed 输入，默认不影响其他 CLI 调用；所需三种种子构造局限于 SeedBuilder/manager，不改写优化器主体。

- [x] 编写唯一自动用例 A，复用现有测试入口控制求解结果：覆盖成功即返回、三种尝试均失败后按碰撞远近选择状态；同时断言碰撞较近时仍先求解。三种结果作为同一调用链检查，不拆成更多用例，不运行真实优化算法矩阵。
- [x] 先运行 A，确认旧预算准入或候选调度不满足原版顺序。
- [x] 移植旧轨迹当前时刻一次性 p/v/a 取样；普通重规划与安全回调共用 planFromCurrentTraj()。
- [x] 接入旧轨迹初始化、普通多项式初始化、随机中间点多项式初始化；保留 have_new_target/首次调用等原版初始化条件。不能以三次相同调用冒充三种策略。
- [x] 本路径显式使用无时间截止的 WorkBudget；保留数值后端既有有限迭代/内部重试限制及仅用于退出的取消机制。
- [x] 成功时以完成时刻更新 start_time、position/velocity/acceleration、duration 和 traj_id，并立即发布；不等待未来时刻，不用切换误差拒绝结果。
- [x] 迁移 0.01 s 采样、前 2/3 检查范围、膨胀层查询及原版入口条件；失败后直接使用检查开始时保存的 t-t_cur，不重算另一套截止时间。
- [x] 配置只增加原版对应的 emergency_time_s（默认 1.0 s）；删除生产路径无效的预约/余量/起步死区参数并更新示例，其他实验参数按实际用途保留。
- [x] 运行 A 确认通过，并对照源码确认普通和安全重规划走同一发布路径。

## Task 3: Port Hover Emergency Stop and Low-Speed Recovery

**Files:** `ego_replan_fsm.cpp`、`planner_manager.cpp`、`plan_container.h`、`apps/support/src/planning_io.cpp`、`online_planning_session.cpp`、`tests/plan_manage/replan_fsm_test.cpp`、`tests/integration/emergency_snapshot_test.cpp`。

**Interfaces:** `callEmergencyStop(const Vec3& stop_pos)` 调用管理器 `EmergencyStop(const Vec3&)` 并发布。使用原版 `flag_escape_emergency_` 行为；轨迹编号统一递增，悬停也是正常发布的轨迹。

- [x] 编写唯一自动用例 B，用一条连续状态序列检查：首次急停生成实测位置的常值悬停；实测速度高于阈值时保持，低于 0.1 m/s 后重新规划成功；采样/CSV 持续输出。既有快照在这条序列中确认一次，不另加重复急停、编号或文件格式用例。
- [x] 先运行 B，确认旧停止锁存和关闭 CSV 的行为不符合要求。
- [x] 实现原版悬停样条（degree=3、interval=1.0），不增加减速曲线或额外悬停点验收。
- [x] 恢复 GEN_NEW_TRAJ 的实测 p/v、a=0 起点及成功后重新设置急停标志；保留原目标，不要求重新提交任务。
- [x] 将参考输出与 FSM 状态分开：急停继续输出悬停，恢复继续切换；只在进程退出结束采样，不因进入急停永久关闭 ActiveTrajectoryWriter。
- [x] 将现有快照触发绑定到真实的 EMERGENCY_STOP 转入事件；第一份路径保持兼容，后续急停用编号目录避免覆盖。快照和误差记录不改变 FSM 判据。
- [x] 运行 B 确认一次完整的急停→恢复链通过；重复急停、段结束等分支只做源码对照，不追加自动用例。

## Task 4: Focused Board Verification and Handoff

**Files:** `tests/CMakeLists.txt`、相关小用例、`docs/task3-replanning.md`、`task4-safety.md`、`emergency-stop-snapshots.md`、`README.md`。

- [x] 优先复用现有测试文件实现 A/B；退役仅针对已删除证书、预约和永久停止机制的旧用例/断言，不扩展其覆盖矩阵，也不删除无关算法测试。
- [x] 编译板端正式 ego-rgbd-map，运行 A/B 和现有启动预检；不再要求额外的配置、快照、并发、边界或耗时专项用例。
- [x] 对照原版函数逐项检查：唯一碰撞急停判据、三种尝试、同步顺序、悬停发布、低速恢复；确认没有隐藏的 200 ms 默认 deadline 或新版本抢占残留。
- [ ] 用地图范围内可通行目标做一次突发障碍实拍：验证先尝试绕行；失败则悬停；速度降低后重新规划。记录真实耗时与切换时差，不把耗时指标变成新的拒绝条件。
- [ ] 交付板端 diff、二进制和验证记录，说明仍复用现有数值后端而非完整优化器逐行移植；是否 commit/push 依当轮授权。

## Acceptance Summary

验收仅为：编译成功、A/B 通过、启动预检通过和一次板端实拍记录。其余实现细节对照原版源码审阅，不增加独立用例。参考输出、定时器、输入接入和日志为基础适配；额外工程决策不再混入。生产代码仍需后续按任务实施。

## 实施记录（2026-12-09）

正式工程：`/home/lckfb/orb-slam3/ego-occupancy-20261112`。基线 HEAD `7f02496`；分支 `refactor/native-emergency-20261209`。源码、原正式二进制与验证日志备份：`/home/lckfb/orb-slam3/logs/ego/native-emergency-20261209-165420`。保留实施前用户未提交的手动启动、里程计分析等改动，本轮不 commit/push。

A/B 在旧实现上失败，核心改动后通过；最终审阅补充的同一 B 序列复现了悬停导出缺少 frame_id 和显式 C 清除期间仍发布参考的问题。修复只补输出字段和既有清除接口的撤销发布，不增加碰撞决策。额外运行已有 online_session_contract 仅验证应用适配与用户新增手动接口，未建立新算法用例矩阵。最终构建、用例、预检结果以备份目录内日志为准。实物障碍实验待用户手持完成。
