# 动态规划模块

2026-12-09 更新：运行时按原版 EGO 控制流收敛。

- `ego_replan_fsm.cpp`：INIT、WAIT_TARGET、GEN_NEW_TRAJ、REPLAN_TRAJ、EXEC_TRAJ、EMERGENCY_STOP；串行规划回调、里程计输入和独立参考采样。
- `planner_manager.cpp`：全局参考、局部目标、单轮 rebound 求解及六点悬停轨迹。
- `seed_builder.cpp`：普通多项式、随机中间点多项式、旧轨迹后缀拼接初值。
- `planner_core.cpp`：保留现有数值后端及完整候选验收，可接收外部初始化种子；本动态路径不设置墙钟求解截止。
- `timed_trajectory.cpp`：输出时间及 p/v/a/q/jerk，轨迹结束后保持终点。姿态由固定航向与 a+g 构造，是参考姿态。
- `online_planning_session.cpp`：YAML、窗口、日志与地图诊断，不增加 FSM 决策。

首次规划及急停恢复使用最近已处理里程计 p/v，a=0；普通及碰撞重规划从旧参考当前时刻取 p/v/a。新轨迹求解成功后立即发布，以发布时刻为起点，切换误差只记录。

任务配置：`config/replanning-example.yaml` 的 `goal_m` 在 `slam_local` 世界系；保留现有视距和距离阈值，`emergency_time_s` 默认 1 s。旧 `start_from_rest` 键只兼容解析，不再截断实测速度。`--hand` 仍需按 p 放行，放行前保持 INIT；任务清除或段结束后进入 WAIT_TARGET，按 p 不重开。急停由 FSM 在低速时自动恢复，无需按键。

窗口继续显示实际发布的活动曲线；输出 `planning/active_trajectory.csv` 和 `planning/events.jsonl`。具体碰撞与急停行为见 [task4-safety.md](task4-safety.md)。原 `PlanningRuntime` 仅供旧的显式预览入口，动态任务不经过它。
