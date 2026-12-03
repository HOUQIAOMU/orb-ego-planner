# EGO 障碍膨胀层查询实施计划

目标：板端正式规划统一使用既有障碍膨胀层；地图内未膨胀的 Unknown 可规划通过。
依据：用户已确认直接采用此策略，并要求在板端实施。无需再次确认。

约定：PlanningMapView 的阻挡值来自 raw Occupied 或 query.inflated；保留 raw Occupied 兜底以兼容未置膨胀标记的旧离线快照。地图/ROI 外仍阻挡，闭合体素接触和 A* 禁止穿角保持。视图不再按 half_extent 重复膨胀。地图 inflation_m 是实际碰撞间距唯一来源；half_extent 仅用于 ROI、人工开口等几何元数据。正式应用预检要求 inflation_m 各轴不小于 half_extent。离线快照不含膨胀尺寸元数据，调用者须提供已按所需尺寸膨胀的快照；本任务不扩展文件格式。

- [x] 修改针对性契约并在板端观察失败：Unknown 放行、已有膨胀层生效、不重复膨胀、起终点状态及最终验证一致。
- [x] 修改统一视图、起终点诊断、局部目标诊断和正式入口膨胀尺寸预检。
- [x] 更新依赖旧 Unknown 策略的测试，维持已知障碍/已有膨胀/越界拒绝以及闭合接触检查。
- [x] 正式 ARM64 构建、受影响契约及全套 CTest；验证旧轨迹多段接续。
- [x] 文档、配置注释、板端备份与本机审阅副本同步。

基线：板端任务3代码，备份 logs/ego/inflated-query.j70wxE。保留已有 RGB-D 30ms 参数及此前任务3修改。全套测试已有 host_pair_gate_contract / app_preflight_contract 两项20ms断言与30ms参数不一致；不在本任务改动它们。

进度：首轮三个契约在旧实现上均失败（Unknown 视图、Unknown 规划、Unknown 最终验收）；正式入口膨胀尺寸校验也已观察到预期失败。实现已写入板端，正在正式构建。

审阅：fresh read-only reviewer 发现平移原点时 pointFree 的单 nextafter 容差不足，会使起点/目标/A* 与最终包围盒验证不一致。添加面/棱/角用例后统一采用验证器已有的尺度相关容差。同轮检查补齐公开 EgoGridMapAdapter 的默认 UnknownPolicy::Allow；通用 MapSnapshot::isBlocked 的可选保守 API 保持原契约。

边界与适配器 RED：`planning_map_view` 在平移原点接触用例失败，`voxel_contract` 在 EGO 适配器默认 Unknown 放行用例失败，均已确认。修正后正在重新构建。首轮全套 52 项只有原有两项配对阈值测试失败，6 项无显示环境跳过，其余44项通过。

最终验证：正式 ARM64 全目标构建成功。全套52项：44项通过、6项无显示环境跳过、2项原有RGB-D 20/30ms阈值断言失败。`voxel_contract`、`planning_map_view` 的新增边界与默认策略用例均 RED→GREEN；Unknown起终点求解、膨胀区拒绝、A*通路/穿角、整曲线验证、局部目标回退、在线Unknown起点启动、动态多段接续和膨胀尺寸预检均通过。

真实板端回放：正式 ego-rgbd-map 使用现有 RGB-D 数据处理80帧、退出码0；首次 ORB 起点原始体素 Unknown，point_free=true，成功激活轨迹并输出466条有限且时间严格递增的活动样本，最终虚拟执行 ReachedGoal。两条候选被接受，实际激活1条，未在此短场景发生切换；多段接续由现有 planning_replan_fsm 契约验收通过。停止事件之后无采样。完整诊断、起点来源/版本与二进制 SHA256 保存在板端 logs/ego/inflated-query.j70wxE/verification.json。

Review: fresh read-only review completed; one important boundary roundoff inconsistency fixed and RED→GREEN verified. No remaining reviewer findings. Source and previous binary backup retained on board.
