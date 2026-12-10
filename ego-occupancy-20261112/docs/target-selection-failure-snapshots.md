# 局部目标筛选失败快照

动态任务的 getLocalTarget() 返回无效局部目标时，CandidateRejected 事件会保存该次求解实际使用的只读地图。即使地图随后更新，也不重新 acquire 最新地图替代。

输出在本轮 data 目录的 planning/target-selection-failure-<candidate_id>/：

- map.egovox：完整原始占据状态和膨胀层，可用 ego-map-inspect 查询。
- diagnostics.json：候选编号、失败时间、原因、地图 source/epoch/sequence/frame_index，以及 mission_goal、planning_start 的坐标、体素索引、voxel_state、inflated 和 point_free。
- artifact-complete.json：最后写出的完成标记。没有此文件时，不能认定快照已完整保存。

对应 events.jsonl 的 CandidateRejected 记录中，failure_snapshot 给出相对于 planning 目录的快照路径。终端同时打印 PLANNING_DIAGNOSTIC target_failure=...。

例如在板端查询目标点：

```bash
/home/lckfb/orb-slam3/ego-occupancy-20261112/build/release/bin/ego-map-inspect \
  /home/lckfb/orb-slam3/data/<本轮目录>/planning/target-selection-failure-<编号>/map.egovox \
  1.5 0 0
```

QUERY state：0=Unknown，1=Free，2=Occupied，3=Outside。该工具的 blocked 默认把 Unknown 也视为阻挡；动态规划允许未膨胀 Unknown，所以判断规划可通行性应同时查看 diagnostics.json 的 point_free。point_free 使用规划层相同的闭合接触规则，会检查体素边界的相邻格。

写文件在已有输出线程进行，FSM/碰撞检查共用的规划线程和独立采样线程不执行快照文件 I/O；快照租约在失败事件处理后释放，不放入持久 RuntimeView。若地图无法写出，沿用现有输出错误处理并停止任务。

这些文件是失败时的历史地图，不是后续时刻的有效飞行许可。此功能无法补回旧实验缺失的快照。
