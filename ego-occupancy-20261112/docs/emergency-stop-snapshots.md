# 紧急停止地图诊断

动态规划在统一 StopLocked 出口进入 EMERGENCY_STOP 时，保存本次停止可取得的最后一张地图及上下文。碰撞、地图超龄/失效、里程计异常、LocalTrajectoryExhausted、VerifiedSuffixExhausted 等停止原因都覆盖，无需修改 YAML。

输出位置：

```
/home/lckfb/orb-slam3/data/<本轮目录>/planning/emergency-stop/
```

文件内容：

- map.egovox：停止入口冻结的最后历史地图，包含原始体素状态和膨胀层。地图超龄或失效也尝试保存。
- diagnostics.json：停止原因、FSM 状态、候选编号、地图版本、地图年龄、snapshot_usable_at_stop、reader_status、里程计/相机位置、目标与规划起点查询、安全证书和活动轨迹时间。
- last-candidate/：最后一次已完成候选的规划报告、验证结果、约束、初始样条及可取得的轨迹。
- active-trajectory/：停止时的活动轨迹及完整参考采样，包含时间、位置、速度、加速度、姿态和 jerk。完整参考采样不等于实际已执行的数据；实际输出仍看本轮 planning/active_trajectory.csv。
- artifact-complete.json：所有诊断文件写完后才生成的完成标记。

终端打印 PLANNING_DIAGNOSTIC emergency_stop=...；StopRequested 事件中 emergency_diagnostic 指向诊断 JSON，有地图时 failure_snapshot 指向 map.egovox。

正常到达目标或 clear() 清除任务进入 WAIT_TARGET，不生成紧急停止诊断。关闭仍在运行的任务会按原有逻辑产生 RuntimeStopped/EMERGENCY_STOP，因此也会保存。

地图来自 latestForDisplay()，不会因 acquire() 拒绝超龄地图而漏存；它在停止入口冻结，日志线程不重新获取后续版本。磁盘写入在输出线程执行。

如果当前地图上下文已经 reset，或尚未发布地图，可能没有可取得的快照：仍写 diagnostics.json 和完成标记，snapshot_available=false、map=null，并且不生成 map.egovox。

保存地图的版本可能与最后候选 planned_on、验证报告或安全证书版本不同，排查时应核对各自版本。reader_status.valid 是地图上下文标志，地图仍可能因为超龄而 snapshot_usable_at_stop=false。

例如查询停止地图中的目标点：

```bash
/home/lckfb/orb-slam3/ego-occupancy-20261112/build/release/bin/ego-map-inspect \
  /home/lckfb/orb-slam3/data/<本轮目录>/planning/emergency-stop/map.egovox 1.5 0 0
```

状态编号：0=Unknown、1=Free、2=Occupied、3=Outside。工具的 blocked 默认阻挡 Unknown；动态规划允许未膨胀 Unknown，所以同时参考 diagnostics.json 中采用规划层规则的 point_free。
