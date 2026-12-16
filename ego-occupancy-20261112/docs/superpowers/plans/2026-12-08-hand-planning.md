# 手动启动规划实施计划

Goal: `bash run_ego_replanning.sh --hand` 在 ORB 初始化后等待终端 p、GUI p 或 Plan P；默认自动。
Architecture: 在 EGOReplanFSM 增加默认自动的启动门；OnlinePlanningSession 统一触发；主线程非阻塞读取终端，保留 GUI 现有入口。
Spec: 用户本轮明确请求。
Constraints: 等待时正常 SLAM/建图；触发可等待有效地图/里程计；重复触发不重置；clear/急停后不重启；自动模式不改。

- [x] 扩展现有 online options/session 行为测试：默认自动、hand 等待、触发后使用最新状态、重复触发和清除后不重启。
- [x] 运行新增测试确认缺少 hand 选项/启动门的失败；实现参数解析、FSM 启动门、会话触发接线。
- [x] 用真实伪终端验证 p 无需回车、其他键无效、无终端降级和终端属性恢复；实现终端输入和 ORB 就绪后的入口。
- [x] 板端编译、CTest、脚本预检、实际终端和 GUI 输入验证；保留当前板端其他改动。
- [x] 更新使用说明，检查完整补丁与文件一致性。

验证记录：参数测试初始拒绝 --hand；PTY 复现提前 p 和 Ctrl-C 管道问题，修复后通过。板端完整构建通过；CTest 67 项：59 通过、6 默认跳过、2 因既有 RGB-D 30ms/测试20ms 不一致失败；6 项桌面测试单独启用后全部通过。真实相机终端 p 触发通过。

真实 GUI 鼠标点击 Plan P 已确认：等待期间无求解，触发后 StartRequested、MissionSubmitted、SolveStarted 各 1 次，Ctrl-C 正常退出。GUI 自动化最初被开发板锁屏拦截；账户密码正常解锁后通过，无产品代码调整。
