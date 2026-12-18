# EGO 占据建图与无 ROS 规划

2026-12-09 动态规划更新：按原版 EGO 顺序先尝试碰撞重规划，失败后按 `emergency_time_s`（默认 1 s）选择急停或继续重规划。急停发布实测位置的六点悬停参考，实测速度低于 0.1 m/s 后重新规划；CSV 持续输出。取消旧的切换提前量、求解余量、安全证书和地图年龄急停。`--hand` 放行前显示 INIT，窗口曲线显示保持可用。详见 [碰撞与急停说明](docs/task4-safety.md)。

## 重新编译项目（板端）

修改代码或 CMake 配置后，在开发板终端执行。以下命令沿用现有构建选项，并增量编译整个工程：

```bash
cd /home/lckfb/orb-slam3/ego-occupancy-20261112
cmake -S . -B build/release
cmake --build build/release -j2
```

如果只需要更新在线建图与动态规划主程序，最后一条命令可替换为：

```bash
cmake --build build/release --target ego-rgbd-map -j2
```

主程序输出到 `build/release/bin/ego-rgbd-map`。编译成功后，重新运行原启动脚本即可使用新版本。

首次构建，或修改 ORB 核心库／桥接库后，使用包含 ABI 检查和 ORB 重链接的完整构建入口：

```bash
bash /home/lckfb/orb-slam3/scripts/build_ego_occupancy.sh
```

本项目在 RK3576 上使用 Orbbec 或 D435i、ORB-SLAM3 和同进程占据地图，提供实时／回放建图、地图保存加载、离线 A* 与 B 样条规划，以及静态探针和实测里程计起点的轨迹预览。

工程位置：`/home/lckfb/orb-slam3/ego-occupancy-20261112`。父项目 `scripts/` 提供板端入口，在线建图脚本的实现保存在本工程的 `scripts/run_ego_occupancy.sh`。

## 常用命令

```bash
cd /home/lckfb/orb-slam3

# 完整正式构建：桥接库 → ABI检查 → 独立ORB重链接 → 建图与规划
bash scripts/build_ego_occupancy.sh

# 仅离线规划，不需要RealSense、OpenCV或Pangolin
bash scripts/build_ego_planner.sh

# 实时占据建图；--check只做参数及输入预检
bash scripts/run_ego_occupancy.sh --check
bash scripts/run_ego_occupancy.sh --max-seconds 120

# 在线静态规划：停稳后P生成前方短段，C清除
bash scripts/run_ego_online_static.sh --max-seconds 120

# 使用已有RGB-D记录回放；输出目录必须是新目录
bash scripts/run_ego_occupancy.sh --dataset /绝对路径/记录目录/rgbd \
  --camera /绝对路径/记录目录/camera.yaml --output /绝对路径/新的输出目录

# 离线规划与成组验收
bash scripts/run_ego_plan_snapshot.sh --help
bash scripts/run_ego_planner_validation.sh
```

`build_ego_online_static.sh` 是完整构建加 CTest 的兼容入口。完整构建和在线预览共用 `build/release/bin/ego-rgbd-map`；普通建图不传规划参数时不启用在线规划。

## 记录线程 CPU 占用率

在板端项目根目录 `/home/lckfb/orb-slam3` 运行以下任意一条命令。每次启动独立记录，程序退出后自动停止采样。

```bash
# ORB 定位、建图和动态规划
bash scripts/run_ego_replanning.sh --cpu-log --max-seconds 60
# ORB 定位和建图
bash scripts/run_ego_occupancy.sh --cpu-log --max-seconds 60
```

终端打印的 `CPU_LOG` 指向该次 `RUN_DIR/cpu.csv`。每秒采样一次，每个线程一行。

- `pid`、`tid` 为进程和线程编号。`role` 按 `run.log` 的 `THREAD_NAME` 对应到实际线程入口。第三方线程可能继承同名的 `comm`，未登记时 `role` 留空。
- `orb-track` 是执行跟踪的主线程，`orb-local-map`、`orb-loop-close`、`orb-global-ba` 分别执行 ORB 局部建图、回环检测、全局 BA。全局 BA 按需启动。占据建图为 `map-fusion`。
- `cam-capture`、`cam-record`、`cam-timing` 分别负责采集、录制、相机时序日志。`map-display` 负责显示。`plan-replan`、`plan-sample`、`plan-output` 分别负责重规划、采样和输出，静态规划为 `plan-static`。
- `thread_pct` 和 `process_pct` 以单核为 100%，首次观测某个线程时缺少上次计数，线程占用留空。`system_pct` 以整机为 100%。同一采样时刻的进程和整机占用只统计一次。`last_cpu` 为最近运行的核编号。
- `monotonic_ns` 是采样区间结束时间，`interval_ms` 是区间长度。实时实验按 `summary.yml` 的起止时间筛选，可与 `mapping.csv` 的 `completed_monotonic_ns` 对齐。短于一次采样的线程可能只出现在 `run.log`。

## 动态规划启动

在板端运行 `bash /home/lckfb/orb-slam3/scripts/run_ego_replanning.sh`。
此入口默认加载 `config/odometry-front-camera.yaml`、`config/planning.yaml` 和
`config/replanning-example.yaml`，地图和里程计就绪后自动提交动态规划任务。
目标点、局部视距和重规划距离在 `config/replanning-example.yaml` 中调整。

需要在无人机悬停结束后再开始时，在 `ego-occupancy-20261112/scripts` 下运行：

```bash
bash run_ego_replanning.sh --hand
```

等待 ORB 配置和词典加载完成、终端出现 `PLANNING_WAIT_START` 后，按终端的 `p`（无需回车），
或在地图窗口按 `p` / 点击现有的 **Plan P** 按钮。等待期间相机、SLAM、里程计与建图照常运行；
首次规划使用触发后有效的当前状态。如果地图或里程计尚未就绪，触发会保留至输入有效。
任务启动后仍自动重规划，重复按键不会重置任务；任务清除或段结束后不会被按键重新启动；急停由 FSM 在实测速度低于 0.1 m/s 后自动恢复。
终端按键要求在交互式终端前台运行（SSH 使用 `ssh -t`）；`--no-viewer --hand` 也可用终端触发。
不加 `--hand` 时保留原来的默认自动启动。原有 `--max-seconds` 从程序进入建图阶段计时，等待时间也包含在内；
需要长时间等待悬停时可添加 `--max-seconds 0` 取消时限。

```bash
# 手持实验：8 Hz 建图、关闭图像录制、运行 60 秒；保留窗口和轨迹输出。
bash /home/lckfb/orb-slam3/scripts/run_ego_replanning.sh \
  --mapping-hz 8 --record-hz 0 --max-seconds 60

# 只做预检，不打开相机。
bash /home/lckfb/orb-slam3/scripts/run_ego_replanning.sh --check
```

额外传入 `--odometry-config`、`--planning-config` 或 `--mission-config` 可覆盖相应默认值。
其他参数沿用 `run_ego_occupancy.sh`，包括 `--no-viewer`、`--output` 和回放入口 `--dataset`。

## 无 IMU 里程计与实测起点

启动脚本默认加载 config/odometry-front-camera.yaml，普通建图和静态规划均更新并记录 odometry.csv。默认机体参考轴为前、左、上，可用 --odometry-config 指定其他安装外参。

从水平、前视姿态初始化 ORB。以下配置将规划轴设为前、左、上，里程计、地图和显示共用该坐标系。

```bash
bash scripts/run_ego_occupancy.sh \
  --planning-config ego-occupancy-20261112/config/planning.yaml \
  --plan-start odometry
```

按 `P` 从最新同源有效的机体位置和线速度生成轨迹预览。局部目标仍取相机光轴前方 `--probe-goal-m` 处。

### 世界坐标任务

把 `config/replanning-example.yaml` 的 `goal_m` 改为当前 `slam_local` 地图里的目标坐标，单位为米。从仓库根目录运行：

```bash
bash scripts/run_ego_occupancy.sh \
  --planning-config ego-occupancy-20261112/config/planning.yaml \
  --mission-config ego-occupancy-20261112/config/replanning-example.yaml
```

加 `--no-viewer` 可用同一配置在无窗口模式下运行。应用等 ORB 里程计和地图就绪、起点外廓通过检查后，只提交一次首段规划。有窗口时沿用现有曲线显示，`planning/events.jsonl` 记录 `MissionSubmitted` 及起点检查所用的地图和状态。任务文件中的视距、重规划阈值、航向和静止起步标志供后续动态调度使用。

每个通过验收的候选目录增加 `sampled-trajectory.csv`，以 10 ms 间隔及精确末端导出时间、世界系 `p/v/a`、参考姿态四元数 `qx,qy,qz,qw` 和 jerk。`trajectory-output.json` 写明字段约定，`attitude-reference.json` 保存航向与重力参数，`bspline.json` 保留精确轨迹。候选采样的 `t_run_s` 使用名义零时间原点。

参考姿态使用前左上机体系，结合固定航向和 `a + [0,0,9.81]` 构造。任务显式给出 `yaw_rad` 时采用该航向，否则冻结首次有效 ORB 机体姿态的水平航向。兼容静态探针采用零航向。三次样条 jerk 在每个 span 内为常值，内部节点取右侧，末端取左侧。

`ActiveTrajectoryWriter` 为后续调度提供 `activate()`、`write(t_run_s)` 和 `stop(t_stop_s, reason)`，按应用单调时钟原点输出 `active_trajectory.csv`，并在 `trajectory-events.jsonl` 记录激活、切换和停止。停止事件之后拒绝采样，文件中最后一条样本时间严格早于停止时刻。该接口会在滚动重规划调度任务中连接到虚拟执行端。

单独传 `--odometry-config` 可在建图或无界面回放中更新里程计并输出 `odometry.csv`。
手持配置使用相机光学原点。机体配置需填写经标定的 `T_C_B` 和实测运动包络对应的 `max_plausible_speed_mps`。
若希望四元数按前、左、上的机体轴表达，水平前视相机可使用 `config/odometry-front-camera.yaml`。
该样例将机体参考点放在相机原点，实际无人机需替换安装外参。原 `odometry-handheld.yaml` 的四元数按光学轴表达。
启用里程计配置时，三维视图以规划世界 `+Z` 为上方向。黄色视锥及其局部红绿蓝轴分别表示相机光学 `X/Y/Z`。
### ORB 定位适配器

主程序在 `apps/rgbd_map.cpp` 里装配模块。默认启动脚本使用
`config/odometry-front-camera.yaml`，手持配置为 `config/odometry-handheld.yaml`。
两者都用 `max_interpolation_gap_sec` 控制插值间隔，单位为秒。应用把该值传给
`Odometry`，换定位源时可以继续使用同一配置项。

在 `src/orb_adapter/` 中按以下顺序阅读每帧处理流程。

1. `src/orb_adapter.cpp` 的 `OrbAdapter::track()` 调用 ORB-SLAM3，通过 `pose_bridge` 读取当前帧记录。
2. `src/odometry_frame.cpp` 统一世界坐标系。`src/orb_odometry.cpp` 求机体位姿，估算线速度并检查跳变。
3. `include/orb_mapping_input.h` 将机体状态写入通用里程计，通知建图线程，并处理世界系变化。
4. 规划和显示接收通用相机位姿，规划同时接收可选的机体状态。建图独立按深度时间查询里程计。

`pose_bridge.h` 与预编译的 ORB 核心共享二进制接口。外部 ORB-SLAM3 工程和 `core/` 保留原路径。
相机采集代码集中在 `src/camera/`。帧结构见 `rgbd_frame.h`，时间戳检查见 `capture_common.h`，实时与录制队列见 `live_dispatch.h`，写盘见 `recording.h`。
相机标定和射线预计算由 `camera_model.cpp` 负责。建图端在 `src/plan_env/src/depth.cpp` 按深度值和位姿将射线投影到世界系。
实时输入由 `LiveSource` 提供，离线回放由 `ReplaySource` 解析配对清单、按需读取图像。两者都输出 `RGBDFrame`。
`apps/support/src/run_config.cpp` 预检配置，`run_output.cpp` 备份配置并汇总实验统计。
实时采集线程在校验图像和对齐时间戳后，先通过回调提交深度图，再向跟踪和录制队列分发 RGB-D 帧。
跟踪队列即使覆盖旧帧，也不影响已经入队的深度图。回放按相同顺序先提交深度图，再调用 ORB。
深度队列只持有只读的 OpenCV 图像引用、深度测量时间、采集编号和接收时刻。世界系由匹配到的里程计确定。
当 `--mapping-hz` 为正时，建图线程在匹配里程计之前，按深度图测量时间对新帧限频。
已通过限频、仍在等待里程计的帧不会重复筛选。换世界系后首帧直接放行。
`--mapping-hz` 是建图选帧频率上限，限频跳过的帧不计入错误或队列丢帧。

### 里程计与深度图匹配

- 实时采集以首个有效帧对的主机单调时钟接收时刻为基准，对两路测量时间加同一个偏移。这样保留了彩色和深度帧的时间差。回放沿用文件中的共同时间轴。外部定位源须在采集端完成时钟对齐。
- `Odometry` 保存最近 100 个机体状态。给定深度图测量时间，优先取时间完全相等的有效样本，否则在两帧有效位姿间做位置线性插值和姿态 SLERP。相邻帧间隔上限由里程计 YAML 的 `max_interpolation_gap_sec` 控制，默认 0.05 秒。缺速度不影响建图。
- `MappingWorker` 最多保留 10 帧深度图。优先取最新可匹配帧，丢弃更旧帧，保留更新的待匹配帧。匹配不到就等待新数据，不外推，不按等待时长丢帧。队满时淘汰最旧帧。停止或世界系失效时清理剩余帧。建立新世界系时保留测量时间不早于首个位姿的帧。`mapping_queue_dropped` 包含这些清理计数。快照年龄始终从深度图接收时刻计算。
- ORB 适配器用 `T_W_B = T_W_C * T_C_B` 求机体状态。建图使用同一份标定的逆变换 `T_B_C`，按 `T_W_C = T_W_B * T_B_C` 恢复深度相机位姿。
- 短暂丢失和同源跳变只中断插值，保留原地图。换世界系时递增 `world_id`，清理旧帧并使旧快照失效。新世界的首个匹配帧触发地图重建。
- 其他适配器按时间顺序调用 `odometry.update(state)`，随后调用 `mapping.notifyOdometry()`。深度输入单独调用 `mapping.submit(frame)`。换系时先调用 `mapping.resetWorld(new_id, source, state.capture_sec)`，只在里程计状态中填写新编号。

## 实时相机后端

`run_ego_occupancy.sh` 在线默认使用 Orbbec SV1301S_U3 的 60 Hz Rectified 配置，
默认传入 `--mapping-hz 0` 关闭深度选帧限频，仍选最新可匹配帧。传 `--mapping-hz 20` 可恢复 20 Hz 对照设置。可以显式传 `--camera-backend orbbec`（也接受 `--camera-end orbbec`），
脚本会自动选相应 YAML。`--camera` 和 `--mapping-hz` 可覆盖默认值；
使用 RealSense 时传 `--camera-backend realsense`。

`ego-rgbd-map --live` 默认使用 RealSense。使用 Orbbec SDK v1.10.37 时，构建选项为
`-DEGO_BUILD_ORB=ON -DEGO_BUILD_ORBBEC=ON -DEGO_BUILD_REALSENSE=OFF`，
并通过 `-DOrbbecSDK_ROOT=/path/to/OrbbecSDK_v1.10.37/SDK` 指向包含 `include/` 和 `lib/` 的 SDK 目录。
在 RK3576 上使用对应的 ARM64 SDK。两个实时后端可以同时启用。仅回放时可关闭两者，应用仍可用 `--dataset`。

```bash
build/release/bin/ego-rgbd-map --live --camera-backend orbbec \
  --vocabulary /path/to/ORBvoc.txt \
  --camera config/cameras/SV1301S_U3_RGBD_640x480_60fps_rectified.yaml \
  --map-config config/ego-occupancy.yaml --output /path/to/new-output-dir \
  --lock-root /path/to/existing-lock-dir --no-viewer
```

SV1301S_U3 的运行配置选择 640×480@60 的彩色流和 640×400@60 的原始深度流。
v1 管线做软件 D2C，后端将彩色图校正到同一无畸变网格，再核对 640×480 输出内参及深度比例。
`Orbbec.DepthWidth/DepthHeight` 指定的是对齐前尺寸。优先选 `Y16`，`Y11` 等原始格式需由 SDK 解包，
应用只接收对齐后可按 `uint16` 读取的深度。
`RGBD.DepthMapFactor = 1000 / getValueScale()`，以最终对齐帧的毫米/原始单位为准。

SV1301S_U3 的两路设备时钟不可直接比较，且不支持 SDK FrameSync。
后端使用 SDK 报告的主机接收时间，当前 Orbbec 帧对采集时差上限为 30 ms，独立于里程计插值间隔。
接收时间不能证明曝光同步，实际时差和配对率需要上板检查。
连接多台 Orbbec 时使用 `--serial`。 `--check` 只做配置预检，不打开设备。
定位 RGB-D 时间配对时，可在在线脚本加 `--orbbec-timing`。终端和 `run.log` 会逐组输出 `ORBBEC_TIMING`，
记录 SDK 返回的彩色和深度帧号、设备时间、主机接收时间及配对结果。最后的 `dropped` 是诊断记录丢弃数。

60 Hz 实采时，Orbbec 实时分支只保留最新的待跟踪帧，应用内帧龄超过 100 ms 的帧跳过。
图像录制默认最多选 10 对/秒，待写队列最多 8 对。可用 `--record-hz 5` 降低录制频率，
或用 `--record-hz 0` 关闭图像录制，位姿、地图和相机标定照常保存。
`summary.yml` 中的 `record_queue_dropped` 表示录制队列满时跳过的对数，
`recording_failure` 表示独立的录制错误，`slam_stale_dropped` 表示实时输入过期跳过的对数。
`poses.csv` 的 `slam_input_host_age_ms` 从应用拿到 SDK 帧对起算。

实时录制会在 `rgbd/` 下备份输入标定。Orbbec 沿用 `--camera` 指定文件的文件名，
RealSense 保存为 `rgbd/D435i.yaml`。运行目录根部另有通用备份 `camera.yaml`。
[原始 PinHole 标定](config/cameras/SV1301S_U3_RGBD_640x480_60fps.yaml)保留工厂畸变参数，
上面命令使用单独的 [Rectified 运行配置](config/cameras/SV1301S_U3_RGBD_640x480_60fps_rectified.yaml)。

## 模块与查找索引

各模块使用 `CMakeLists.txt`、`include/`、`src/`。公共引用方式仍为 `<ego_occupancy/...>`、`<ego_planner/...>`，桥接头文件仍为 `pose_bridge.h`。

| 目录 | 主要职责／文件 |
|---|---|
| `src/plan_env` | `worker` 建图线程、`depth` 深度投影、`map` 占据更新与快照、`io` 地图读写 |
| `src/odometry` | 机体状态缓存与按测量时间插值 |
| `src/camera` | 相机 SDK 后端、标定、实时采集、RGB-D 帧分发与录制 |
| `src/orb_adapter` | ORB 跟踪、桥接、机体位姿和速度估计、世界系切换、跟踪日志 |
| `src/bspline` | `bspline`、`polynomial_traj`：轨迹数学 |
| `src/planner_common` | `planning_types`、`planning_request`、`planning_config`、`seed_builder` |
| `src/path_searching` | `planning_map_view`：机体外廓查询；`astar`：碰撞段路径搜索 |
| `src/bspline_opt` | `collision_constraints`、`rebound_optimizer`：约束构造和优化 |
| `src/plan_manage` | `planner_core`、`trajectory_validator`、`planning_fsm`、`planning_runtime` |
| `src/visualization` | `current_frame` 当前帧缓存、地图与 RGB 画面显示、规划轨迹图层 |
| `apps` | 五个用户程序入口；`support`负责应用选项、规划结果IO与在线装配 |
| `config` | 占据配置、规划配置；`tasks`内为人工任务示例，不代表真实场景坐标 |
| `tests` | 按模块归类的正式回归；`support`内为公共夹具；`integration`为CLI和在线装配验收 |
| `third_party/lbfgs` | LBFGS实现及来源许可 |
| `core` | 独立ORB库、补丁源码／对象、原始依据与新链接记录，不能作为普通缓存删除 |
| `scripts/build` | 桥接构建、ABI检查、重链接及必要辅助函数 |
| `scripts/validation` | 离线成组验收、报告绘图 |
| `docs` | 设计、开发问题、验收证据和历史记录 |

## 数据流与模块依赖

```mermaid
flowchart TD
  Camera[camera / Orbbec 或 D435i] --> App[apps / rgbd_map]
  Replay[RGB-D 回放] --> App
  App -->|RGB-D| SLAM[ORB-SLAM3]
  SLAM --> Adapter[orb_adapter / OrbAdapter]
  Adapter --> Odometry[机体状态缓存]
  Odometry --> Input[plan_env / MappingWorker]
  Camera -->|实时深度回调| Input
  Replay -->|回放深度| Input
  Input -->|限频、匹配与融合| Map[plan_env / MapReader只读快照]
  Map --> Search[path_searching]
  Math[bspline + planner_common] --> Search
  Search --> Opt[bspline_opt]
  Opt --> Manage[plan_manage / 求解、验证、状态与调度]
  Map --> Manage
  Manage --> Output[apps/support / 历史轨迹与数值图层]
  Map --> Display[visualization / 原显示线程]
  Output --> Display
  Adapter -->|相机位姿| Display
  Adapter -->|相机位姿与可选机体状态| Manage
```

只有建图端写概率地图；A*、优化及同轮验证共享一个只读快照。求解后释放旧快照，在最新地图上复核，显示接收数值图层。目录调整不改变该共享机制、严格Free策略、机体外廓或地图时效判据。

## 构建目录与测试

| 目录 | 用途 |
|---|---|
| `build/release/bin`、`build/release/lib` | 完整正式程序及库，独立ORB核心依赖这里的桥接库 |
| `build/planner/bin`、`build/planner/lib` | 无相机／显示的离线规划构建 |
| `build/checks` | 临时UBSan及功能开关验证，验收后可删除 |

```bash
cd /home/lckfb/orb-slam3/ego-occupancy-20261112
ctest --test-dir build/planner --output-on-failure

# 必须在可访问的实际桌面中执行；认证沿用当前登录会话
EGO_TEST_DESKTOP=1 DISPLAY=:0 ctest --test-dir build/release --output-on-failure
```

桌面测试返回跳过时不能算作桌面验收通过。完整功能保留原36项CTest名称；桥接路径契约另包含7项Python单元测试。

不删除原始 `../ORB_SLAM3/build` 或 `core/obj`：当前独立核心的重链接依赖这些已验证对象。`core/build-manifest.json`、`relocation-input.json`为历史原文，`layout-migration.json`记录本次路径映射，`relocation-manifest.json`记录实际新链接。

## 配置、输出与当前限制

- `config/ego-occupancy.yaml`：地图范围、分辨率、概率和新鲜度参数。
- `config/planning.yaml`：实验机体外廓、速度／加速度和资源限额；不代表已测量无人机参数。
- `config/tasks/example_gate.yaml`：合成地图中的示例，不直接用于实机。
- 运行时打印 `DATA_DIR` 和 `RUN_DIR`；数据与轨迹保存在父项目 `data`，运行和构建日志保存在父项目 `logs`。
- 在线任务冻结起终点，地图变化触发复核，确认碰撞后重算；输入失效会撤销任务。没有控制器执行闭环或主动探索。
- 默认 RGB-D 地图沿初始相机光学轴。启用里程计配置时，规划系的竖直方向由水平初始化和配置中的安装补偿决定。

开发与验收见 [目录迁移记录](docs/layout-migration-2026-11-16.md)、[在线静态实验](docs/online-static-experiment-2026-11-16.md)。历史文档中的旧路径保留为开发记录，当前路径以本README与迁移清单为准。

### 速度与时间参数（原版 EGO 机制）

规划配置使用 `max_velocity` 同时控制参考时间、初始 B 样条间隔和逐轴速度限制；`nominal_speed` 已移除，旧配置必须删除该字段。`max_acceleration` 控制时间估计和逐轴加速度上限，`feasibility_tolerance` 默认 0.05。

全局参考按原版首末段各乘 2；局部种子采用原版多项式时间估计及 `1.2*control_point_spacing/max_velocity` 初始间隔，再自适应采样。超限后按原版做一次节点加时、重采样、带边界导数参数化和 refine；refine 后保留几何检查，不重复硬验动力学或继续加时。端点最小二乘误差及三维速度上界只记录，不作为额外拒绝条件。逐轴限速允许斜向合速度超过 `max_velocity`，设定上限也不保证短距离巡航达到该值。

手动启动（`--hand`、终端/GUI 的 p）和原版式悬停急停、低速恢复流程继续沿用。
