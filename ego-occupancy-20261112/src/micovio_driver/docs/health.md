# UART 通信和定位状态

## 使用方式

在模块目录执行 ./build/micovio_monitor --seconds 30 --record logs/health。
终端按状态变化和约 1 Hz 打印，status.csv 同步记录这些快照及最终 STOPPED。
raw.bin、odometry.csv 和 distance.csv 继续保留原始采集信息。被质量门槛拒绝的已解码帧也在 CSV 内。
进程退出码 0 只表示收到过 331。不要据此判断定位可用。

在使用位姿前重新调用 driver.latest()，对同一份快照读取 health 和 usableOdometry()。
可选值为空时停止使用该位姿，不能退回上次缓存。快照是值拷贝，留存的旧快照不会自动更新或过期。
snapshot.odometry 和 pollOnce 的回调仍是原始观测，仅供诊断或记录。
监视程序需要继续用 pollOnce 排空消息队列。状态模块不负责飞控动作或地图重建。

## 三个时间和两个状态

采集线程在完整且 CRC 通过的 331 或 132 到达时更新 link 时间。331 另外更新 odom 时间。
只有通过字段校验的 331 更新 good 时间。使用主机单调时钟，年龄以 ms 计，-1 表示从未收到。
CRC 错误、未知消息、残帧都不能刷新计时。
每次读取快照时重算年龄，所以没有新字节也能超时。终端等待和调度可能延迟提示。

- LINK 依次可见 WAITING、RECEIVING、TIMEOUT；主动结束为 STOPPED，采集线程异常为 ERROR。
- TRACK 初始 INITIALIZING。连续合格帧不足时 RECOVERING。达到门槛后 TRACKING。
- 质量为 0 或低于门槛显示 DEGRADED。超时、负质量或坏数据为 LOST。
- 仅 RECEIVING 且 TRACKING 时 usable=1。reset_counter 改变后清空旧参考并重计连续帧，首个合格新帧计入恢复。
- segment 用于发现连续段中断。resets 只统计观察到的计数变化次数。accepted 包含恢复期合格帧，rejected 只计字段校验失败的 331。
- status.csv 是主循环观察到的状态快照，单次 read 内的瞬时状态可能不单列。末行 STOPPED 为正常退出状态。

## 首版阈值

| 开关 | 默认值 | 含义 |
| --- | --- | --- |
| --link-ms | 500 | 无有效 331/132 的通信超时 |
| --odom-ms | 200 | 无 331 的里程计超时，只有 132 时仍不可用 |
| --good-frames | 3 | 初始化和恢复需要的连续合格 331 数 |
| --min-quality | 1 | 1 至 100 可选，0 质量表示未知，-1 表示失败 |
| --max-speed-mps | 0 | 三轴速度模长上限，0 关闭 |
| --max-jump-cm | 0 | 相邻合格位置的距离上限，0 关闭 |

初值用于实验。未做动捕标定。检查位置、线速度和角速度有限，四元数模长偏差不超过 0.05，帧编号为 20/12。
同一重置段相对上次合格的 time_usec 必须递增。若传感器重启时钟回退且重置计数未变化，需确认设备状态后重新启动驱动。
坐标系、四元数容差和运动限值在 src/health.cpp 与 include/micovio/health.hpp 中定义。
本版仅判定里程计可用性，未校验 ToF 测距的物理可信度，也未校准时间延迟、自动重连或判断位姿真值精度。

## 验证

- ctest --test-dir build --output-on-failure 运行全部测试。
- ctest --test-dir build -R health_uart -V 查看虚拟串口断流、CRC 错误、重置和恢复过程。
- logs/health/20261225_174715_23318 默认参数实机 20 秒，1201 帧 331，862 帧 132，0 拒绝，0 CRC 错误。
- logs/health_strict/20261225_174844_23903 仅此进程 --min-quality 100，5 秒内 305 帧 331 均为质量 40，全部被拒绝，215 帧 132，0 CRC 错误。
