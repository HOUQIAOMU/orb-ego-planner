# MicoVIO UART 驱动

在本目录单独编译，依赖 Linux、C++17、CMake 3.16 以上及官方 c_library_v2 头文件。
默认搜索 ../../third_party/mavlink/c_library_v2 和 ../../third_party/mavlink。
其他位置可在配置命令后加 -DMAVLINK_ROOT=/path/to/c_library_v2。

```sh
# 从仓库根目录执行，首次构建或更新依赖时初始化指定版本
git submodule update --init -- ego-occupancy-20261112/third_party/mavlink/c_library_v2
cd ego-occupancy-20261112/src/micovio_driver
cmake -S . -B build -DCMAKE_BUILD_TYPE=Release
cmake --build build -j2
ctest --test-dir build --output-on-failure
./build/micovio_monitor --port /dev/ttyS4 --baud 921600 --seconds 30 --record logs
```

只查看请运行 `./build/micovio_monitor`，默认使用 UART4、921600 8N1、无流控、持续监听。
加 `--record logs` 可持续记录，Ctrl+C 停止并刷新文件。不提供发送功能。串口只能由一个读进程使用，flock 仅能防止也遵守文件锁的程序并发打开。
支持 57600、115200、230400、460800、921600。每秒显示本周期最新值和帧率，未更新的消息不复用旧值。

## 先理解数据流

1. src/serial_port.cpp 用只读模式打开串口，保存原配置、启用二进制模式。poll 等待最多 100 ms，read 可能只取到半帧。
2. src/micovio_driver.cpp 给每批字节标记主机接收时间，原样交给记录器，再逐字节推入同一解析器。
3. src/mavlink_parser.cpp 使用 MAVLink common 的独立解析状态和 CRC 校验。只输出 MAVLink2 的 331 和 132，其他消息仅计数。不验证签名身份。
4. apps/micovio_monitor.cpp 处理命令行并调用 Driver::pollOnce。apps/micovio_recorder.cpp 在同一个进程中按帧记录。当前同步写盘，不含自动重连、时钟对齐和坐标变换。

## 读取结果

退出码 0 表示收到过里程计帧（含低质量帧），1 为运行错误，2 为只收到测距而未收到里程计，3 为未收到两种目标帧。
quality=-1 为定位失效，0 表示未知，测距 signal 不代表定位质量。frame_id 对应位姿，child_frame_id 对应速度。reset_counter 变化时需要分段分析。
每次录制在输出根目录下创建时间戳和进程号命名的子目录。

- raw.bin 保存 read 返回的全部字节，包括不完整帧，可用来离线排查。
- odometry.csv 保存 331 原始坐标、四元数 wxyz、速度、角速度、质量、重置和参考系，未展开协方差。
- distance.csv 保存 132 的距离（厘米）、测距方向、方差和信号质量等。两个 CSV 都有主机时间、设备时间、来源与序列号。

host_unix_ns、host_mono_ns 是最后一批字节到达主机用户空间时的时间，同一次读取可以有多个相同时间戳。
time_usec、time_boot_ms 是设备字段，未经时间同步。使用 Python 3 可对当前两类无签名报文做独立复核。

```sh
python3 tests/check_capture.py logs/实际目录名
```

检查程序对照原始帧与 CSV 的数量、序号、来源和关键字段，统计未匹配字节和相邻序号跳变。其他消息、多个发送源和录制边界也会影响统计。详见 docs/validation.md。

## 第二阶段 · 独立采集线程

- 主线程构造 Driver，串口在构造时打开，析构时恢复配置并关闭。start() 启动 vio-rx，stop() 请求停止并 join。
- vio-rx 独占读取与解析。每次 read 的原始字节和这批字节完成的消息组成一个 Batch。持锁更新 snapshot_、将批次放入 FIFO，解锁后通知消费者。
- latest() 复制最新里程计、测距和统计，不消耗队列。两种消息的接收时间可能不同，快照本身不保证数据新鲜。
- 主线程 pollOnce() 等待最多 100 ms，持锁移出一个批次，解锁后再显示或记录。主线程即便不记录也必须持续消费，积压到 1024 批后再入队会报错并停止采集。
- 按 Ctrl+C 或到时后，主线程 stop() 等待采集结束，再排空队列并刷新文件。重新 start() 前必须排空上一轮。
- 单独验证采集线程可执行 ctest --test-dir build -R capture_thread -V。

## 数据有效性与定位状态

见 [状态与超时说明](docs/health.md)。使用 driver.latest().usableOdometry() 获取通过检查且未过期的里程计。
