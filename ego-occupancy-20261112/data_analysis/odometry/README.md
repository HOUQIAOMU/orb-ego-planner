# 里程计离线绘图

此目录只读取运行目录的 `odometry.csv`。可以独立复制使用，依赖 Python、NumPy、Matplotlib 和 Pillow。

在开发板的工程目录运行一条命令即可。

```bash
cd /home/lckfb/orb-slam3/ego-occupancy-20261112
python3 data_analysis/odometry/analyze.py /绝对路径/实验目录
```

也可以直接传入 CSV 文件。

```bash
python3 data_analysis/odometry/analyze.py /绝对路径/odometry.csv
```

默认在 CSV 所在目录的 `odometry_analysis/` 中生成五个文件。重复运行会更新这五个文件。`--output /其他目录` 可以指定输出位置。

| 文件 | 内容与看法 |
|---|---|
| `01_trajectory.gif` | 三维路径、当前位置和参考系三轴。观察方向、回程和姿态。红、绿、蓝分别表示参考 X、Y、Z。 |
| `02_position.png` | 三条位置曲线，单位米。观察静止漂移及单轴动作。 |
| `03_velocity.png` | 三轴速度与速度模长，单位 m/s。观察运动符号、突刺、停下后的残余速度。 |
| `04_orientation.png` | roll/pitch/yaw 以及相对同一来源首个有效姿态的旋转角，单位度。 |
| `05_updates.png` | 采集时间间隔和位姿、速度有效标志。观察断档与失效。 |

三维图固定视角、范围和各轴比例，播放时间约对应真实采集时间。为控制开发板内存，GIF 默认最多 120 帧、目标帧率 10 FPS。长实验会均匀减少动画帧数，静态图仍使用全部数据。可用 `--max-frames 240` 增加动画帧数。

图的时间轴以首条采集时间为零点。首帧的间隔留空。无效标志、地图来源变化、重复采集时间或超过 0.5 秒的间隔会打断对应轨迹线。GIF 在没有新观测的长间隔内隐藏当前机体轴。`--gap-seconds` 控制绘图断线条件，原日志的有效标志保持原值。多进程或采集时钟重启的数据请分文件分析，时间戳倒退会明确报错。

姿态使用 CSV 中的四元数所定义的参考轴。当前 `odometry-front-camera.yaml` 的参考轴为前、左、上，早期 `odometry-handheld.yaml` 采用相机光学轴。姿态图按 `R = Rz(yaw) Ry(pitch) Rx(roll)` 分解，连续有效区间内处理 360° 等价角。俯仰接近 ±90° 时欧拉角会出现奇异性，可以同时看下方的四元数相对旋转角。跨地图来源时相对旋转的参考重新建立。

更新间隔由采集时间戳计算，反映输入样本间隔。输出线程的精确延迟仍需要主机输出时间戳。图表用于观察合理性，绝对精度评估需要外部真值。

CSV 需包含 `timestamp_sec`、`session/map_token/revision`、`pose_valid/velocity_valid`、`status`、`x_m/y_m/z_m`、`qx/qy/qz/qw` 和 `vx_mps/vy_mps/vz_mps`。`capture_index`、`dt_sec` 和 `raw_speed_mps` 等附加列可保留。有效标志取 0 或 1。标为有效的数据需要有限数值及非零四元数。分析程序会归一化四元数，并在缺列或坏数据时打印行号。

若程序退出时日志末行只写了一部分，分析器会打印警告并跳过这条不完整尾行。文件中间的缺列、坏数值仍会报错。请在采集正常结束后生成图表。

依赖安装与自检命令如下，当前开发板已经具备这些依赖。

```bash
python3 -m pip install -r data_analysis/odometry/requirements.txt
python3 data_analysis/odometry/test_analyze.py
```
