# 轨迹数据分析

只读取手动指定的 `active_trajectory.csv`，生成三张时间曲线图。模块不依赖 ORB、地图、规划器或 ROS，可单独复制使用，不改动输入 CSV。

在开发板上运行：

```bash
cd /home/lckfb/orb-slam3/ego-occupancy-20261112
python3 data_analysis/trajectory/analyze.py /完整路径/planning/active_trajectory.csv
```

也可以通过 `--output /图片目录` 指定保存位置。路径包含空格时请加引号。脚本不需要图形桌面，运行后打印三张图片的完整路径。

默认保存到输入 CSV 所在目录下的 `trajectory_analysis/`。重复运行会覆盖该目录中同名的三张图片。

| 输出图片 | 曲线 | 重点观察 |
| --- | --- | --- |
| `01_position.png` | px、py、pz，单位 m | 位置是否连续，方向和高度是否符合预期 |
| `02_velocity.png` | vx、vy、vz，单位 m/s | 初末速度、速度突变、分量是否合理 |
| `03_acceleration.png` | ax、ay、az，单位 m/s² | 加速度尖峰，重规划切换前后是否突变 |

横轴保留 CSV 原始的 `t_run_s`（应用运行时间，单位秒）。不使用会在每段轨迹开始时归零的 `t_rel_s`，不重新排序数据。`task_id` 或 `trajectory_id` 变化时断开曲线，并在新段第一个采样点画灰色虚线，便于观察切换前后的差异。段内保留原始采样点和相邻连线，不做插值补帧。

直接绘制 CSV 中记录的 p/v/a，不对位置差分求速度或加速度，也不做滤波。加速度是规划轨迹的位置二阶导数，不是 IMU 的含重力比力。三条轴向曲线是各分量，不是速度或加速度的模长。数据保持原 CSV 坐标系，通常为 `slam_local`，具体可查看同目录的 `trajectory-output.json`。

必需列为 `task_id,trajectory_id,t_run_s,px_m,py_m,pz_m,vx_mps,vy_mps,vz_mps,ax_mps2,ay_mps2,az_mps2`，其他列忽略。空文件、缺列、非有限数值、损坏行和时间不递增会明确报错。请在采集结束后分析完整文件。

这些是规划器输出的参考轨迹，图像可帮助检查轨迹合理性。实际飞行跟踪效果还需要与里程计或外部真值对比。

依赖与既有里程计分析模块一致，开发板已安装 NumPy 和 Matplotlib。如需在其他电脑安装：

```bash
python3 -m pip install -r data_analysis/trajectory/requirements.txt
```
