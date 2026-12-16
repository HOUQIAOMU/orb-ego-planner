#!/usr/bin/env bash
if [ -z "${BASH_VERSION:-}" ]; then exec bash "$0" "$@"; fi
set -euo pipefail

tool_root=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)

# 使用正式配置启动动态任务；窗口、相机、输出目录和日志由建图入口统一处理。
# 用户参数放在默认值之后，允许覆盖这三份配置以及其他启动选项。
# --hand：ORB 初始化后等待终端 p、窗口 p 或 Plan P；省略时仍自动规划。
exec bash "$tool_root/scripts/run_ego_occupancy.sh" \
  --odometry-config "$tool_root/config/odometry-front-camera.yaml" \
  --planning-config "$tool_root/config/planning.yaml" \
  --mission-config "$tool_root/config/replanning-example.yaml" \
  "$@"
