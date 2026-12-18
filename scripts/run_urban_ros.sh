#!/usr/bin/env bash
set -eo pipefail

# 城市路网场景的 ROS/RViz 实时入口：启动 sim_urban 单节点 + RViz。
source "$(dirname "${BASH_SOURCE[0]}")/env.sh"

exec ros2 launch sim_bringup urban.launch.py "$@"
