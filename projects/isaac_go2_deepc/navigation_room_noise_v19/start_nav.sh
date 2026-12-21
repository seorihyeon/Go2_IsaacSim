#!/bin/bash
set -euo pipefail
export AMENT_PREFIX_PATH="/opt/go2_goal_motion:${AMENT_PREFIX_PATH:-}"
export LD_LIBRARY_PATH="/opt/go2_goal_motion/lib:${LD_LIBRARY_PATH:-}"
mkdir -p /workspace/work
ros2 launch /workspace/nav_launch.py > /workspace/work/nav2.log 2>&1 &
NAV_PID=$!
trap 'kill "$NAV_PID" 2>/dev/null || true' EXIT
python3 -u /workspace/nav_server.py
