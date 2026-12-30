#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# 停止部署: rbnx shutdown; sim 与容器内 ROS 进程一并回收.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"
CONTAINER="${CONTAINER:-robonix-ros-humble}"

cd "$DEPLOY_DIR"
rbnx shutdown -f robonix_manifest.yaml || true

# 容器内 bridge + robot_state_publisher
# [b] 括号避免 pkill 匹配到自身 shell; -9: rclpy 会吞 SIGTERM
if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  docker exec "$CONTAINER" bash -c "pkill -9 -f '[b]ridge_node.py'; pkill -9 -f '[r]obot_state_publisher.*piper_linker'" 2>/dev/null || true
  echo "[stop] bridge + robot_state_publisher stopped in $CONTAINER"
fi

# sim (若由本部署拉起)
SIM_PID_FILE="$DEPLOY_DIR/.sim.pid"
if [[ -f "$SIM_PID_FILE" ]]; then
  PID="$(cat "$SIM_PID_FILE")"
  if kill -0 "$PID" 2>/dev/null; then
    kill "$PID" 2>/dev/null || true
    for i in $(seq 1 10); do kill -0 "$PID" 2>/dev/null || break; sleep 1; done
    kill -9 "$PID" 2>/dev/null || true
    echo "[stop] sim (pid $PID) stopped"
  fi
  rm -f "$SIM_PID_FILE"
fi
echo "[stop] done (容器 $CONTAINER 保持运行)"
