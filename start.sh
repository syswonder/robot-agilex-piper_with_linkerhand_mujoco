#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# 一键启动 Piper + LinkerHand MuJoCo 仿真部署
#
# 三个生命周期 (对应接入指南"启动与依赖隔离"):
#   1. ROS 2 侧: robonix-ros-humble 容器里的 bridge_node + robot_state_publisher
#   2. 仿真服务: piper_linker_sim/server.py (连 bridge, PID 记录到 .sim.pid)
#   3. Robonix:  rbnx boot
#
# 默认端口: 仿真 8010 (8000 被占), bridge ws 8765 / health 8766, ROS_DOMAIN_ID 23.
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")" && pwd)"
export ROBONIX_DEPLOY_DIR="$DEPLOY_DIR"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"

SIM_DIR="$(cd "$DEPLOY_DIR/piper_linker_sim" && pwd)"
SIM_PORT="${SIM_PORT:-8010}"
SIM_URL="${SIM_URL:-http://127.0.0.1:$SIM_PORT}"
BRIDGE_WS_URL="${BRIDGE_WS_URL:-ws://127.0.0.1:8775}"
BRIDGE_HEALTH_URL="${BRIDGE_HEALTH_URL:-http://127.0.0.1:8776}"
CONTAINER="${CONTAINER:-robonix-ros-humble}"
SIM_PID_FILE="$DEPLOY_DIR/.sim.pid"
SIM_LOG="$DEPLOY_DIR/sim.log"

# 加载 .env
if [[ -f "$DEPLOY_DIR/.env" ]]; then
  set -a
  source "$DEPLOY_DIR/.env"
  set +a
fi

sim_healthy() {
  curl -sf -m 2 "$SIM_URL/state" >/dev/null 2>&1
}

# ── 1. ROS 2 侧 (容器) ───────────────────────────────────────────────────────
if docker ps --format '{{.Names}}' | grep -qx "$CONTAINER"; then
  bash "$DEPLOY_DIR/ros/run_bridge.sh"
else
  echo "[start] ERROR: container $CONTAINER not running — start it first:" >&2
  echo "  docker run -d --name $CONTAINER --net host --ipc host --user \"$(id -u):$(id -g)\" -e HOME=/tmp -v \"$DEPLOY_DIR:/workspace/mujoco\" robonix-ros:humble sleep infinity" >&2
  echo "  （--ipc host、宿主同 UID:GID、可写 HOME 缺一不可；详见 README 的 Docker 启动前提）" >&2
  exit 1
fi

# ── 2. 仿真服务 (带 bridge 客户端) ───────────────────────────────────────────
if sim_healthy; then
  echo "[start] sim already running at $SIM_URL (bridge 连接状态见 :8766/health)"
else
  echo "[start] launching sim: $SIM_DIR/server.py (port $SIM_PORT, bridge $BRIDGE_WS_URL)"
  # exec: 让记录的 $! 就是 python 进程本身 (子 shell 被替换, PID 不变)
  ( cd "$SIM_DIR" && exec env MUJOCO_GL="${MUJOCO_GL:-egl}" PORT="$SIM_PORT" \
      BRIDGE_WS_URL="$BRIDGE_WS_URL" \
      "$DEPLOY_DIR/.venv/bin/python" server.py \
      >"$SIM_LOG" 2>&1 ) &
  echo $! >"$SIM_PID_FILE"
  for i in $(seq 1 30); do
    sim_healthy && break
    sleep 1
  done
  if sim_healthy; then
    echo "[start] sim up at $SIM_URL (pid $(cat "$SIM_PID_FILE"), log $SIM_LOG)"
  else
    echo "[start] ERROR: sim failed to become healthy in 30s — see $SIM_LOG" >&2
    exit 1
  fi
fi

# 等 bridge 收到 state 帧 (仿真 → ROS 链路就绪)
for i in $(seq 1 15); do
  curl -sf -m 2 "$BRIDGE_HEALTH_URL/health" 2>/dev/null | grep -q '"ok": *true' && break
  sleep 1
done
curl -sf -m 2 "$BRIDGE_HEALTH_URL/health" | head -c 200; echo

# ── 3. Robonix ───────────────────────────────────────────────────────────────
echo "[start] booting robonix deploy: $DEPLOY_DIR"
rbnx boot --no-update-check -f "$DEPLOY_DIR/robonix_manifest.yaml" "$@"
