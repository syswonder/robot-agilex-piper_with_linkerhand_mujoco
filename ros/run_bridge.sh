#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# 在 robonix_ros_wyh 容器内启动 ROS 2 侧: bridge + robot_state_publisher.
#
# 用法 (宿主机): bash ros/run_bridge.sh [--setup-only]
#
# 隔离: ROS_DOMAIN_ID=23 (避开本机其他人的 robonix 容器), rmw fastrtps.
# TF: robot_state_publisher 消费 /joint_states + urdf/piper_linker_o6_right.urdf,
#      生成 base_link..link6..rh_hand_base_link..手指 全树 TF (use_sim_time).
set -euo pipefail

DEPLOY_DIR="$(cd "$(dirname "$0")/.." && pwd)"
CONTAINER="${CONTAINER:-robonix_ros_wyh}"
DOMAIN="${ROS_DOMAIN_ID:-23}"
# 8765/8766 被本机其它 robonix 项目的 bridge 占用, 默认挪到 8775/8776
WS_PORT="${BRIDGE_WS_PORT:-8775}"
HEALTH_PORT="${BRIDGE_HEALTH_PORT:-8776}"
IN_ROOT="${ROBONIX_SIM_IN_ROOT:-/workspace/mujoco}"  # 容器内挂载路径 (仓库根)

# ── 1. 一次性依赖 ────────────────────────────────────────────────────────────
if ! docker exec "$CONTAINER" python3 -c "import websockets, grpc" 2>/dev/null; then
    if ! docker exec "$CONTAINER" python3 -m pip --version >/dev/null 2>&1; then
        echo "[bridge] installing python3-pip in $CONTAINER ..."
        docker exec "$CONTAINER" bash -c 'apt-get update -qq && apt-get install -y -qq --no-install-recommends python3-pip && rm -rf /var/lib/apt/lists/*'
    fi
    echo "[bridge] installing websockets/grpcio/protobuf/fastmcp in $CONTAINER ..."
    # grpcio+protobuf: robonix_api provider 引导必需; fastmcp: MCP 工具注册
    docker exec "$CONTAINER" python3 -m pip install -q --no-cache-dir \
        -i https://pypi.tuna.tsinghua.edu.cn/simple 'websockets>=13' 'grpcio' 'protobuf' 'fastmcp<4'
    # 持久化到镜像, 容器重建不丢
    docker commit "$CONTAINER" robonix-ros:humble-wyh >/dev/null && echo "[bridge] committed to robonix-ros:humble-wyh"
fi
if ! docker exec "$CONTAINER" bash -c 'source /opt/ros/humble/setup.bash && ros2 pkg prefix robot_state_publisher' >/dev/null 2>&1; then
    echo "[bridge] installing ros-humble-robot-state-publisher ..."
    docker exec "$CONTAINER" bash -c 'apt-get update -qq && apt-get install -y -qq --no-install-recommends ros-humble-robot-state-publisher && rm -rf /var/lib/apt/lists/*'
fi
[[ "${1:-}" == "--setup-only" ]] && { echo "[bridge] setup done"; exit 0; }

# ── 2. 启动 bridge_node ──────────────────────────────────────────────────────
# [b] 括号避免 pkill 匹配到自身 shell; -9: rclpy 会吞 SIGTERM (见 bridge_node.py)
docker exec "$CONTAINER" bash -c "pkill -9 -f '[b]ridge_node.py'" 2>/dev/null || true
sleep 1
docker exec -d "$CONTAINER" bash -c "
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    export BRIDGE_WS_PORT=$WS_PORT BRIDGE_HEALTH_PORT=$HEALTH_PORT
    exec python3 $IN_ROOT/sim/bridge_node.py > /tmp/bridge.log 2>&1
"
sleep 2
if ! docker exec "$CONTAINER" bash -c "curl -sf -m 2 http://127.0.0.1:$HEALTH_PORT/health >/dev/null"; then
    echo "[bridge] ERROR: bridge 未监听 :$HEALTH_PORT — 端口可能被占用, 见 /tmp/bridge.log" >&2
    docker exec "$CONTAINER" tail -5 /tmp/bridge.log >&2 || true
    exit 1
fi
echo "[bridge] bridge_node started (ws :$WS_PORT, health :$HEALTH_PORT, log: docker exec $CONTAINER cat /tmp/bridge.log)"

# ── 3. 启动 robot_state_publisher (关节 TF) ─────────────────────────────────
docker exec "$CONTAINER" bash -c "pkill -9 -f '[r]obot_state_publisher.*piper_linker'" 2>/dev/null || true
docker exec -d "$CONTAINER" bash -c "
    source /opt/ros/humble/setup.bash
    export ROS_DOMAIN_ID=$DOMAIN RMW_IMPLEMENTATION=rmw_fastrtps_cpp
    exec ros2 run robot_state_publisher robot_state_publisher \
        $IN_ROOT/urdf/piper_linker_o6_right.urdf \
        --ros-args -p use_sim_time:=true > /tmp/rsp.log 2>&1
"
echo "[bridge] robot_state_publisher started (URDF: piper_linker_o6_right.urdf)"

cat <<EOF

[bridge] 验证 (需先启动仿真: 见 start.sh 或手动带 BRIDGE_WS_URL):
  docker exec $CONTAINER bash -c 'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=$DOMAIN && ros2 topic list'
  docker exec $CONTAINER bash -c 'source /opt/ros/humble/setup.bash && export ROS_DOMAIN_ID=$DOMAIN && ros2 topic echo /joint_states --once'
EOF
