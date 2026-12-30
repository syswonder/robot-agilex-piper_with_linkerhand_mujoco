#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# 在 robonix-ros-humble 容器内启动 primitive 进程.
#
# 参考: reference/scripts/start-primitive.sh, 差异:
#   - 容器名默认 robonix-ros-humble
#   - 部署根在容器内 /workspace/mujoco (仓库根挂载点)
#   - 额外注入 ROS_DOMAIN_ID 隔离
set -euo pipefail
PKG="${1:?package directory required}"
MODULE="${2:?python module required}"
DEFAULT_PROVIDER="${3:?default provider id required}"
PROVIDER="${RBNX_INSTANCE_NAME:-$DEFAULT_PROVIDER}"

CT="${ROBONIX_SIM_CONTAINER:-robonix-ros-humble}"
IN_ROOT="${ROBONIX_SIM_IN_ROOT:-/workspace/mujoco}"

# 本机（无 Docker）回退：直接在宿主 ROS 2 环境中原生启动同一 primitive 模块。
# 原容器路径保持下方不变；仅当本机没有可用的 docker 或容器时启用回退。
if ! command -v docker >/dev/null 2>&1 || ! docker ps --format '{{.Names}}' 2>/dev/null | grep -qx "$CT"; then
  ROOT_HOST="$(cd "$(dirname "$0")/.." && pwd)"
  ROBONIX_API_PY="$(rbnx path robonix-api 2>/dev/null || true)"
  echo "[primitive] docker/container $CT unavailable; native fallback for $PROVIDER (ROOT_HOST=$ROOT_HOST)" >&2
  set +u
  source /opt/ros/humble/setup.bash
  set -u
  cd "$ROOT_HOST/$PKG"
  export ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50051}"
  export ROBONIX_ADVERTISE_HOST="127.0.0.1"
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-23}"
  export RBNX_INSTANCE_NAME="$PROVIDER"
  export RBNX_PACKAGE_ROOT="$ROOT_HOST/$PKG"
  export SIM_PROVIDER_ID="$PROVIDER"
  export PYTHONPATH="$ROBONIX_API_PY:$ROOT_HOST/$PKG/rbnx-build/codegen/proto_gen:$ROOT_HOST/$PKG/rbnx-build/codegen/robonix_mcp_types:$ROOT_HOST:$ROOT_HOST/$PKG:${PYTHONPATH:-}"
  exec python3 -u -m "$MODULE" "mujoco-robonix-provider=$PROVIDER"
fi

exec docker exec \
  -w "$IN_ROOT/$PKG" \
  -e ROBONIX_ATLAS="${ROBONIX_ATLAS:-127.0.0.1:50051}" \
  -e ROBONIX_ADVERTISE_HOST="127.0.0.1" \
  -e RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}" \
  -e ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-23}" \
  -e RBNX_INSTANCE_NAME="$PROVIDER" \
  -e RBNX_PACKAGE_ROOT="$IN_ROOT/$PKG" \
  -e SIM_PROVIDER_ID="$PROVIDER" \
  -e PYTHONPATH="/robonix/pylib/robonix-api:$IN_ROOT/$PKG/rbnx-build/codegen/proto_gen:$IN_ROOT/$PKG/rbnx-build/codegen/robonix_mcp_types:$IN_ROOT" \
  "$CT" bash -lc "source /opt/ros/humble/setup.bash && exec python3 -m $MODULE mujoco-robonix-provider=$PROVIDER"
