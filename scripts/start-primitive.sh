#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# 在 robonix_ros_wyh 容器内启动 primitive 进程.
#
# 参考: reference/scripts/start-primitive.sh, 差异:
#   - 容器名默认 robonix_ros_wyh
#   - 部署根在容器内 /workspace/mujoco (仓库根挂载点)
#   - 额外注入 ROS_DOMAIN_ID 隔离
set -euo pipefail
PKG="${1:?package directory required}"
MODULE="${2:?python module required}"
DEFAULT_PROVIDER="${3:?default provider id required}"
PROVIDER="${RBNX_INSTANCE_NAME:-$DEFAULT_PROVIDER}"

CT="${ROBONIX_SIM_CONTAINER:-robonix_ros_wyh}"
IN_ROOT="${ROBONIX_SIM_IN_ROOT:-/workspace/mujoco}"

docker ps --format '{{.Names}}' | grep -qx "$CT" || { echo "sim container $CT is not running" >&2; exit 1; }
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
