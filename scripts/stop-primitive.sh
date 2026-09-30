#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# 停止容器内指定 provider 的 primitive 进程.
# 参考: reference/scripts/stop-primitive.sh
set -euo pipefail

DEFAULT_PROVIDER="${1:?default provider id required}"
PROVIDER="${RBNX_INSTANCE_NAME:-$DEFAULT_PROVIDER}"
CT="${ROBONIX_SIM_CONTAINER:-robonix_ros_wyh}"

if ! docker ps --format '{{.Names}}' | grep -qx "$CT"; then
  exit 0
fi

# 标记由 start-primitive.sh 追加, 唯一标识共享容器内的一个部署实例
docker exec "$CT" pkill -9 -f "[m]ujoco-robonix-provider=$PROVIDER" 2>/dev/null || true
