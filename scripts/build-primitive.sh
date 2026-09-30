#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Primitive codegen — 在宿主机跑 rbnx codegen (grpcio-tools 装在 repo venv).
# 参考: reference/scripts/build-primitive.sh
set -euo pipefail
PKG_REL="${1:?package path required}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PKG="${RBNX_PACKAGE_ROOT:-$ROOT/$PKG_REL}"

VENV="$ROOT/.venv"                          # 仓库根 .venv (已装 grpcio-tools)
# rbnx 的 Python 桩代码生成用 PATH 里的 python3 (RBNX_CODEGEN_PYTHON 在部分版本
# 不生效), 所以直接把带 grpcio-tools 的解释器放到 PATH 最前面.
if [[ -x "$VENV/bin/python" ]]; then
    export PATH="$VENV/bin:$PATH"
    export RBNX_CODEGEN_PYTHON="$VENV/bin/python"
fi
rbnx codegen -p "$PKG" --mcp
