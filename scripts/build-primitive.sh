#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# Primitive codegen — 在宿主机跑 rbnx codegen (grpcio-tools 装在 repo venv).
# 参考: reference/scripts/build-primitive.sh
set -euo pipefail
PKG_REL="${1:?package path required}"
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
PKG="${RBNX_PACKAGE_ROOT:-$ROOT/$PKG_REL}"

VENV="$ROOT/.venv"                          # 仓库根 .venv
# rbnx 的 Python 桩代码生成用 PATH 里的 python3 (RBNX_CODEGEN_PYTHON 在部分版本
# 不生效), 所以直接把带 grpcio-tools 的解释器放到 PATH 最前面.
# 本机（无 Docker）适配：.venv 只按 pyproject 装了运行依赖 (uv sync 不含 grpcio-tools)，
# 不能无条件优先；像根目录 build.sh 一样挑选真正能 import grpc_tools 的解释器。
CODEGEN_PY=""
for py in "$VENV/bin/python" "$HOME/.robonix/codegen-venv/bin/python" "$HOME/miniconda3/bin/python3" "$(command -v python3 2>/dev/null || true)" /usr/bin/python3; do
    [[ -n "$py" && -x "$py" ]] || continue
    if "$py" -c 'import grpc_tools' >/dev/null 2>&1; then CODEGEN_PY="$py"; break; fi
done
if [[ -n "$CODEGEN_PY" ]]; then
    export PATH="$(dirname "$CODEGEN_PY"):$PATH"
    export RBNX_CODEGEN_PYTHON="$CODEGEN_PY"
    echo "[build] codegen python: $CODEGEN_PY"
else
    echo "[build] WARNING: no python3 with grpcio-tools found" >&2
fi
rbnx codegen -p "$PKG" --mcp
