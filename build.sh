#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# 构建部署: rbnx build (触发 skill + primitive 的 codegen)
#
# codegen 生成 Python proto 桩代码需要 grpcio-tools。默认 PATH 里的 python3
# 可能是没有 grpcio-tools 的 conda 环境, 会让构建以
# "Error: Python module 'grpc_tools' not importable" 中断。
# rbnx 支持用 RBNX_CODEGEN_PYTHON 指定解释器 (见 scripts/build-primitive.sh),
# 这里自动挑一个装了 grpcio-tools 的。
set -euo pipefail
cd "$(dirname "$0")"
export PATH="$HOME/.local/bin:$HOME/.cargo/bin:$PATH"

_pick_python() {
    for py in "$PWD/.venv/bin/python3" \
              "$HOME/miniconda3/bin/python3" \
              "$(command -v python3 2>/dev/null || true)" \
              /usr/bin/python3; do
        [[ -x "$py" ]] || continue
        if "$py" -c 'import grpc_tools' >/dev/null 2>&1; then
            echo "$py"
            return 0
        fi
    done
    return 1
}

if PY="$(_pick_python)"; then
    export PATH="$(dirname "$PY"):$PATH"      # rbnx 用 PATH 里的 python3 生成桩代码
    export RBNX_CODEGEN_PYTHON="$PY"
    echo "[build] codegen python: $PY"
else
    echo "[build] WARNING: 没有找到装了 grpcio-tools 的 python3 — proto 桩代码不会重新生成" >&2
fi

rbnx build "$@"
