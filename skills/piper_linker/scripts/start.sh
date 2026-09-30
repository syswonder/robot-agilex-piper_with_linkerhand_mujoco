#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# piper_linker skill start — launch the robonix Skill process.
#
# PYTHONPATH 需要包含:
#   - $PKG                        → 能 import piper_linker.main
#   - rbnx-build/codegen/         → 能 import codegen 生成的 proto/MCP 代码
#   - robonix-api                 → 能 import robonix_api
#
# 解释器: robonix_api 的 MCP 接口依赖 `mcp` (fastmcp) + grpcio。默认 PATH 里的
# python3 可能是没装这些的 conda 环境, 所以显式挑一个装齐了的, 否则 skill 会在
# 注册第一个 @skill.mcp 时 ModuleNotFoundError 退出 (boot 只报 stage 2 失败)。
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

export PYTHONPATH="$PKG:$PKG/rbnx-build/codegen/proto_gen:$PKG/rbnx-build/codegen/robonix_mcp_types:${PYTHONPATH:-}"

if ROBONIX_PY="$(rbnx path robonix-api 2>/dev/null)"; then
    export PYTHONPATH="$ROBONIX_PY:$PYTHONPATH"
fi

_pick_python() {
    for py in "${RBNX_SKILL_PYTHON:-}" \
              "$HOME/mujoco/.venv/bin/python" \
              "$HOME/miniconda3/bin/python3" \
              "$(command -v python3 2>/dev/null || true)"; do
        [[ -n "$py" && -x "$py" ]] || continue
        if "$py" -c 'import mcp, grpc' >/dev/null 2>&1; then
            echo "$py"
            return 0
        fi
    done
    return 1
}

if PY="$(_pick_python)"; then
    exec "$PY" -u -m piper_linker.main
fi

echo "[piper_linker] WARNING: 没有找到装了 mcp+grpcio 的 python3, 回退到 PATH 里的 python3" >&2
exec python3 -u -m piper_linker.main
