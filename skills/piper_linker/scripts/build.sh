#!/usr/bin/env bash
# SPDX-License-Identifier: MulanPSL-2.0
# piper_linker skill build — codegen + Python 依赖.
set -euo pipefail
PKG="${RBNX_PACKAGE_ROOT:-$(cd "$(dirname "$0")/.." && pwd)}"
cd "$PKG"

# ── 1. Codegen: 读取 capabilities/*.toml + lib/**/*.srv,
#      生成 rbnx-build/codegen/ 下的 Python proto/MCP 代码 ────────────────────
if command -v rbnx >/dev/null 2>&1; then
    echo "[build] rbnx codegen --mcp"
    rbnx codegen -p "$PKG" --mcp
else
    echo "[build] WARNING: rbnx not in PATH — skipping codegen"
fi

# ── 2. Python 依赖 (本 skill 只用标准库 urllib, 无第三方依赖) ────────────────
# 保留空 pip 段以维持与模板一致的构建结构。
echo "[build] no third-party deps required (stdlib urllib only)"

echo "[build] done."
