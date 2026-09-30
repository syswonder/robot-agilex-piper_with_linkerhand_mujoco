# 确定性集成测试

用 Robonix 自带的确定性 fake VLM (`robonix/testing/fake_vlm/server.py`) 驱动
真实运行栈：Atlas / Executor / Pilot / Soma / skill / primitive 都是真的，
叶子调用真的走 MCP → skill → 仿真 HTTP → MuJoCo，只有"规划"这一步被脚本替代。

场景覆盖四个用户可见功能：

| 文件 | 用户说法 | 走的能力 |
|---|---|---|
| `scenarios/01_list_skills.yaml` | 你有哪些技能 | `piper_linker.manipulation_list_skills` |
| `scenarios/02_scene_query.yaml` | 桌面上有什么 | `piper_linker.manipulation_scene_query` |
| `scenarios/03_pick_place.yaml` | 把红色方块放到右边 | `pick_object` → `place_object` |

## 跑法

```bash
cd <本仓库根目录>
# 1. 仿真服务（会被 skill 通过 HTTP 调用）
MUJOCO_GL=egl PORT=8010 BRIDGE_WS_URL=ws://127.0.0.1:8775 \
  ./.venv/bin/python piper_linker_sim/server.py &

# 2. fake VLM
python3 /home/czn/robonix/testing/fake_vlm/server.py --port 18080 --scenarios tests/scenarios &

# 3. 用 fake VLM 起栈
VLM_BASE_URL=http://127.0.0.1:18080/v1 VLM_API_KEY=fake VLM_MODEL=fake \
  rbnx boot --no-update-check -f robonix_manifest.yaml &

# 4. 逐个跑（ask 与 chat 是同一条 gRPC 链路）
rbnx ask --json "你有哪些技能"
rbnx ask --json "桌面上有什么"
rbnx ask --json "把红色方块放到右边"
```

注意：fake VLM 的 `pending_steps` 按场景名常驻，上一次失败的场景会卡在
"wait for result"，重跑前先重启 fake VLM 进程。

## 实测结果（2026-09-17）

- 三个场景全部 `state=1`（成功），`pick_object` / `place_object` 由 Executor
  按 2s 间隔轮询 `<id>/status` 到终态，叶子输出：
  - `已抓起红色方块 (仿真抓持约束)`
  - `已把红色方块放到右侧`
- 仿真侧真值核对：红色方块从 `(0.555, -0.250)` 移到 `(0.551, 0.050)`，
  右侧放置区中心 `(0.555, 0.050)`，落点误差 0.4cm；另外两个物体未被碰动。
- 同一条链路的完整遍历（3 物体 × 3 放置区，直接驱动仿真侧 API）：
  `tools/pick_place_matrix.py` 9/9 成功，落点误差 0.1~0.7cm，单次任务 13~15s 仿真时间。
