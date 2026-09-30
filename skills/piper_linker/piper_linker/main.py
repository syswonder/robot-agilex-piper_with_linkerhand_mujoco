"""piper_linker skill — Piper 6 轴臂 + LinkerHand O6 灵巧手 (右) MuJoCo 仿真本体.

驱动 piper_linker_sim 的仿真服务 (FastAPI, 默认 http://127.0.0.1:8010):

  GET  /state                 → 状态快照 (qpos/ctrl/ncon/force/eef/objects/task)
  POST /control               → 写 12 个执行器目标 (臂 6 + 手 6)
  POST /sim                   → pause/play/step/reset/speed
  GET  /objects               → 桌面物体清单 + 放置区
  GET  /camera/{name}/frame.jpg, /camera/{name}/info → 相机快照与内参外参
  POST /manipulation/pick     → 抓取 (异步, 返回 run_id)
  POST /manipulation/place    → 放置 (异步)
  GET  /manipulation/status   → 任务状态
  POST /manipulation/cancel   → 取消任务

本 skill 只做协议转换: 运动学/抓取逻辑都在仿真进程内 (与真机部署里
"skill 调 SDK, 驱动做运动" 的分工一致). 逆解、抓取姿态、失败兜底见
piper_linker_sim/manipulation.py.

能力清单
--------
  list_skills()                 技能清单
  scene_query(query)            桌面上有什么
  pick_object(target)           抓起来        (异步 + status/cancel)
  place_object(location)        放到指定位置  (异步 + status/cancel)
  hand_gesture(gesture)         手势预设
  arm_pose(pose)                臂姿态预设
  set_joint(joint, value)       单关节目标
  sim_state() / sim_reset()     状态查询 / 复位
"""
from __future__ import annotations

import json
import logging
import urllib.error
import urllib.request

from robonix_api import Skill, Ok, Err

from piper_linker_mcp import (          # codegen 生成 (rbnx codegen --mcp)
    SetHandGesture_Request, SetHandGesture_Response,
    SetArmPose_Request, SetArmPose_Response,
    SetJoint_Request, SetJoint_Response,
    GetSimState_Request, GetSimState_Response,
    ResetSim_Request, ResetSim_Response,
    ListSkills_Request, ListSkills_Response,
    SceneQuery_Request, SceneQuery_Response,
    PickObject_Request, PickObject_Response,
    PlaceObject_Request, PlaceObject_Response,
    GetTaskStatus_Request, GetTaskStatus_Response,
    CancelTask_Request, CancelTask_Response,
)

log = logging.getLogger("piper_linker")

# id 必须和 robonix_manifest.yaml 的 skill[].name 完全一致
skill = Skill(id="piper_linker", namespace="robonix/skill/manipulation")

# ── 配置与常量 ───────────────────────────────────────────────────────────────
_cfg: dict = {}
_sim_url: str = "http://127.0.0.1:8010"

# 手势预设 (手部 6 个执行器, ctrl[6..11]) — 与 viewer 网页按钮一致
GESTURES: dict[str, list[float]] = {
    "open":  [0, 0, 0, 0, 0, 0],
    "fist":  [1.3, 0.58, 1.6, 1.6, 1.6, 1.6],
    "point": [0.6, 0.4, 0, 1.6, 1.6, 1.6],
    "peace": [0.5, 0.2, 0, 0, 1.6, 1.6],
    "ok":    [0.3, 0.55, 0.9, 0, 0, 0],
    "thumb": [0.9, 0.05, 1.6, 1.6, 1.6, 1.6],
}

# 臂姿态预设 (臂部 6 个执行器, ctrl[0..5]) — 与 viewer 网页按钮一致
ARM_POSES: dict[str, list[float]] = {
    "home":    [0, 0, 0, 0, 0, 0],
    "forward": [0, 0.55, -1.15, 0, 0, 0],
    "side":    [1.45, 0.75, -1.3, 0, 0, 0],
    "low":     [0, 2.2, -2.2, 0, 0, 0],
}

# 关节名 → (ctrl 下标, 下限, 上限), 全部来自 MJCF <joint range>
JOINTS: dict[str, tuple[int, float, float]] = {
    "joint1":               (0, -2.618, 2.618),
    "joint2":               (1, 0.0, 3.14),
    "joint3":               (2, -2.697, 0.0),
    "joint4":               (3, -1.832, 1.832),
    "joint5":               (4, -1.22, 1.22),
    "joint6":               (5, -3.14, 3.14),
    "rh_thumb_cmc_yaw":     (6, 0.0, 1.36),
    "rh_thumb_cmc_pitch":   (7, 0.0, 0.58),
    "rh_index_mcp_pitch":   (8, 0.0, 1.6),
    "rh_middle_mcp_pitch":  (9, 0.0, 1.6),
    "rh_ring_mcp_pitch":    (10, 0.0, 1.6),
    "rh_pinky_mcp_pitch":   (11, 0.0, 1.6),
}

# 技能清单 (list_skills 返回; 也是给 VLM 的自述)
SKILL_TABLE: list[dict] = [
    {"id": "robonix/skill/manipulation/scene_query",
     "name": "看桌面", "usage": "scene_query()",
     "desc": "列出工作台上有哪些物体、各自颜色/形状/位置(m), 以及可放置区名称"},
    {"id": "robonix/skill/manipulation/pick_object",
     "name": "抓起来", "usage": 'pick_object(target="红色方块")',
     "desc": "抓起工作台上的指定物体并提离桌面 (异步任务, 完成后自动回报)"},
    {"id": "robonix/skill/manipulation/place_object",
     "name": "放到指定位置", "usage": 'place_object(location="右侧")',
     "desc": "把手上的物体放到 左侧(left)/中间(center)/右侧(right) 之一"},
    {"id": "robonix/skill/manipulation/hand_gesture",
     "name": "手势", "usage": 'hand_gesture(gesture="fist")',
     "desc": "灵巧手手势: open 张开 / fist 握拳 / point 食指 / peace 比耶 / ok / thumb 点赞"},
    {"id": "robonix/skill/manipulation/arm_pose",
     "name": "臂姿态", "usage": 'arm_pose(pose="forward")',
     "desc": "机械臂预设姿态: home 初始 / forward 前伸 / side 侧伸 / low 低位"},
    {"id": "robonix/skill/manipulation/set_joint",
     "name": "单关节控制", "usage": 'set_joint(joint="joint2", value=2.0)',
     "desc": "设置单个关节目标角度(弧度), 臂 joint1..joint6 与 6 个手部驱动关节"},
    {"id": "robonix/skill/manipulation/sim_state",
     "name": "查状态", "usage": "sim_state()",
     "desc": "仿真时间/关节角/接触数/末端位置"},
    {"id": "robonix/skill/manipulation/sim_reset",
     "name": "复位", "usage": "sim_reset()",
     "desc": "仿真复位到初始姿态, 物体回到初始位置"},
]


# ── HTTP 帮助函数 ────────────────────────────────────────────────────────────

def _http(method: str, path: str, payload: dict | None = None, timeout: float = 8.0):
    """调用仿真 HTTP API; 返回 (ok, 解析后的 JSON 或错误文本)."""
    url = _sim_url.rstrip("/") + path
    data = json.dumps(payload).encode() if payload is not None else None
    req = urllib.request.Request(url, data=data, method=method,
                                 headers={"Content-Type": "application/json"})
    try:
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            body = resp.read().decode()
            try:
                return True, json.loads(body)
            except json.JSONDecodeError:
                return True, body
    except urllib.error.HTTPError as e:
        return False, f"sim API {method} {path} -> HTTP {e.code}"
    except Exception as e:  # noqa: BLE001
        return False, f"sim API {method} {path} failed: {e}"


def _set_ctrl(indices: list[int], values: list[float]) -> str | None:
    """读取当前 ctrl, 只覆盖指定下标, 再整体下发. 成功返回 None."""
    ok, state = _http("GET", "/state")
    if not ok:
        return str(state)
    ctrl = list(state.get("ctrl", [0.0] * 12))
    for i, v in zip(indices, values):
        if 0 <= i < len(ctrl):
            ctrl[i] = float(v)
    ok, resp = _http("POST", "/control", {"ctrl": ctrl})
    return None if ok else str(resp)


def _run_id_of(req) -> str:
    return str(getattr(req, "run_id", "") or "")


# ── MCP 工具: 技能清单 ───────────────────────────────────────────────────────

@skill.mcp("robonix/skill/manipulation/list_skills")
def list_skills(req: ListSkills_Request) -> ListSkills_Response:
    """列出本体当前可调用的全部技能 (用户问"你有哪些技能"时调用)."""
    lines = ["本机器人 (AgileX Piper 6 轴臂 + LinkerHand O6 灵巧手, MuJoCo 仿真本体) 当前可用技能:"]
    for i, s in enumerate(SKILL_TABLE, 1):
        lines.append(f"{i}. {s['name']} —— {s['desc']}  调用: {s['usage']}")
    lines.append("不支持: 移动底盘导航、语音、以及工作台上没有的物体。")
    return ListSkills_Response(
        skills_text="\n".join(lines),
        skills_json=json.dumps(SKILL_TABLE, ensure_ascii=False))


# ── MCP 工具: 场景查询 ───────────────────────────────────────────────────────

@skill.mcp("robonix/skill/manipulation/scene_query")
def scene_query(req: SceneQuery_Request) -> SceneQuery_Response:
    """桌面上有什么: 物体清单/位置/颜色 + 可放置区."""
    ok, data = _http("GET", "/objects")
    if not ok:
        return SceneQuery_Response(summary=f"查询失败: {data}", objects_json="", camera_url="")
    objs = data.get("objects", [])
    lines = [f"工作台上共 {len(objs)} 个物体:"]
    for o in objs:
        p = o["position"]
        state = "已被抓起" if o["grasped"] else "在台面上"
        lines.append(f"- {o['label']} ({o['color']} {o['shape']}, id={o['name']}) {state}, "
                     f"位置 x={p[0]:.2f} y={p[1]:.2f} z={p[2]:.2f} m")
    zones = "、".join(f"{v['label']}({k})" for k, v in data.get("places", {}).items())
    lines.append(f"可放置区: {zones}")
    return SceneQuery_Response(
        summary="\n".join(lines),
        objects_json=json.dumps(data, ensure_ascii=False),
        camera_url=f"{_sim_url}/camera/table_cam/frame.jpg")


# ── MCP 工具: 抓取 (异步) ────────────────────────────────────────────────────

@skill.mcp("robonix/skill/manipulation/pick_object")
def pick_object(req: PickObject_Request) -> PickObject_Response:
    """抓起工作台上的指定物体. 立即返回 run_id, 后台执行, 由 executor 轮询状态."""
    target = (req.target or "").strip()
    if not target:
        return PickObject_Response(accepted=False, run_id="",
                                   message="target 不能为空, 例如 target=\"红色方块\"")
    ok, data = _http("POST", "/manipulation/pick", {"target": target})
    if not ok:
        return PickObject_Response(accepted=False, run_id="", message=str(data))
    log.info("pick_object target=%r -> %s", target, data)
    return PickObject_Response(accepted=bool(data.get("accepted")),
                               run_id=str(data.get("run_id", "")),
                               message=str(data.get("message", "")))


# status / cancel 的 MCP 工具名是 contract_id 的最后一段 ("status"/"cancel"),
# 一个 provider 里只能有一种。pick 与 place 各注册一份是想让能力语义完整
# (executor 靠 <id>/status + <id>/cancel 判定异步), 而两者的实现完全一样 ——
# 任务号在仿真侧是全局的, 所以即使 FastMCP 以工具名去重, 行为也一致。
@skill.mcp("robonix/skill/manipulation/pick_object/status")
def pick_object_status(req: GetTaskStatus_Request) -> GetTaskStatus_Response:
    return _status(_run_id_of(req))


@skill.mcp("robonix/skill/manipulation/pick_object/cancel")
def pick_object_cancel(req: CancelTask_Request) -> CancelTask_Response:
    return _cancel()


# ── MCP 工具: 放置 (异步) ────────────────────────────────────────────────────

@skill.mcp("robonix/skill/manipulation/place_object")
def place_object(req: PlaceObject_Request) -> PlaceObject_Response:
    """把手上的物体放到指定放置区. 立即返回 run_id, 由 executor 轮询状态."""
    location = (req.location or "").strip()
    if not location:
        return PlaceObject_Response(accepted=False, run_id="",
                                    message="location 不能为空: 左侧(left)/中间(center)/右侧(right)")
    ok, data = _http("POST", "/manipulation/place", {"location": location})
    if not ok:
        return PlaceObject_Response(accepted=False, run_id="", message=str(data))
    log.info("place_object location=%r -> %s", location, data)
    return PlaceObject_Response(accepted=bool(data.get("accepted")),
                                run_id=str(data.get("run_id", "")),
                                message=str(data.get("message", "")))


@skill.mcp("robonix/skill/manipulation/place_object/status")
def place_object_status(req: GetTaskStatus_Request) -> GetTaskStatus_Response:
    return _status(_run_id_of(req))


@skill.mcp("robonix/skill/manipulation/place_object/cancel")
def place_object_cancel(req: CancelTask_Request) -> CancelTask_Response:
    return _cancel()


def _status(run_id: str) -> GetTaskStatus_Response:
    path = "/manipulation/status" + (f"?run_id={run_id}" if run_id else "")
    ok, data = _http("GET", path)
    if not ok:
        return GetTaskStatus_Response(known=False, state="FAILED", detail=str(data))
    state = str(data.get("state", "RUNNING")).upper()
    if state == "UNKNOWN":
        state = "FAILED"
    return GetTaskStatus_Response(known=bool(data.get("known", False)),
                                  state=state,
                                  detail=str(data.get("detail", "")))


def _cancel() -> CancelTask_Response:
    ok, data = _http("POST", "/manipulation/cancel", {})
    return CancelTask_Response(ok=ok, message="已受理取消" if ok else str(data))


# ── MCP 工具: 底层控制 ───────────────────────────────────────────────────────

@skill.mcp("robonix/skill/manipulation/hand_gesture")
def hand_gesture(req: SetHandGesture_Request) -> SetHandGesture_Response:
    """设置灵巧手手势. gesture: open/fist/point/peace/ok/thumb."""
    name = (req.gesture or "").strip().lower()
    if name not in GESTURES:
        return SetHandGesture_Response(
            ok=False,
            message=f"unknown gesture '{req.gesture}'. supported: {sorted(GESTURES)}")
    err = _set_ctrl(list(range(6, 12)), GESTURES[name])
    if err:
        return SetHandGesture_Response(ok=False, message=err)
    log.info("hand gesture -> %s", name)
    return SetHandGesture_Response(ok=True, message=f"hand gesture '{name}' commanded")


@skill.mcp("robonix/skill/manipulation/arm_pose")
def arm_pose(req: SetArmPose_Request) -> SetArmPose_Response:
    """机械臂姿态预设. pose: home/forward/side/low."""
    name = (req.pose or "").strip().lower()
    if name not in ARM_POSES:
        return SetArmPose_Response(
            ok=False,
            message=f"unknown pose '{req.pose}'. supported: {sorted(ARM_POSES)}")
    err = _set_ctrl(list(range(0, 6)), ARM_POSES[name])
    if err:
        return SetArmPose_Response(ok=False, message=err)
    log.info("arm pose -> %s", name)
    return SetArmPose_Response(ok=True, message=f"arm pose '{name}' commanded")


@skill.mcp("robonix/skill/manipulation/set_joint")
def set_joint(req: SetJoint_Request) -> SetJoint_Response:
    """设置单个关节目标 (弧度), 超出限位会被裁剪并提示."""
    name = (req.joint or "").strip()
    if name not in JOINTS:
        return SetJoint_Response(
            ok=False,
            message=f"unknown joint '{req.joint}'. supported: {sorted(JOINTS)}")
    idx, lo, hi = JOINTS[name]
    value = float(req.value)
    clipped = max(lo, min(value, hi))
    err = _set_ctrl([idx], [clipped])
    if err:
        return SetJoint_Response(ok=False, message=err)
    note = "" if abs(clipped - value) < 1e-9 else \
        f" (clipped from {value:.4f} to range [{lo}, {hi}])"
    log.info("joint %s -> %.4f%s", name, clipped, note)
    return SetJoint_Response(ok=True, message=f"joint '{name}' target {clipped:.4f} rad{note}")


@skill.mcp("robonix/skill/manipulation/sim_state")
def sim_state(req: GetSimState_Request) -> GetSimState_Response:
    """查询仿真状态: 时间/关节角/接触/末端位置/任务."""
    ok, state = _http("GET", "/state")
    if not ok:
        return GetSimState_Response(summary=f"error: {state}", state_json="")
    eef = state.get("eef") or [0.0, 0.0, 0.0]
    task = state.get("task") or {}
    summary = (f"t={state.get('time', 0):.2f}s "
               f"paused={state.get('paused', False)} "
               f"contacts={state.get('ncon', 0)} "
               f"hand_base=[{eef[0]:.3f},{eef[1]:.3f},{eef[2]:.3f}]m "
               f"task={task.get('state', 'IDLE')}({task.get('detail', '')}) "
               f"qpos={[round(q, 3) for q in state.get('qpos', [])]}")
    return GetSimState_Response(summary=summary, state_json=json.dumps(state, ensure_ascii=False))


@skill.mcp("robonix/skill/manipulation/sim_reset")
def sim_reset(req: ResetSim_Request) -> ResetSim_Response:
    """复位仿真到 keyframe home (物体也回到初始位置)."""
    ok, data = _http("POST", "/sim", {"action": "reset"})
    if not ok:
        return ResetSim_Response(ok=False, message=str(data))
    log.info("sim reset")
    return ResetSim_Response(ok=True, message="simulation reset to keyframe home")


# ── 生命周期回调 ─────────────────────────────────────────────────────────────

@skill.on_init
def init(cfg: dict):
    global _cfg
    _cfg = dict(cfg or {})
    log.info("piper_linker init ok, cfg=%s", _cfg)
    return Ok()


@skill.on_activate
def activate():
    """CMD_ACTIVATE: 健康检查仿真服务. 不在 skill 里拉起仿真 —
    由部署的 start.sh 负责启动 piper_linker_sim (两个生命周期分离)."""
    global _sim_url
    _sim_url = str(_cfg.get("sim_url", _sim_url)).rstrip("/")
    ok, state = _http("GET", "/state", timeout=3.0)
    if not ok:
        return Err(f"sim not reachable at {_sim_url} — run start.sh first ({state})")
    n = len(state.get("objects", [])) if isinstance(state, dict) else 0
    log.info("sim healthy at %s (t=%.2fs, %d task objects)",
             _sim_url, state.get("time", 0.0), n)
    log.info("piper_linker activated — ready to command the sim")
    return Ok()


@skill.on_deactivate
def deactivate():
    log.info("piper_linker deactivated (sim keeps running)")
    return Ok()


def main() -> int:
    skill.run()
    return 0


if __name__ == "__main__":
    import sys
    sys.exit(main())
