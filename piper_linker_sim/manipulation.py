"""Piper + LinkerHand O6 抓取/放置后端.

在 MuJoCo 仿真进程内运行, 直接被 server.py 的物理循环逐帧驱动, 对外通过
HTTP API (/manipulation/*) 暴露能力. Robonix skill 只是这一层的薄封装 ——
对应真机部署里 "skill 调 SDK/驱动 (臂走 CAN, 右手走 Modbus), 驱动做运动" 的分工.

运动学
------
臂 6 关节用阻尼最小二乘 (DLS) + 线搜索 + 随机重启求逆解, 一次解出目标
关节向量, 再按速度限幅插值下发到位置执行器. 不用雅可比伺服: 该臂手腕在
home 位姿处 j4/j6 轴共线 (奇异), 纯伺服会在奇异点附近震荡.

抓取
----
**掌面放平的水平包络抓取**, 与真机 `catch_with_linker_hand_flat.py` 的 direct_down
模式同一个序列: 原地把腕部定成平抓朝向 → 张手 → 到抓取点上方 → 垂直下降到抓取
高度 →  掌心对准 (笛卡尔闭环补偿关节静差) → 握拳 → 触觉判定 → 原姿态垂直抬起。
末端换成灵巧手后不能用指尖朝下的垂直姿态, 而是腕部按示教定型、掌面平行桌面,
手从侧面水平过去把物体包进掌腔再合拢。

抓取点在 hand 基座坐标系里固定为 (b, 0, a):

    p_grasp = p_hand + a * ez_hand + b * ex_hand

ez = 指尖方向 (水平), ex = 掌面法线 (朝下). a/b 由 MJCF 网格实测 (tools/fit_grasp.py):
自由握拳时手指会插进物体表面 2~4mm 的那个位置 —— 这点干涉量就是位置伺服压出来的
夹持力来源。

**抓持就是手指摩擦夹持**: 手指按真实行程握拳, 被物体挡住停在半路, 指关节力矩
上限 0.1Nm (scene.xml, 约 2.5N 指尖力) 压出法向力, 摩擦撑住物体。物理解算全程
开着、物体碰撞全程参与, 没有任何"吸附"或约束帮忙 —— 抓没抓住由接触点/接触力
(触觉判定, 对应真机 `check_grasped()`) 和"抬起后物体跟不跟手"判定。
抓不住的组合就是真失败, 跟真机一样。
"""
from __future__ import annotations

import logging
import math
import multiprocessing as mp
import os
import threading
import time
import uuid

import mujoco
import numpy as np

log = logging.getLogger("manipulation")

# 多进程 IK 初值搜索。一次抓放里有很多困难的笛卡尔航点; 原实现每个航点
# 在物理循环里串行扫 ~22 个初值, 每个初值 ~46ms, 正好把 1s 预算耗尽,
# 肉眼就是每走一段停一秒。各初值彼此独立, 可以放到 fork 出来的常驻进程池:
# 原版 1s 预算内能扫到的约 22 个初值并行后约 0.2s 算完。fork 在 Kinematics
# 构造时发生 (服务此时仍是单线程); 每个子进程只读自己的 MjData 副本,
# 不碰父进程的真实仿真 data。
_IK_WORKER_KIN = None
_IK_POOL = None
_IK_POOL_SIZE = max(1, min(8, os.cpu_count() or 1))


def _ik_worker(task):
    idx, tp, tq, seed, wrot, iters = task
    kin = _IK_WORKER_KIN
    # 固定每个初值自己的随机流, 结果不随任务分配到哪个子进程而变化。
    # (只在候选卡住 >20 次迭代后随机重启时用到。)
    kin.rng = np.random.default_rng(0x5EED + idx)
    q, e = kin._solve_one(tp, tq, seed, wrot, iters, None)
    return idx, q, e

# ── 常量 ─────────────────────────────────────────────────────────────────────
HAND_BODY = "rh_hand_base_link"
ARM_DOF = 6
# 抓取几何: 全部由 MJCF 实测得到 (见 tools/), 对应真机
# catch_with_linker_hand_flat.py 的"掌面放平、水平包络抓取"。
#   ez = 指尖方向    ex = 掌面法线 (掌心朝向)
# 抓取点是扫出来的 (tools/fit_grasp.py): 用**自由握拳**的手部网格顶点云, 量
# "这个位置放物体, 手指不受阻的话会插进去多少"。判据不是"不穿模"也不是"刚好
# 贴上" —— 刚好贴上时夹持力为 0, 提不起东西; 要的是手指压上去能夹住。
# 手指和拇指必须同时进来: 旧常数 (A=0.075/B=0.055) 下拇指离物体 30mm 以上,
# 四指压上去只是把物体往外推, 根本没有"捏"住。
# 物体竖直方向 = 掌面法线方向, 所以算间隙时物体的半高落在 hand 系 x 轴。
A_FINGER = 0.105      # 手基座 → 抓取点, 沿指尖方向
B_PALM = 0.060        # 手基座 → 抓取点, 沿掌面法线
GRASP_UP = 0.015      # 抓取点相对物体中心抬高 (必须 == PLACE_CLEARANCE, 见 _place_target)
HEADING_OFFSET_DEG = 0.0   # 平抓朝向 = 抓取点方位角 + 该偏移
                           # 真机有 4.2° 的"示教走廊偏移"(catch_with_linker_hand_flat.py
                           # 的 linker_hand_flat_heading_offset_deg), 是补偿示教基准
                           # 姿态的实机参数; 仿真里物体位姿是真值, 不需要, 取 0
APPROACH_LIFT = 0.060      # 接近/抬起高度 (相对抓取位)
PLACE_LIFT = 0.140         # 转移到放置点上方时抬离台面
PLACE_CLEARANCE = 0.012    # 松手时物体底面离台面的余量 (见 _place_target)。
                           # 高一点安全 (闭环对位在 z 上收敛不到那么细), 低一点稳
                           # —— 9cm 高的圆柱从 15mm 落下会倒, 倒了就滚出 6cm 外

HAND_OPEN = [0.0, 0.0, 0.0, 0.0, 0.0, 0.0]
# 握拳 = 真机 hand.close_fist() 的 O6 官方握拳姿态 (与 server.py 页面"握拳"预设
# 同一组)。拇指旋转必须给到 ~1.3 —— 给 0.15 时拇指整个翘在掌外, 对握根本合不上,
# 四指只会把物体推走 (tools/fit_grasp.py --thumb 扫出来的)。
# 手指会被物体挡住停在半路, 由位置伺服压出夹持力, 所以给满行程是对的。
HAND_CLOSED = [1.30, 0.58, 1.60, 1.60, 1.60, 1.60]
# 合指后判定"手里有东西"的触觉阈值 (对应真机 hand.check_grasped()):
# 接触点个数 + 接触法向力合计。实测夹住时 3~17 个点、合力 0.5~8N (方/长方体
# 面接触点多, 圆柱是线接触点少, 取 3 兜住最差的那个); 没夹住时 0~2 个点、
# 合力 ~0 —— 真正兜底的是"抬起后物体跟不跟手", 这两条只是提前拦住明显没夹住。
GRASP_CONTACT_MIN = 3
GRASP_FORCE_MIN = 0.3      # N (手-物接触法向力合计)

ARM_VEL = 1.2         # 关节指令限速 (rad/s, 仿真时间)
# 带物搬运/回 home 的关节限速。旧值 0.14 让每次搬运白白多花 6~10 秒；在
# 触觉判定、抬升复核和回 home 复核都保留的前提下，红/绿方块六种抓放组合及
# 蓝色圆柱到右侧均验证可稳定夹持。圆柱仍保留严格对位精度（见 _pick_seq）。
ARM_VEL_CARRY = 0.30
ARM_ACCEL = 4.0       # 空载轨迹的关节加速度上限 (rad/s^2)
ARM_ACCEL_CARRY = 1.2 # 带物轨迹的关节加速度上限, 降低松手/换向时的冲击
ARM_TRAJ_MIN_S = 0.30
HAND_VEL = 2.0

# 放置微调只需要把物体带到放置区并保证松手后稳定落台，不追求过定义的小数
# 毫米级重复对准。进入该阈值后继续空转轮次不再改善落点，反而白白增加等待。
PLACE_ALIGN_STOP_M = 0.012

# 物体: 键为仿真名, 别名供 VLM 用中文/简称指代
OBJECTS: dict[str, dict] = {
    "task_red_cube": {
        "label_zh": "红色方块", "color": "red", "shape": "cube",
        "aliases": ["红色方块", "红方块", "红色", "红的", "cube", "red", "red cube", "红色立方体"],
    },
    "task_green_box": {
        "label_zh": "绿色长方体", "color": "green", "shape": "box",
        "aliases": ["绿色长方体", "绿盒子", "绿色方块", "绿色", "绿的", "green", "green box", "绿色积木"],
    },
    "task_blue_cylinder": {
        "label_zh": "蓝色圆柱", "color": "blue", "shape": "cylinder",
        "aliases": ["蓝色圆柱", "蓝圆柱", "蓝瓶子", "蓝色", "蓝的", "cylinder", "blue", "blue cylinder"],
    },
}

# 放置区: 场景里的纯视觉标记 (place_left/center/right)
PLACES: dict[str, dict] = {
    "left":   {"label_zh": "左侧", "aliases": ["左", "左边", "左侧", "左手边", "left"]},
    "center": {"label_zh": "中间", "aliases": ["中间", "中央", "中", "center", "middle"]},
    "right":  {"label_zh": "右侧", "aliases": ["右", "右边", "右侧", "右手边", "right"]},
}


def _normalize(text: str) -> str:
    return "".join(ch for ch in (text or "").strip().lower() if ch not in " \t_-")


def resolve_object(text: str) -> str | None:
    """把用户/VLM 给的物体名解析成仿真 body 名."""
    key = _normalize(text)
    if not key:
        return None
    for name, meta in OBJECTS.items():
        if key in (_normalize(name), _normalize(meta["label_zh"])):
            return name
        if any(key == _normalize(a) for a in meta["aliases"]):
            return name
    # 宽松匹配: 只要包含颜色词
    for name, meta in OBJECTS.items():
        if meta["color"] in key:
            return name
    for name, meta in OBJECTS.items():
        if key and key in _normalize(meta["label_zh"]):
            return name
    return None


def resolve_place(text: str) -> str | None:
    """把放置位置解析成 PLACES 的键."""
    key = _normalize(text)
    if not key:
        return None
    for name, meta in PLACES.items():
        if key == name or key == _normalize(meta["label_zh"]):
            return name
        if any(key == _normalize(a) for a in meta["aliases"]):
            return name
    for name, meta in PLACES.items():
        if key and (key in _normalize(meta["label_zh"]) or _normalize(meta["label_zh"]) in key):
            return name
    return None


# ── 运动学 ───────────────────────────────────────────────────────────────────
class Kinematics:
    """臂 6 关节的 FK/IK (针对方程组内嵌模型, 无第三方依赖).

    用**独立的 MjData** 求逆解: FK/Jacobian 都要改 qpos 并 mj_forward,
    若直接在仿真 data 上做, 求解过程会把真实状态改掉 (曾经踩过).
    """

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData) -> None:
        self.m = model
        self.d = data                    # 只读: 取物体/接触等实时量
        self.kd = mujoco.MjData(model)   # 求解用的临时数据
        # 雅可比缓冲区: 逆解一次要算上千次, 每次新建 (3×nv) 数组的分配开销可观
        self._jacp = np.zeros((3, model.nv))
        self._jacr = np.zeros((3, model.nv))
        # 逆解热循环里全是 6×6 的小矩阵运算, numpy 的"每次调用开销"才是瓶颈:
        # 预分配 J/A 两个缓冲区, 少两次分配+拷贝
        self._J = np.zeros((6, ARM_DOF))
        self._A = np.zeros((6, 6))
        self.hand = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, HAND_BODY)
        self.lo = model.jnt_range[:ARM_DOF, 0].copy()
        self.hi = model.jnt_range[:ARM_DOF, 1].copy()
        # 初值要覆盖 joint1 (底座回转): 全挤在 0 附近时, 目标偏到 y 方向就
        # 找不到解 (实测红方块在 y=-0.13 处直接报 28mm 不可达)
        # 逆解卡住时的随机重启用固定种子的独立发生器: 同一串指令必须走出同一条
        # 轨迹 —— 用全局 np.random 的话, 同一份代码两次跑出来的解不一样, 审计
        # 和复现都成了抽奖
        self.rng = np.random.default_rng(0)
        self.seeds = [model.key("home").qpos[:ARM_DOF].copy()]
        for q1 in (-1.2, -0.6, 0.0, 0.6, 1.2):
            for q2, q3 in ((1.8, -1.2), (2.1, -1.5), (2.3, -1.7)):
                for q5 in (0.8, 0.0, -0.6):
                    self.seeds.append(np.array([q1, q2, q3, 0.0, q5, 0.0]))
        # 常驻子进程继承此刻的 Kinematics (各自写时复制出独立 MjData)。
        # 不能用线程: DLS/numpy 热循环受 GIL 限制, 实测并发反而慢 4 倍。
        global _IK_WORKER_KIN, _IK_POOL
        want = int(os.environ.get("PIPER_IK_PROCESSES", str(_IK_POOL_SIZE)))
        if (want > 1 and _IK_POOL is None
                and not mp.current_process().daemon):
            _IK_WORKER_KIN = self
            try:
                _IK_POOL = mp.get_context("fork").Pool(want)
            except Exception as exc:       # noqa: BLE001
                log.warning("IK 进程池不可用, 回退串行求解: %s", exc)
                _IK_POOL = None

    def fk(self, q: np.ndarray) -> tuple[np.ndarray, np.ndarray]:
        """只算运动学, 不做碰撞检测.

        mj_forward 会连带跑碰撞检测 (本模型 120 个 geom, 含网格), 单次几百微秒;
        逆解一次要算上千次 FK, 用 mj_forward 会让单次求解涨到好几秒, 直接把
        物理循环卡住。mj_jacBody 只需要 xpos/xquat/xmat + cdof, 这两个函数就够。
        """
        self.kd.qpos[:ARM_DOF] = q
        mujoco.mj_kinematics(self.m, self.kd)
        mujoco.mj_comPos(self.m, self.kd)
        return self.kd.xpos[self.hand].copy(), self.kd.xquat[self.hand].copy()

    def default_seeds(self) -> list:
        """默认初值表: 当前构型 / 上次的解 (更近, 优先) + 固定网格."""
        seeds = [self.d.qpos[:ARM_DOF].copy()]
        if self._last_q is not None:
            seeds.insert(0, self._last_q.copy())
        seeds.extend(self.seeds)
        return seeds

    def _err(self, q, tp, tq, wrot):
        p, qt = self.fk(q)
        e = np.zeros(6)
        e[:3] = tp - p
        r = np.zeros(3)
        mujoco.mju_subQuat(r, tq, qt)
        e[3:] = wrot * r
        return e

    def _err_kin_only(self, q, tp, tq, wrot):
        """只跑 mj_kinematics 的误差 (线搜索用).

        mj_comPos (算复合惯量, 给雅可比用的 cdof) 在逆解里是最大的一笔开销;
        线搜索只比较"哪个步长更优", 不需要 cdof —— 接受步长后的下一次迭代
        开头再补一次 mj_comPos 就行。实测这一下把单次求解从 ~32ms 压到 ~10ms。
        """
        self.kd.qpos[:ARM_DOF] = q
        mujoco.mj_kinematics(self.m, self.kd)
        e = np.zeros(6)
        e[:3] = tp - self.kd.xpos[self.hand]
        r = np.zeros(3)
        mujoco.mju_subQuat(r, tq, self.kd.xquat[self.hand])
        e[3:] = wrot * r
        return e

    # 选解用的代价: 位置误差(m) + ROT_TO_M * 姿态误差(rad).
    # 不能用 6 维误差向量的范数 —— 那里面 0.11rad 和 11cm 等价, 会把
    # "位置差 12cm 但转得准"的解判成更优, 抓取直接抓空。
    ROT_TO_M = 0.08          # 0.1rad 姿态误差 ≈ 8mm 位置误差
    LIMIT_MARGIN = 0.15      # 解离关节限位少于这么多 rad 就扣分
    LIMIT_TO_M = 0.06        # 贴着限位的代价 (m/rad): 腕部 j5 只有 kp=10,
                             # 顶在限位上时位置伺服拉不动, 残差会一直挂着

    # 单次逆解的时间预算 (秒). 多初值搜索要跑几十个初值 × 几百次迭代, 台面
    # 外侧那种"差一点够得着"的目标会把整张初值表跑穿 —— 实测单次最长 4.2s,
    # 而逆解是在物理循环里调的, 直接卡住整个仿真: 窗口画面卡顿、MJPEG 掉帧、
    # 录制出来的视频一顿一顿。超时就交回当前最优解, MoveArm 本来就是按误差
    # 判可达的, 差一点也能接着走 (真机伺服也一样会差一点)。
    SOLVE_BUDGET_S = 5.0
    # 一轮 update() 里**所有**逆解加起来的上限, 按**仿真时间**折算:
    # 每推进 1ms 仿真时间, 允许花 IK_BUDGET_RATIO ms 墙钟解逆解。
    # 用固定墙钟数不行 —— 服务端每 2ms 一轮、离线回放每 10ms 一轮, 固定值时
    # 两种频率下"解了多少初值 / 走了多少仿真时间"差 5 倍, 结果一个 9/9 一个 7/9。
    IK_BUDGET_RATIO = 1000.0
    ROUND_BUDGET_S = 5.0       # 兜底上限 (单轮最多这么多秒)

    def _solve_with_pool(self, tp, tq, wrot, iters, seeds, offset=0):
        """并行评估原版单秒预算内能扫到的初值, 取最优后再做姿态精修。

        初值按调用顺序固定了各自的随机重启序列, 所以同一初值在进程池里
        得到的结果是确定的。调用方只传入原版在 1s 预算内能扫到的前 22 个
        初值; 每个初值原本约 48ms, 8 核并行后整步从约 1s 降到约 0.2s。
        结果写回热初值, 并用偏重姿态的目标精修, 保持后续笛卡尔对位的精度。
        """
        global _IK_POOL, _IK_WORKER_KIN
        best_q, best_e, best_score = None, None, float("inf")
        last_idx = offset - 1
        try:
            for start in range(0, len(seeds), _IK_POOL._processes):
                batch = list(enumerate(seeds, start=offset))[start:start + _IK_POOL._processes]
                tasks = [(i, tp, tq, s, wrot, iters) for i, s in batch]
                results = _IK_POOL.map(_ik_worker, tasks, chunksize=1)
                for idx, q, e in results:
                    last_idx = idx
                    margin = np.minimum(q - self.lo, self.hi - q)
                    penalty = float(np.maximum(0.0, self.LIMIT_MARGIN - margin).sum())
                    score = float(np.linalg.norm(e[:3]) + self.ROT_TO_M * np.linalg.norm(e[3:])
                                  + self.LIMIT_TO_M * penalty)
                    if score < best_score:
                        best_q, best_e, best_score = q, e, score
                # 前 22 个初值是旧版一秒预算内通常能覆盖的集合, 先只算这一组。
                # 只要这组解的位置已到 10mm、姿态误差已在 0.14rad 内, 就足够
                # 所有 MoveArm 使用 (最紧的 rtol 也是 0.15), 后续闭环对位会再
                # 精修, 不能为了多榨 0.03rad 姿态把余下 24 个初值也扫一遍 ——
                # 实测那会把每个航点的阻塞从 ~0.23s 拖到 ~0.43s, 单次抓取
                # 多等数秒且让实时画面一顿一顿。只有这一组确实不好时才回退扫全表,
                # 防止把半成品误报成"不可达" (曾出现 26mm/0.13rad 的假不可达)。
                if (start + _IK_POOL._processes >= 22 and best_e is not None
                        and np.linalg.norm(best_e[:3]) <= 0.010
                        and np.linalg.norm(best_e[3:]) <= 0.14):
                    break
        except Exception as exc:           # noqa: BLE001
            log.warning("IK 进程池调用失败, 回退串行: %s", exc)
            try:
                _IK_POOL.terminate()
            except Exception:
                pass
            _IK_POOL = None
            _IK_WORKER_KIN = None
            self.rng = np.random.default_rng(0)
            return None
        # 并行评估的结果通常位置已经很好, 但姿态可能停在 0.03~0.06rad。
        # 原版串行路径在扫完/截断后会做一次姿态精修; 这里补上同一关,
        # 否则掌腔到指尖的方向偏几度, 后续下探会把物体推走。
        if (best_q is not None and np.linalg.norm(best_e[3:]) > 3e-2):
            q2, e2 = self._solve_one(tp, tq, best_q, max(wrot, 4.0), 250)
            if (np.linalg.norm(e2[:3]) <= max(np.linalg.norm(best_e[:3]), 0.012)
                    and np.linalg.norm(e2[3:]) < np.linalg.norm(best_e[3:])):
                best_q, best_e = q2, e2
        self.last_seed_index = last_idx + 1
        # 这一组候选已全部评估并精修完, 把其中的全局最优解记为热初值;
        # 若跳过该更新, 后续航点会精度漂移 (实测出现对位/不可达失败)。
        self._last_q = best_q
        self.scan_complete = True
        self.last_truncated = False
        return best_q, float(np.linalg.norm(best_e[:3])), float(np.linalg.norm(best_e[3:]))

    def solve(self, tp, tq, wrot: float = 0.5, iters: int = 300,
              budget_s: float | None = None, seeds: list | None = None,
              seed_start: int = 0):
        """返回 (q, pos_err_m, rot_err_rad). 多初值取最优, 位置优先.

        budget_s:   本次求解的墙钟预算; 超了就返回目前最好的解。
        seeds:      初值表; 分帧续解时由调用方**固定住**传进来 —— 默认表里
                    头两项是"当前构型/上次的解", 每解一次就变, 游标就对不上了。
        seed_start: 从第几个初值开始扫 (配合 last_seed_index 做"分帧续解":
                    每帧只花小几十毫秒, 没解好下一帧接着扫, 既不卡帧也不掉精度)。
        """
        tp = np.asarray(tp, dtype=float)
        tq = np.asarray(tq, dtype=float)
        now = time.perf_counter()
        deadline = now + (self.SOLVE_BUDGET_S if budget_s is None else budget_s)
        if self.round_deadline is not None:
            deadline = min(deadline, self.round_deadline)
            if deadline <= now:
                deadline = now + 1e-4    # 本轮额度用光: 不再扫, 下一帧接着来
        # 初值按"离当前构型近"排序: 关节空间插值走的是首解到目标的直线,
        # 若解出来的构型和当前差很远, 插值路径会在笛卡尔空间里扫一大圈
        # (实测会从物体上方扫过去把物体撞倒)。先试当前构型, 收敛就停。
        if seeds is None:
            seeds = self.default_seeds()
        if _IK_POOL is not None and seed_start == 0 and len(seeds) > 0:
            # 原版 1s 预算下实际通常扫到约前22个初值。并行使这部分在约0.15s
            # 内算完; 只有这组仍明显没解好时才继续评估余下初值作为可靠回退。
            parallel = self._solve_with_pool(tp, tq, wrot, iters, seeds)
            if parallel is not None:
                return parallel
        best_q, best_e, best_score = None, None, float("inf")
        self.last_seed_index = len(seeds)
        self.scan_complete = True
        if seed_start >= len(seeds):
            # 游标已经越过表尾 (上一轮扫完了): 拿当前构型评估一个结果交差,
            # 让调用方看到真实的误差, 而不是拿到 None 崩掉
            best_q = np.clip(self.d.qpos[:ARM_DOF].copy(), self.lo, self.hi)
            best_e = self._err(best_q, tp, tq, wrot)
            self.last_truncated = False
            return best_q, float(np.linalg.norm(best_e[:3])), float(np.linalg.norm(best_e[3:]))
        for i in range(seed_start, len(seeds)):
            if time.perf_counter() > deadline:
                # 预算到点: **不能**把当前这个初值算作已扫 —— 它一次迭代都还没跑。
                # 记成已扫的话, 接着解时就会跳过它, 等于白扔一个初值 (实测连着
                # 几个预算耗尽的帧, 整张初值表被"扫"完却一个都没真解, 抓取直接抓空)
                self.last_seed_index = i
                self.scan_complete = False
                break
            seed = seeds[i]
            q, e = self._solve_one(tp, tq, seed, wrot, iters, deadline)
            self.last_seed_index = i + 1     # 这个初值解完了 (哪怕只解了一半)
            margin = np.minimum(q - self.lo, self.hi - q)
            penalty = float(np.maximum(0.0, self.LIMIT_MARGIN - margin).sum())
            score = float(np.linalg.norm(e[:3]) + self.ROT_TO_M * np.linalg.norm(e[3:])
                          + self.LIMIT_TO_M * penalty)
            if score < best_score:
                best_q, best_e, best_score = q, e, score
            if np.linalg.norm(e[:3]) < 6e-3 and np.linalg.norm(e[3:]) < 2.5e-2:
                break            # 够用就停 (MoveArm 的可达判据是 22mm/0.30rad)

        # 姿态精修: 多初值搜索偏向"位置准", 有时会交出一个位置很准但姿态差
        # 0.1rad 以上的解 —— 手掌姿态差 7°, 指尖就偏出 1cm, 直接从物体旁边
        # 擦过去。这里从上一步的解出发, 用偏重姿态的目标再迭代一轮, 位置只要
        # 不退化就采纳。
        if (best_q is not None and np.linalg.norm(best_e[3:]) > 3e-2
                and time.perf_counter() < deadline):
            q2, e2 = self._solve_one(tp, tq, best_q, max(wrot, 4.0), 250, deadline)
            if (np.linalg.norm(e2[:3]) <= max(np.linalg.norm(best_e[:3]), 0.012)
                    and np.linalg.norm(e2[3:]) < np.linalg.norm(best_e[3:])):
                best_q, best_e = q2, e2
        # 只有"扫完整张表"的结果才配当下一步的热初值: 截断交回来的解往往只是
        # 半收敛的, 拿它当首初值会把后面每一步都带偏 (实测会一路偏到"不可达")
        if self.scan_complete:
            self._last_q = best_q
        # 这次是被预算截断的吗? (MoveArm 据此决定要不要下一帧接着解)
        self.last_truncated = time.perf_counter() >= deadline - 1e-9
        return best_q, float(np.linalg.norm(best_e[:3])), float(np.linalg.norm(best_e[3:]))

    _last_q: np.ndarray | None = None
    last_truncated = False                # 上次 solve() 是否被预算截断
    last_seed_index = 0                   # 上次扫到第几个初值 (分帧续解用)
    round_deadline: float | None = None   # 本轮 update() 的逆解总截止时刻
    scan_complete = True                  # 上次 solve() 是否把初值表扫完了

    def _solve_one(self, tp, tq, seed, wrot, iters, deadline=None):
        q = np.clip(np.array(seed, dtype=float), self.lo, self.hi)
        e = self._err(q, tp, tq, wrot)
        cost = float(e @ e)
        best_q, best_cost = q.copy(), cost
        lam, stall = 0.08, 0
        for _iter in range(iters):
            if deadline is not None and (_iter & 7) == 0 and time.perf_counter() > deadline:
                break            # 预算到了, 交回这一轮迄今为止最好的解
            # 线搜索里只跑了 mj_kinematics, 这里补上 mj_comPos 让 cdof 与当前 q 一致
            mujoco.mj_comPos(self.m, self.kd)
            jacp, jacr = self._jacp, self._jacr
            mujoco.mj_jacBody(self.m, self.kd, jacp, jacr, self.hand)
            J = self._J
            J[:3, :] = jacp[:, :ARM_DOF]
            J[3:, :] = wrot * jacr[:, :ARM_DOF]
            A = self._A
            np.matmul(J, J.T, out=A)
            A[0, 0] += lam * lam; A[1, 1] += lam * lam; A[2, 2] += lam * lam
            A[3, 3] += lam * lam; A[4, 4] += lam * lam; A[5, 5] += lam * lam
            dq = J.T @ np.linalg.solve(A, e)
            n = float(np.linalg.norm(dq))
            if n > 0.3:
                dq *= 0.3 / n
            improved = False
            for alpha in (1.0, 0.5, 0.25, 0.1):
                qn = np.clip(q + alpha * dq, self.lo, self.hi)
                en = self._err_kin_only(qn, tp, tq, wrot)
                cn = float(en @ en)
                if cn < cost - 1e-12:
                    q, e, cost, improved = qn, en, cn, True
                    break
            if improved:
                if cost < best_cost:
                    best_q, best_cost = q.copy(), cost
                lam, stall = max(lam * 0.7, 0.02), 0
            else:
                lam = min(lam * 2, 5.0)
                stall += 1
                if stall > 20:
                    q = np.clip(best_q + self.rng.uniform(-0.8, 0.8, ARM_DOF), self.lo, self.hi)
                    e = self._err(q, tp, tq, wrot)
                    cost, lam, stall = float(e @ e), 0.08, 0
            if np.linalg.norm(e[:3]) < 5e-4 and np.linalg.norm(e[3:]) < 5e-3:
                return q, e
        return best_q, self._err(best_q, tp, tq, wrot)

    @staticmethod
    def grasp_frame(theta: float) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
        """平抓坐标系: 返回 (quat, ez, ex).

        ez = 指尖方向 (水平, 朝 theta 方位), ex = 掌面法线 (竖直朝下).

        对应真机 catch_with_linker_hand_flat.py 的"水平包络抓取": 末端换成灵巧手
        后不能用指尖朝下的垂直姿态, 而是 J5/J6 按示教钉死、**掌面放平 (平行桌面)**,
        手从侧面水平过去, 把物体包在掌腔里再合拢。
        """
        ex = np.array([0.0, 0.0, -1.0])
        ez = np.array([math.cos(theta), math.sin(theta), 0.0])
        ey = np.cross(ez, ex)
        quat = np.zeros(4)
        mujoco.mju_mat2Quat(quat, np.column_stack([ex, ey, ez]).flatten())
        return quat, ez, ex

    @staticmethod
    def heading_for(p_obj) -> float:
        """平抓朝向 = 抓取点方位角 + 示教偏移 (与真机同一套规则)."""
        p = np.asarray(p_obj, dtype=float)
        return math.atan2(p[1], p[0]) + math.radians(HEADING_OFFSET_DEG)

    def grasp_offset(self, obj: str | None = None) -> tuple[float, float]:
        """该物体的抓取点 (沿指尖 A, 沿掌面法线 B)."""
        if obj and obj in OBJECTS and "grasp" in OBJECTS[obj]:
            return OBJECTS[obj]["grasp"]
        return A_FINGER, B_PALM

    def hand_for_object(self, p_obj, lift: float = 0.0, grasp_up: float | None = None,
                        obj: str | None = None):
        """由物体位置反解手基座目标位姿 (掌面放平的平抓姿态).

        lift:     世界系 +Z 抬高 (接近点/转移点用)
        grasp_up: 抓取接触点相对物体中心抬高多少, 默认 GRASP_UP;
                  放置时传 0 —— 那时要把物体放到静置高度, 不该再抬高。
        """
        p = np.asarray(p_obj, dtype=float)
        quat, ez, ex = self.grasp_frame(self.heading_for(p))
        up = GRASP_UP if grasp_up is None else grasp_up
        a, b = self.grasp_offset(obj)
        grasp_pt = p + np.array([0.0, 0.0, lift + up])
        return grasp_pt - a * ez - b * ex, quat


# ── 运动步骤 ─────────────────────────────────────────────────────────────────
class MotionError(RuntimeError):
    """动作无法完成 (目标不可达 / 超时). 由 update() 捕获并置任务为 FAILED."""


class _Step:
    """状态机的一个阶段: tick() 返回 True 表示完成."""

    name = "step"

    def __init__(self, timeout: float = 15.0) -> None:
        self.timeout = timeout
        self.t0 = None

    def tick(self, ctl: "Manipulator", dt: float, nsteps: int) -> bool:
        raise NotImplementedError

    def expired(self, ctl: "Manipulator", dt: float) -> bool:
        if self.t0 is None:
            self.t0 = ctl.sim_time
        return (ctl.sim_time - self.t0) > self.timeout


class MoveArm(_Step):
    # 逆解分帧续解: 初值表约 50 个、一个初值 30ms —— 一帧解不完就下一帧**从
    # 断点接着扫**, 且"没扫完整张表就不采纳当前结果", 所以精度和不限时完全一致,
    # 只是这一步动作晚几十毫秒开始; 被限住的只有"单帧最多花多少墙钟时间解逆解"
    SOLVE_TRIES = 120
    SOLVE_BUDGET = 0.10         # 每帧给逆解的墙钟预算 (秒)

    """解 IK 并把臂插值到目标手基座位姿.

    位置执行器在腕部 (kp=10/40) 存在稳态误差: 单靠比例项, 关节会停在离目标
    0.03~0.07rad 的地方。这里对关节误差做慢积分 (抗饱和限幅 ±0.15rad) 补到
    指令上, 把稳态误差压到 <5mrad, 同时不改动官方 MJCF 的执行器参数。
    """

    # 积分补偿: 腕部 j5 (kp=10) 带手负重时稳态误差约 0.05rad, 补上它能让指令
    # 更贴近目标。但它本身是个慢极限环源 —— 实测静止时关节速度会维持在
    # 0.08~0.10rad/s (肉眼可见的轻微抖动)。落点精度现在由抓取后的笛卡尔闭环
    # 对位保证, 不依赖它, 所以默认关掉 (RATE=0)。要重新打开就把 RATE 调到 0.5。
    BIAS_LIMIT = 0.06
    BIAS_RATE = 0.0          # 1/s

    def __init__(self, pose_fn, tol: float = 0.010, rtol: float = 0.10,
                 timeout: float = 15.0, reach_tol: float = 0.022,
                 contact_stop_obj: str | None = None, soft: bool = False,
                 preset_q=None, plan_only: bool = False):
        super().__init__(timeout)
        self.pose_fn = pose_fn
        self.seed_list = None       # 本步固定的初值表
        self.seed_cursor = 0        # 已扫过的初值个数 (分帧续解)
        self.cand_i = 0             # 正在试第几个候选位姿
        self.tries = 0
        self.tol, self.rtol = tol, rtol
        self.reach_tol = reach_tol
        self.contact_stop_obj = contact_stop_obj
        # soft: 收尾动作 (撤离/抬起), 差一点没到位不算任务失败
        self.soft = soft
        self.q = None if preset_q is None else np.asarray(preset_q, dtype=float).copy()
        # plan_only: 只在后台解出目标构型, 不驱动机械臂; 用于笛卡尔直线
        # 轨迹一次性求终点, 求解期间物理与 HTTP 循环完全不停。
        self.plan_only = plan_only
        self._ik_thread = None
        self._ik_result = None
        self._ik_candidates = []
        self._ik_best = None

    SOLVE_BUDGET = 1.0         # 后台线程里单次求解的墙钟上限 (秒); 正常 30ms 就完

    def _launch_ik(self, ctl):
        """在后台线程启动一次完整求解; 物理循环只轮询, 不再等待进程池。"""
        tp, tq = self._ik_candidates[self.cand_i]
        self._ik_result = None

        def _work():
            try:
                self._ik_result = ("ok", ctl.kin.solve(tp, tq))
            except BaseException as exc:  # noqa: BLE001
                self._ik_result = ("error", exc)

        self._ik_thread = threading.Thread(target=_work, name="piper-ik-request", daemon=True)
        self._ik_thread.start()

    def tick(self, ctl, dt, nsteps):
        if self.q is None:
            if self._ik_thread is None:
                cands = self.pose_fn()
                if not isinstance(cands, list):
                    cands = [cands]
                self._ik_candidates = [(np.asarray(tp, dtype=float), np.asarray(tq, dtype=float))
                                       for tp, tq in cands]
                self.cand_i = 0
                self._ik_best = None
                if not self._ik_candidates:
                    raise MotionError("逆解没有任何候选位姿")
                self._launch_ik(ctl)
                return False
            if self._ik_thread.is_alive():
                return False
            outcome = self._ik_result
            self._ik_thread = None
            if not outcome:
                raise MotionError("逆解线程未返回结果")
            if outcome[0] == "error":
                raise MotionError(f"逆解失败: {outcome[1]}")
            q, pe, re = outcome[1]
            if self._ik_best is None or pe < self._ik_best[0]:
                self._ik_best = (pe, q, pe, re)
            if pe <= self.reach_tol and re <= self.rtol:
                self.q = np.asarray(q, dtype=float).copy()
            else:
                self.cand_i += 1
                if self.cand_i < len(self._ik_candidates):
                    self._launch_ik(ctl)
                    return False
                _, q_best, pe_best, re_best = self._ik_best
                if pe_best > self.reach_tol or re_best > self.rtol:
                    raise MotionError(
                        f"目标位姿不可达 (位置误差 {pe_best*1000:.0f}mm, 姿态误差 {re_best:.2f}rad): "
                        f"目标点应在臂的工作空间内")
                self.q = np.asarray(q_best, dtype=float).copy()
        if self.plan_only:
            return True
        # 运动执行统一交给 C2 轨迹: 五次多项式从静止平滑加速到限速、再平滑
        # 减速到目标, 不再是旧 slew 的“瞬间满速/瞬间刹停”。终点保持并等
        # 物理关节到位 (关键点), 但不再用恒速逐点追、逐点等 qvel<0.03。
        if not hasattr(self, "_trajectory"):
            self._trajectory = ArmTrajectory(
                [ctl.d.qpos[:ARM_DOF].copy(), self.q],
                tol=min(0.050, self.tol), vtol=0.03, soft=self.soft)
        return self._trajectory.tick(ctl, dt, nsteps)


class ArmTrajectory(_Step):
    """C2 连续关节轨迹: 一次走完多个路点，不在中间路点强制停稳.

    与旧实现的区别:
      * 位置指令不再用恒速 slew 逐点追赶、逐点等 qvel<0.03。旧方式每段都
        是速度方波，加速度在起停处近似冲激，而且一班要停十几次。
      * 两端用五次多项式 time scaling (v=a=0)；多个路点用零端斜率的夹持
        三次样条按关节弧长参数化，再复合同一个五次 time scaling。整条
        q(t) 在内部路点速度/加速度连续，起终点无加速度突变。
      * 先按最大关节速度和最大关节加速度预算求最短时长，再下发 q_ref(t)。
        中间路点只经过、不检查、不等待。

    终点仍是关键点: 参考轨迹走完后保持终点指令，等物理关节跟上再交给
    下一步 (或由调用方接着做闭环对位)。
    """

    def __init__(self, knots, speed=None, accel=None, tol=0.035,
                 vtol=0.03, soft=False):
        super().__init__(timeout=30.0)
        self.raw_knots = [np.asarray(q, dtype=float).copy() for q in knots]
        self.speed = speed
        self.accel = accel
        self.tol = tol
        self.vtol = vtol
        self.soft = soft
        self.started = False
        self.q_final = None
        self.T = 0.0

    @staticmethod
    def _quintic(tau):
        tau = float(np.clip(tau, 0.0, 1.0))
        s = tau * tau * tau * (10.0 + tau * (-15.0 + 6.0 * tau))
        ds = 30.0 * tau * tau * (1.0 - tau) * (1.0 - tau)
        dds = 60.0 * tau * (1.0 - tau) * (1.0 - 2.0 * tau)
        return s, ds, dds

    def _start(self, ctl):
        self.started = True
        self.t0 = ctl.sim_time
        qs = [np.asarray(ctl.d.qpos[:ARM_DOF], dtype=float).copy()]
        for q in self.raw_knots:
            q = np.asarray(q, dtype=float)
            if float(np.max(np.abs(q - qs[-1]))) > 1e-6:
                qs.append(q.copy())
        self.qs = qs
        self.q_final = qs[-1].copy()
        if self.speed is None:
            self.speed = ARM_VEL_CARRY if ctl.held else ARM_VEL
        if self.accel is None:
            self.accel = ARM_ACCEL_CARRY if ctl.held else ARM_ACCEL
        if len(qs) == 1:
            self.T = 0.0
            self.mode = "hold"
            self.timeout = 1.0
            return
        if len(qs) == 2:
            self.mode = "quintic"
            self.delta = qs[1] - qs[0]
            maxd = float(np.max(np.abs(self.delta)))
            # 10t^3-15t^4+6t^5 的 |s'|max=1.875, |s''|max=5.7735
            self.T = max(ARM_TRAJ_MIN_S, 1.875 * maxd / self.speed,
                         np.sqrt(5.7735 * maxd / self.accel))
            self.timeout = self.T + 3.0
            return
        # 多路点: q(u) 为零端斜率 C2 夹持样条；u 按关节空间弧长分布。
        deltas = np.diff(np.asarray(qs), axis=0)
        seg_dist = np.max(np.abs(deltas), axis=1)
        cum = np.concatenate(([0.0], np.cumsum(seg_dist)))
        self.u = cum / cum[-1]
        n = len(qs)
        self.h = np.diff(self.u)
        A = np.zeros((n - 2, n - 2))
        rhs = np.zeros((n - 2, ARM_DOF))
        for r, i in enumerate(range(1, n - 1)):
            hp, hn = self.h[i - 1], self.h[i]
            if r > 0:
                A[r, r - 1] = hn
            A[r, r] = 2.0 * (hp + hn)
            if r < n - 3:
                A[r, r + 1] = hp
            rhs[r] = 3.0 * ((hp / hn) * deltas[i] + (hn / hp) * deltas[i - 1])
        interior = np.linalg.solve(A, rhs)
        self.slopes = np.zeros((n, ARM_DOF))
        self.slopes[1:-1] = interior
        self.mode = "spline"
        # 先在单位总时长 T=1 下扫描 q_u/q_uu，直接得到所需最短时长。
        vcoef = 0.0
        acoef = 0.0
        for tau in np.linspace(0.0, 1.0, 401):
            s, ds, dds = self._quintic(tau)
            _, qu, quu = self._spline(s)
            v = np.abs(qu) * ds
            a = np.abs(quu) * ds * ds + np.abs(qu) * abs(dds)
            vcoef = max(vcoef, float(np.max(v)))
            acoef = max(acoef, float(np.max(a)))
        self.T = max(ARM_TRAJ_MIN_S, vcoef / self.speed,
                     np.sqrt(acoef / self.accel))
        self.timeout = self.T + 3.0

    def _spline(self, u):
        i = int(np.searchsorted(self.u, u, side="right") - 1)
        i = max(0, min(i, len(self.h) - 1))
        h = self.h[i]
        s = (u - self.u[i]) / h
        s = float(np.clip(s, 0.0, 1.0))
        s2, s3 = s * s, s * s * s
        q0, q1 = self.qs[i], self.qs[i + 1]
        m0, m1 = self.slopes[i], self.slopes[i + 1]
        q = ((2 * s3 - 3 * s2 + 1) * q0 + (s3 - 2 * s2 + s) * h * m0
             + (-2 * s3 + 3 * s2) * q1 + (s3 - s2) * h * m1)
        qu = ((6 * s2 - 6 * s) * q0 + (3 * s2 - 4 * s + 1) * h * m0
              + (-6 * s2 + 6 * s) * q1 + (3 * s2 - 2 * s) * h * m1) / h
        quu = ((12 * s - 6) * q0 + (6 * s - 4) * h * m0
               + (-12 * s + 6) * q1 + (6 * s - 2) * h * m1) / (h * h)
        return q, qu, quu

    def _reference(self, elapsed):
        if self.mode == "hold":
            return self.q_final.copy()
        if self.T <= 0.0:
            return self.q_final.copy()
        tau = float(np.clip(elapsed / self.T, 0.0, 1.0))
        s, _, _ = self._quintic(tau)
        if self.mode == "quintic":
            return self.qs[0] + self.delta * s
        q, _, _ = self._spline(s)
        return q

    def tick(self, ctl, dt, nsteps):
        if not self.started:
            self._start(ctl)
        elapsed = ctl.sim_time - self.t0
        qref = self._reference(elapsed)
        ctl.d.ctrl[:ARM_DOF] = np.clip(
            qref + ctl.arm_bias, ctl.kin.lo, ctl.kin.hi)
        if elapsed < self.T:
            return False
        qerr = float(np.max(np.abs(ctl.d.qpos[:ARM_DOF] - self.q_final)))
        verr = float(np.max(np.abs(ctl.d.qvel[:ARM_DOF])))
        if qerr <= self.tol and verr <= self.vtol:
            return True
        if self.expired(ctl, dt):
            if self.soft:
                log.warning("连续轨迹终点未完全到位 (关节残差 %.3frad), 忽略", qerr)
                return True
            raise MotionError(f"连续轨迹终点超时 (关节残差 {qerr:.3f}rad)")
        return False


class SetHand(_Step):
    def __init__(self, target, settle: float = 0.5, timeout: float = 6.0):
        super().__init__(timeout)
        self.target = list(target)
        self.settle = settle
        self.done_at = None

    def tick(self, ctl, dt, nsteps):
        ctl.slew_hand(self.target, nsteps)
        if np.abs(ctl.d.ctrl[6:12] - np.array(self.target)).max() < 1e-3:
            if self.done_at is None:
                self.done_at = ctl.sim_time
            if ctl.sim_time - self.done_at >= self.settle:
                return True
        if self.expired(ctl, dt):
            raise MotionError("手部动作超时")
        return False


class GoHome(_Step):
    """收尾回 home (真机脚本每轮结束同样 move_to_home).

    不回的话手会停在放置点旁边, 蹭着刚放下的物体 —— 实测会在物体上蹭出
    零点几到几毫米的穿模。收尾动作失败不算任务失败。
    """

    def __init__(self, timeout: float = 30.0):
        # 带物回程限速 0.14rad/s, 大角度回位可能超过15s; 旧超时会在手还没
        # 到 home、仍在运动时提前结束任务, 后续是否滑脱也未核验。
        super().__init__(timeout)

    def tick(self, ctl, dt, nsteps):
        if not hasattr(self, "_trajectory"):
            self._trajectory = ArmTrajectory(
                [ctl.d.qpos[:ARM_DOF].copy(), ctl.park_q.copy()],
                tol=0.050, vtol=0.03, soft=True)
        return self._trajectory.tick(ctl, dt, nsteps)


class CheckGrasp(_Step):
    """握拳后的"触觉判定" —— 对应真机 hand.check_grasped().

    真机看指腹触觉传感器的压力; 这里等价地看手指/拇指跟物体之间的接触点数和
    法向力合计。只看"物体中心离掌腔中心多远"会把"手指悬在物体外面 14mm"判成
    抓到了 —— 那正是画面里隔空吸东西的来源。

    两条判据都是硬判据 (抓不住就是失败, 跟真机 check_grasped() 返回 false
    一样): 物体得落在掌腔附近, 手指/拇指得真的压住它。
    """

    def __init__(self, obj: str, tol: float = 0.055,
                 min_contacts: int = GRASP_CONTACT_MIN, min_force: float = GRASP_FORCE_MIN):
        super().__init__(timeout=1.0)
        self.obj = obj
        self.tol = tol
        self.min_contacts = min_contacts
        self.min_force = min_force
        self.dist = 0.0
        self.contacts = 0
        self.force = 0.0

    def tick(self, ctl, dt, nsteps):
        self.contacts = ctl.object_hand_contacts(self.obj)
        self.dist = ctl.object_in_palm_distance(self.obj)
        self.force = ctl.object_hand_force(self.obj)
        if self.dist > self.tol:
            raise MotionError(
                f"握拳后物体不在掌腔 (偏离 {self.dist*1000:.0f}mm > {self.tol*1000:.0f}mm): "
                f"手没到抓取位")
        if self.contacts < self.min_contacts or self.force < self.min_force:
            raise MotionError(
                f"触觉判定没过: 手-物接触 {self.contacts} 点 (期望≥{self.min_contacts}), "
                f"法向力 {self.force:.2f}N (期望≥{self.min_force}N) —— 没夹住")
        log.info("触觉判定: 接触 %d 点, 法向力 %.2fN", self.contacts, self.force)
        return True


class VerifyLift(_Step):
    """提起后核对物体是否真的跟着手走 (看跟手程度, 不看绝对高度)."""

    def __init__(self, obj: str, min_rise: float = 0.015):
        super().__init__(timeout=1.0)
        self.obj = obj
        self.min_rise = min_rise
        self.rise = 0.0
        self.hand_rise = 0.0

    def tick(self, ctl, dt, nsteps):
        self.rise = ctl.object_rise(self.obj)
        self.hand_rise = ctl.hand_rise()
        return True


class Release(_Step):
    """松手: 只是把"手上拿着东西"的状态清掉.

    物体怎么落下去由物理决定 —— 张手之后它就压在指尖上, 手指一松开
    (0.1Nm 的小夹持力消失) 就自己落到台面上, 没有任何约束需要解除。
    """

    def __init__(self, obj: str):
        super().__init__(timeout=1.0)
        self.obj = obj

    def tick(self, ctl, dt, nsteps):
        ctl.held = None
        return True


# ── 主体 ─────────────────────────────────────────────────────────────────────
class Manipulator:
    """仿真进程内的抓取/放置后端. update() 由物理循环在持锁状态下调用."""

    def __init__(self, model: mujoco.MjModel, data: mujoco.MjData, lock) -> None:
        self.m, self.d, self.lock = model, data, lock
        self.kin = Kinematics(model, data)
        self.kin.round_deadline = None      # 每轮 update() 重设
        self.sim_time = 0.0
        self.tasks: dict[str, dict] = {}
        self._order: list[str] = []
        self._running: str | None = None
        self._steps = None
        self._step = None

        # 手部几何 (含所有手指连杆) → 用于接触判定
        hand_ids = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, HAND_BODY)}
        changed = True
        while changed:                              # 展开子树
            changed = False
            for b in range(model.nbody):
                if b not in hand_ids and model.body_parentid[b] in hand_ids:
                    hand_ids.add(b)
                    changed = True
        self.hand_bodies = hand_ids
        self.hand_geoms = {g for g in range(model.ngeom)
                           if model.geom_bodyid[g] in hand_ids}

        self.obj_body = {n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, n) for n in OBJECTS}
        self.obj_geom = {n: mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, n + "_geom") for n in OBJECTS}
        self.obj_jnt = {n: model.body_jntadr[bid] for n, bid in self.obj_body.items()}
        self.obj_dof = {n: model.jnt_dofadr[j] for n, j in self.obj_jnt.items()}
        # 放置区中心: 取模型默认位姿 (body 是 world 的直接子节点, body_pos 即世界坐标);
        # 不能用 data.xpos —— 构造时 mj_forward 还没跑过
        self.place_pos = {p: model.body_pos[
            mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, f"place_{p}")].copy()
            for p in PLACES}
        self.held: str | None = None       # 当前手上的物体 (手指摩擦夹持)

        self.park_q = model.key("home").qpos[:ARM_DOF].copy()
        # 臂位置执行器的稳态误差积分补偿 (跨 MoveArm 步骤延续, 见 MoveArm.tick)
        self.arm_bias = np.zeros(ARM_DOF)
        self._slew_budget = 0.0
        self._slew_budget_hand = 0.0

        # 台面高度: 放置时物体中心要落在 台面 + 物体半高, 否则会压进桌面,
        # 释放瞬间被求解器弹开 (圆柱 5cm 高, 按固定高度放会插进台面 1cm)
        table_bid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, "work_table")
        table_gid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_GEOM, "table_top")
        self.table_geom = table_gid
        self.table_z = float(model.body_pos[table_bid][2] + model.geom_size[table_gid][2])


    def object_half_height(self, obj: str) -> float:
        gid = self.obj_geom[obj]
        size = self.m.geom_size[gid]
        return float(size[2] if self.m.geom_type[gid] == mujoco.mjtGeom.mjGEOM_BOX else size[1])

    # ── 状态查询 ─────────────────────────────────────────────────────────────
    def object_pos(self, obj: str) -> np.ndarray:
        return self.d.xpos[self.obj_body[obj]].copy()

    def object_quat(self, obj: str) -> np.ndarray:
        return self.d.xquat[self.obj_body[obj]].copy()

    def object_hand_contacts(self, obj: str) -> int:
        g = self.obj_geom[obj]
        n = 0
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if (c.geom1 == g and c.geom2 in self.hand_geoms) or \
               (c.geom2 == g and c.geom1 in self.hand_geoms):
                n += 1
        return n

    def object_hand_force(self, obj: str) -> float:
        """手-物接触的法向力合计 (N) —— 触觉判定的"压力"来源.

        接触力要按接触坐标系取第 0 个分量 (法向), 不是力和向量的模:
        切向摩擦也算进去的话, 手指只是搭在物体上滑一下就能凑够阈值。
        """
        g = self.obj_geom[obj]
        total = 0.0
        buf = np.zeros(6)
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if (c.geom1 == g and c.geom2 in self.hand_geoms) or \
               (c.geom2 == g and c.geom1 in self.hand_geoms):
                mujoco.mj_contactForce(self.m, self.d, i, buf)
                total += abs(float(buf[0]))
        return total

    def object_on_table(self, obj: str) -> bool:
        """是否真的由台面支撑, 而不是仅凭 z 小于某个大阈值猜测.

        任务物体只在底面与 table_top 有活动接触时才算在桌上。被手夹着或
        卡在指间悬空时 z 仍可能小于 0.30m, 旧判据会把它们误报为 on_table。
        """
        g = self.obj_geom[obj]
        for i in range(self.d.ncon):
            c = self.d.contact[i]
            if (c.geom1 == g and c.geom2 == self.table_geom) or \
               (c.geom2 == g and c.geom1 == self.table_geom):
                return True
        # 刚 reset 完只调了 mj_forward 时, 圆柱恰好与台面相切可能还没有
        # 生成接触点 (第一步物理后才有)。用静置高度作无接触时的几何兜底;
        # 离台面超过 3mm 的悬空物不会命中。
        z = float(self.d.xpos[self.obj_body[obj]][2])
        return z - self.object_half_height(obj) <= self.table_z + 0.003

    def object_rise(self, obj: str) -> float:
        return float(self.d.xpos[self.obj_body[obj]][2] - self._lift_base.get(obj, 0.0))

    def hand_rise(self) -> float:
        return float(self.d.xpos[self.kin.hand][2] - self._lift_base.get("__hand__", 0.0))

    def _mark_lift_base(self, obj: str) -> None:
        self._lift_base = getattr(self, "_lift_base", {})
        self._lift_base[obj] = float(self.d.xpos[self.obj_body[obj]][2])
        self._lift_base["__hand__"] = float(self.d.xpos[self.kin.hand][2])

    def scene_objects(self) -> list[dict]:
        """桌面上有什么: 物体清单 (含位置/尺寸/是否被抓起)."""
        out = []
        for name, meta in OBJECTS.items():
            bid = self.obj_body[name]
            gid = self.obj_geom[name]
            gtype = int(self.m.geom_type[gid])
            size = [round(float(s), 4) for s in self.m.geom_size[gid]]
            out.append({
                "name": name,
                "label": meta["label_zh"],
                "color": meta["color"],
                "shape": meta["shape"],
                "position": [round(float(v), 4) for v in self.d.xpos[bid]],
                "quaternion": [round(float(v), 4) for v in self.d.xquat[bid]],
                "size_m": size,
                "on_table": self.object_on_table(name),
                "grasped": self.held == name,
                "geom_type": "box" if gtype == int(mujoco.mjtGeom.mjGEOM_BOX) else
                             "cylinder" if gtype == int(mujoco.mjtGeom.mjGEOM_CYLINDER) else "other",
            })
        return out

    def describe_table(self) -> str:
        """给 LLM 用的一句中文描述."""
        parts = []
        for o in self.scene_objects():
            loc = "已被抓起" if o["grasped"] else "在桌面上"
            parts.append(f"{o['label']}({o['name']}) {loc}, 位置 x={o['position'][0]:.2f} "
                         f"y={o['position'][1]:.2f} z={o['position'][2]:.2f}m")
        zones = ", ".join(f"{meta['label_zh']}={p}" for p, meta in PLACES.items())
        if not parts:
            return "桌面上没有任务物体。"
        return "桌面上有: " + "; ".join(parts) + f"。可放置区: {zones}。"

    # ── 运动原语 ─────────────────────────────────────────────────────────────
    def slew_arm(self, q_target: np.ndarray, nsteps: int) -> None:
        """按 ARM_VEL 限速把指令推向目标.

        限速用"本轮物理时间里还剩多少额度"算, 不是每个步骤各给一份: 一轮
        update() 里可能连着推进好几个瞬时完成的步骤 (航点很短时很常见),
        各给一份会让指令速度翻倍 —— 看上去就是机械臂一顿一顿地窜。
        """
        vel = ARM_VEL_CARRY if self.held else ARM_VEL
        budget = self._slew_budget
        step = min(budget, vel * self.m.opt.timestep * max(nsteps, 1))
        cur = self.d.ctrl[:ARM_DOF]
        delta = np.clip(q_target - cur, -step, step)
        self._slew_budget = max(0.0, budget - float(np.abs(delta).max()))
        self.d.ctrl[:ARM_DOF] = np.clip(cur + delta, self.kin.lo, self.kin.hi)

    def slew_hand(self, target, nsteps: int) -> None:
        step = min(self._slew_budget_hand,
                   HAND_VEL * self.m.opt.timestep * max(nsteps, 1))
        self._slew_budget_hand = max(0.0, self._slew_budget_hand - step)
        cur = self.d.ctrl[ARM_DOF:12]
        delta = np.clip(np.asarray(target) - cur, -step, step)
        self.d.ctrl[ARM_DOF:12] = cur + delta

    def arm_settled(self, q_target, tol: float, rtol: float, q_cmd=None) -> bool:
        """q_target = 期望的关节角; q_cmd = 实际下发的指令 (含积分补偿).

        判据只看"关节到位 + 基本停住": 指令项不再参与判定 —— 积分补偿持续
        微调指令, 要求 ctrl == cmd 会永远不满足。
        """
        qerr = float(np.abs(self.d.qpos[:ARM_DOF] - q_target).max())
        verr = float(np.abs(self.d.qvel[:ARM_DOF]).max())
        # verr 卡到 0.03: 放宽到 0.08 时会在"其实还在动"的时候就宣布到位,
        # 残余运动一直拖到下一步 (手指动作/下一步位移) 里去, 看起来就是抖。
        # 再收紧到 0.02 会让腕部在贴着关节限位时反复超时判失败, 得不偿失
        return qerr < tol and verr < 0.03

    # ── 抓持约束 ─────────────────────────────────────────────────────────────
    def object_in_palm_distance(self, obj: str) -> float:
        """物体中心到"它该在的掌腔位置"的距离.

        期望位置 = 手基座 + (B_PALM+GRASP_UP)*掌面法线 + A_FINGER*指尖方向
        (抓取点在物体中心上方 GRASP_UP, 物体中心比抓取点低这么多)。

        全部在 hand 基座坐标系里算: 指尖方向 = 局部 +Z, 掌面法线 = 局部 +X
        (见 scene.xml 中手指关节轴), 所以只需要把手基座位姿求逆, 不要先把
        grasp_frame 的世界向量再转一次。
        """
        inv = np.zeros(4)
        mujoco.mju_negQuat(inv, self.d.xquat[self.kin.hand])
        rel = np.zeros(3)
        mujoco.mju_rotVecQuat(rel, self.object_pos(obj) - self.d.xpos[self.kin.hand], inv)
        return float(np.linalg.norm(rel - np.array([B_PALM + GRASP_UP, 0.0, A_FINGER])))

    # ── 任务状态机 ───────────────────────────────────────────────────────────
    def start_pick(self, target: str) -> tuple[bool, str, str]:
        obj = resolve_object(target)
        if obj is None:
            return False, "", f"没有识别到物体 '{target}'. 桌面上有: " + \
                ", ".join(f"{m['label_zh']}({n})" for n, m in OBJECTS.items())
        if self._running:
            return False, "", f"已有任务在执行中 (run_id={self._running}), 请等它结束"
        return self._submit(self._pick_seq(obj, go_home=True), f"抓取{OBJECTS[obj]['label_zh']}")

    def start_place(self, location: str) -> tuple[bool, str, str]:
        if self.held is None:
            return False, "", "手上没有物体, 请先抓取"
        place = resolve_place(location)
        if place is None:
            return False, "", f"没有识别到放置位置 '{location}'. 支持: 左侧(left)/中间(center)/右侧(right)"
        if self._running:
            return False, "", f"已有任务在执行中 (run_id={self._running}), 请等它结束"
        obj = self.held
        return self._submit(self._place_seq(obj, place),
                            f"把{OBJECTS[obj]['label_zh']}放到{PLACES[place]['label_zh']}")

    def start_pick_and_place(self, target: str, location: str) -> tuple[bool, str, str]:
        obj = resolve_object(target)
        place = resolve_place(location)
        if obj is None:
            return False, "", f"没有识别到物体 '{target}'"
        if place is None:
            return False, "", f"没有识别到放置位置 '{location}'"
        if self._running:
            return False, "", f"已有任务在执行中 (run_id={self._running})"
        return self._submit(self._pick_and_place_seq(obj, place),
                            f"抓取{OBJECTS[obj]['label_zh']}并放到{PLACES[place]['label_zh']}")

    def _submit(self, gen, detail: str) -> tuple[bool, str, str]:
        run_id = uuid.uuid4().hex[:8]
        self.tasks[run_id] = {"state": "RUNNING", "detail": detail}
        self._order.append(run_id)
        self._running = run_id
        self._steps = gen
        self._step = None
        self.arm_bias = np.zeros(ARM_DOF)
        return True, run_id, detail

    def task_status(self, run_id: str = "") -> dict:
        rid = run_id or (self._order[-1] if self._order else "")
        if not rid or rid not in self.tasks:
            return {"known": False, "state": "UNKNOWN", "detail": "没有该任务", "run_id": rid}
        t = self.tasks[rid]
        return {"known": True, "state": t["state"], "detail": t["detail"], "run_id": rid}

    def cancel(self) -> dict:
        """立即中止当前任务并进入安全保持姿态.

        取消不是只丢掉 Python 生成器: 位置执行器会一直追最后下发的目标,
        所以还必须释放手指的闭合指令, 让被夹住的物体落回台面; 手臂不再
        下发新的轨迹点, 保持在当前指令姿态。任务状态明确返回给 skill。
        """
        rid = self._running
        if rid is None:
            return {"ok": True}
        self.tasks[rid].update(state="CANCELED", detail="已取消")
        # 停止生成器, 不再推进任何臂/手轨迹; 手掌主动张开释放夹持物。
        self.held = None
        self.d.ctrl[ARM_DOF:12] = HAND_OPEN
        self._slew_budget = 0.0
        self._slew_budget_hand = 0.0
        self.arm_bias = np.zeros(ARM_DOF)
        self._running, self._steps, self._step = None, None, None
        return {"ok": True, "state": "CANCELED", "run_id": rid}

    def reset_task_state(self, clear_history: bool = True) -> None:
        """清空当前运行态; 仿真复位时同时清空历史.

        以前只把 RUNNING 改成 CANCELED, 其余任务保留, 因此 /state 和
        task_status() 在复位后仍把上一轮的 FAILED/CANCELED 当成当前状态。
        复位是一次全新的开始, 不应带任何旧任务状态。
        """
        self.held = None
        self.arm_bias = np.zeros(ARM_DOF)
        self._running, self._steps, self._step = None, None, None
        self._lift_base = {}
        if clear_history:
            self.tasks.clear()
            self._order.clear()
        else:
            for rid in self._order:
                if self.tasks[rid]["state"] == "RUNNING":
                    self.tasks[rid].update(state="CANCELED", detail="仿真已复位")
        self.kin._last_q = None

    def _finish(self, state: str, detail: str) -> None:
        if self._running:
            self.tasks[self._running].update(state=state, detail=detail)
        if state != "SUCCEEDED":
            self.held = None
        self._running, self._steps, self._step = None, None, None

    # ── 动作序列 ─────────────────────────────────────────────────────────────
    def _cartesian_move(self, target_fn, n: int = 8, tol: float = 0.010,
                        timeout: float = 8.0, reach_tol: float = 0.026,
                        soft: bool = False, rtol: float = 0.30,
                        interpolate_joints: bool = True):
        """异步解出终点, 然后一条 C2 连续轨迹直达终点 (中间不停车).

        仍保留历史参数 n/timeout/interpolate_joints 供调用点兼容；具体
        时长由 ArmTrajectory 按当前负载对应的速度和加速度预算计算。
        """
        p_end, q_end = target_fn()
        planner = MoveArm(lambda: (p_end, q_end), timeout=timeout,
                          reach_tol=reach_tol, rtol=rtol, soft=soft, plan_only=True)
        yield planner
        q_end = planner.q
        q0 = self.d.qpos[:ARM_DOF].copy()
        yield ArmTrajectory([q0, q_end], tol=max(0.022, min(0.050, tol)),
                            vtol=0.03, soft=soft)

    def _pin_wrist(self, obj: str):
        """原地把腕部转到平抓朝向 (对应真机 arm.pin_wrist_in_place()).

        必须**先**转腕再平移: 平抓朝向跟 home 差了近 90°, 边平移边翻腕的话,
        张开的四指 (伸出 17cm) 会甩下来扫到台面或物体 —— 实测把物体推走 7cm
        甚至扫倒。
        """
        _, tq = self.kin.hand_for_object(self.object_pos(obj), obj=obj)
        # 关节容差松 (0.05): 位置伺服带着手部负载本来就到不了更准, 卡紧了只会
        # 超时判失败; 位置由后面的笛卡尔闭环保证。
        # soft: 真机 pin_wrist_in_place() 的返回值脚本也不检查 —— 定的成最好,
        # 定不成还有后面那条"带着平抓朝向走到抓取点"的笛卡尔移动兜着, 不该
        # 因此判任务失败 (home 是收平姿态时, 原地转腕本来就常常到不了位)。
        yield MoveArm(lambda q=tq: (self.d.xpos[self.kin.hand].copy(), q),
                      tol=0.050, timeout=10, reach_tol=0.030, rtol=0.30, soft=True)

    def _align_hand(self, pose_fn, rounds: int = 10, tol: float = 0.005,
                    joint_tol: float = 0.020, max_offset: float = 0.075,
                    max_residual: float = 0.008):
        """笛卡尔闭环: 把掌心的 XYZ 开到 pose_fn 给的名义抓取位.

        腕部 j5(kp=10) 带手负载时存在静差; 这里每轮把实测位置误差补到 IK
        目标上再走一遍。内环关节容差 0.020rad, 外环最多 10 轮; 仍未收敛就
        停止抓取, 不带着大误差下降。真正的姿态安全门在 _pick_seq 合指之前:
        用掌腔几何偏差检查, 偏离过大就拒绝合指, 避免四指把物体推走。
        """
        offset = np.zeros(3)
        tp, tq = pose_fn()
        tp = np.asarray(tp)
        err = tp - self.d.xpos[self.kin.hand]
        for _round in range(rounds):
            yield MoveArm(lambda p=tp + offset, q=tq: (p, q),
                          tol=joint_tol, timeout=6, reach_tol=0.022, rtol=0.16,
                          soft=True)
            err = tp - self.d.xpos[self.kin.hand]
            if float(np.linalg.norm(err)) < tol:
                break
            # 阻尼反馈: MoveArm 对目标微移的实际响应会放大 (实测约 2.2 倍),
            # 直接用整步 err 会正反馈振荡 (13.8→17.7→3.4→17.4mm)。半增益约
            # 抵消伺服/关节容差带来的过冲, 又不至于小到被静摩擦吞掉。
            offset = np.clip(offset + 0.5 * err, -max_offset, max_offset)
        residual = float(np.linalg.norm(err))
        log.info("align: 掌心位置残差 %.1fmm", residual * 1000)
        if residual > max_residual:
            raise MotionError(
                f"掌心闭环对位未收敛 (位置残余 {residual*1000:.1f}mm > "
                f"{max_residual*1000:.0f}mm), 为避免撞倒物体已停止抓取")

    def _pick_seq(self, obj: str, go_home: bool = True):
        """平抓抓取序列, 与真机 catch_with_linker_hand_flat.py 的 direct_down 一致:

          原地定腕 -> 张手 -> 平抓姿态到抓取点正上方 -> 垂直下降到抓取高度
          -> 掌心闭环对准 -> 握拳 -> 触觉判定 -> 原姿态垂直抬起 -> 核对是否跟手。

        全程掌面放平、不翻腕; 下降是垂直的 (direct_down), 不做水平滑入 ——
        水平滑入时拇指会侧向扫过把物体推走 (真机 2026-09-11 的结论)。

        go_home: 抓起后是否先高抬再回 home。单独 pick 与分步 pick+place
                 都回 home 并保持夹持；直接带着物体从抓取高度收臂曾扫倒
                 旁边的绿色长方体，所以回 home 前额外垂直抬高 8.5cm 留出
                 垂直净空。此前"不回 home、停在原地等 place"的尝试会让
                 夹持在下降/平移中滑脱（2026-12-17 隔离实测），已弃用。
        """
        # 方块/长方体在 0.022rad 内环阈值下即可稳定收敛；圆柱接触面小，
        # 放宽到 0.022 会在低位闭环中横跳并最终假报不可达，必须沿用 0.020。
        align_joint_tol = 0.020 if obj == "task_blue_cylinder" else 0.022
        yield from self._pin_wrist(obj)
        yield SetHand(HAND_OPEN, settle=0.3)
        # 接近点与抓取点分别异步逆解, 再用一条多节点 C2 轨迹连续通过两处:
        # 到物体上方时不刹停, 以剩余速度平滑进入垂直下探, 最后才在关键点
        # 抓取位停稳做闭环对位。此前先停下做一轮高位对位(最多十余轮), 再
        # 重新起步下降, 是抓取过程“一顿一顿”的主要来源; C2 轨迹到点精度
        # 已由连续时间积分保证, 低位再用一次闭环校正即可。
        q_before = self.d.qpos[:ARM_DOF].copy()
        approach = MoveArm(
            lambda: self.kin.hand_for_object(self.object_pos(obj), lift=APPROACH_LIFT, obj=obj),
            timeout=8, reach_tol=0.022, rtol=0.15, soft=True, plan_only=True)
        yield approach
        descent = MoveArm(
            lambda: self.kin.hand_for_object(self.object_pos(obj), obj=obj),
            timeout=8, reach_tol=0.018, rtol=0.18, soft=True, plan_only=True)
        yield descent
        yield ArmTrajectory([q_before, approach.q, descent.q],
                            tol=0.035, vtol=0.03, soft=True)
        yield from self._align_hand(
            lambda: self.kin.hand_for_object(self.object_pos(obj), obj=obj),
            joint_tol=align_joint_tol)
        # 位置到位不等于掌腔对准: 腕部姿态静差会让掌面倾斜, 中心只差几毫米时
        # 腔体几何偏差仍可能到 2~3cm; 此时合拢四指会不对称地推走甚至拖倒物体
        # (压力测试红方块被向 -x 拖 72mm 并倒下)。合指前按真实手基座位姿检查,
        # 偏差过大就拒绝合指, 保留物体原位并如实报失败。
        palm_error = self.object_in_palm_distance(obj)
        if palm_error > 0.020:
            yield self._fail(
                f"抓取失败: 合指前掌腔对位偏差 {palm_error*1000:.0f}mm > 20mm, "
                "为避免推走物体未合指")
            return
        # 握拳: 物体就立在台面上 (真机也是这样 hand.close_fist()), 不冻结它 ——
        # 手指被物体挡住会先把它推开几毫米再停住, 这跟真机一样; 冻住反而会让
        # 指尖顶着不动的物体越陷越深 (实测 3~5mm 穿模)。
        yield SetHand(HAND_CLOSED, settle=0.6)
        yield CheckGrasp(obj)
        self.held = obj                     # 提着东西走: 关节限速降到 ARM_VEL_CARRY
        self._mark_lift_base(obj)
        # 抬起是"沿当前姿态往上走", 姿态本来就对; rtol 放宽到 0.20rad ——
        # 台面外侧接近工作空间边界时逆解会差 0.1rad, 卡默认的 0.10 会误判不可达
        yield MoveArm(lambda: self.relative_pose(dz=APPROACH_LIFT),
                      tol=0.050, timeout=12, reach_tol=0.040, rtol=0.20)
        yield VerifyLift(obj)
        rise, hand_rise = self.object_rise(obj), self.hand_rise()
        if rise < max(0.010, hand_rise - 0.012):
            # 没跟手 = 真没夹住。跟真机一样判失败, 不做任何"补救吸附"
            yield self._fail(
                f"抓取失败: 物体没跟上来 (手上升 {hand_rise*1000:.0f}mm, "
                f"物体只上升 {rise*1000:.0f}mm, 掌腔偏差 "
                f"{self.object_in_palm_distance(obj)*1000:.0f}mm)")
            return
        if go_home:
            # 先原地再抬高撤离，拉大与台面/邻物的垂直距离后再收臂。只抬
            # APPROACH_LIFT(6cm) 就回 home 时，夹着的红方块会从绿长方体上方
            # 擦过并把它扫倒（2026-12-17 Web 重测实录）。带物限速保持
            # ARM_VEL_CARRY；额外抬升只改 Z、不改姿态，失败仅说明余量不足。
            yield MoveArm(lambda: self.relative_pose(dz=0.085),
                          tol=0.045, timeout=12, reach_tol=0.055, rtol=0.25, soft=True)
            yield GoHome()
            # 抬起瞬间还夹着不等于能一路端回 home: 回程中可能从指间滑脱,
            # 物体落回台面而 held 仍记着它, 旧逻辑会误报 SUCCEEDED。收尾后
            # 再按触觉/掌腔几何复核一次, 滑落必须如实判失败。
            contacts = self.object_hand_contacts(obj)
            force = self.object_hand_force(obj)
            dist = self.object_in_palm_distance(obj)
            if (contacts < GRASP_CONTACT_MIN or force < GRASP_FORCE_MIN
                    or self.object_on_table(obj)
                    or dist > 0.055):  # 与 CheckGrasp 默认掌腔容差一致
                yield self._fail(
                    f"抓取失败: 回 home 途中物体滑落 (手-物接触 {contacts} 点, "
                    f"法向力 {force:.2f}N, 掌腔偏差 {dist*1000:.0f}mm)")
                return
            log.info("搬运复核(回 home): 接触 %d 点, 法向力 %.2fN, 掌腔偏差 %.1fmm",
                     contacts, force, dist * 1000)
        yield self._done(f"已抓起{OBJECTS[obj]['label_zh']}")

    def _place_seq(self, obj: str, place: str):
        """保持平抓姿态转移到放置点上方 -> 下降 -> 张手 -> 抬起 (真机同样
        全程保持平抓, 避免翻转丢件)"""
        # 带物时关节限速只有 0.14rad/s, 去左侧/中间比右侧要跨更大的关节角;
        # 旧 timeout=6 会在第一段航点只走了一小半时误判"运动超时"并丢任务。
        # 圆柱与方块的抓取几何不同: 圆柱体在松手瞬间更容易被指尖带偏滚动,
        # 放置段仍逐航点求 IK 让手沿标定笛卡尔直线缓慢下降。
        # 搬运到放置区上方与下压落位同样串成一条连续 C2 轨迹, 中间悬停点
        # 不刹停; 到达落位这个关键点后再闭环微调、松手。
        q_before = self.d.qpos[:ARM_DOF].copy()
        above = MoveArm(
            lambda: self.kin.hand_for_object(self.place_pos[place], lift=PLACE_LIFT, obj=obj),
            timeout=25, reach_tol=0.090, rtol=0.25, soft=True, plan_only=True)
        yield above
        lower = MoveArm(
            lambda: self.kin.hand_for_object(self._place_target(place, obj), obj=obj),
            timeout=20, reach_tol=0.090, rtol=0.25, soft=True, plan_only=True)
        yield lower
        yield ArmTrajectory([q_before, above.q, lower.q],
                            tol=0.045, vtol=0.03, soft=True)
        for _ in range(8):
            # 闭环对位是"锦上添花": 腕部 j5 只有 kp=10, 贴近关节限位时稳态残差
            # 能到 0.04rad 拉不下来。此时落点通常已经很好, 差一点不该判任务失败
            # rtol 放宽: 放置区在台面外侧, 逆解姿态误差会到 0.1rad, 卡默认的
            # 0.10 会让"锦上添花"的对位步骤把整个任务判失败
            yield MoveArm(lambda: self._align_pose(obj, place),
                          tol=0.014, timeout=10, reach_tol=0.090, rtol=0.25, soft=True)
            # 残差已进入安全落点范围就提前结束后续重复微调；仍由松手后的
            # 台面支撑/XY/高度复核兜底，未真正落稳不会被判成功。
            if float(np.linalg.norm(
                    self.object_pos(obj) - self._place_target(place, obj))) <= PLACE_ALIGN_STOP_M:
                break
        # 张手让物体自己落到台面上 (真机也是 hand.open_palm()): 手指是往外
        # 转的, 只会松开、不会再把物体推走
        yield SetHand(HAND_OPEN, settle=0.5)
        yield Release(obj)
        # 松手后**先抬起再回 home** (真机 place 段的最后一步:
        # move_to_flat([place_x, place_y, place_z + place_raise_height]) 之后
        # 才 move_to_home)。少了这一抬, 手是从贴台面的位置直接折回 home 的,
        # 张开的拇指 (掌面下 6.5cm) 会把刚放下的物体扫倒 —— 实测圆柱被扫出
        # 10cm 并滚倒。
        yield MoveArm(
            lambda: self.kin.hand_for_object(self._place_target(place, obj),
                                             lift=PLACE_LIFT, obj=obj),
            tol=0.050, timeout=8, reach_tol=0.090, rtol=0.25, soft=True)
        yield GoHome()
        # 真实验收: 松手/抬离/收臂后物体必须确实由台面支撑, 且落在指定
        # 放置区附近、高度回到静置高度。以前只要流程走完就报成功, 物体
        # 若中途滑落或被指尖带倒仍然显示"已放到右侧"。
        pos = self.object_pos(obj)
        xy_err = float(np.linalg.norm(pos[:2] - self.place_pos[place][:2]))
        rest_z = self.table_z + self.object_half_height(obj)
        z_err = abs(float(pos[2]) - rest_z)
        on_table = self.object_on_table(obj)
        if not on_table or xy_err > 0.030 or z_err > 0.025:
            yield self._fail(
                f"放置失败: 物体未稳定落在{PLACES[place]['label_zh']}放置区 "
                f"(台面支撑={on_table}, XY 偏差 {xy_err*1000:.0f}mm, "
                f"高度偏差 {z_err*1000:.0f}mm, 位置 "
                f"x={pos[0]:.3f} y={pos[1]:.3f} z={pos[2]:.3f})")
            return
        log.info("放置复核(%s): 台面支撑=%s, XY 偏差 %.1fmm, 高度偏差 %.1fmm",
                 place, on_table, xy_err * 1000, z_err * 1000)
        yield self._done(f"已把{OBJECTS[obj]['label_zh']}放到{PLACES[place]['label_zh']}")

    def _pick_and_place_seq(self, obj: str, place: str):
        """抓取 → 放置 串成一个任务. 抓取阶段的终态由这里消费掉,
        成功才继续放置, 失败则整个任务判失败."""
        pick_result = None
        for step in self._pick_seq(obj, go_home=False):
            if isinstance(step, _Terminal):
                pick_result = step
                break
            yield step
        if pick_result is None or pick_result.state != "SUCCEEDED":
            yield pick_result or self._fail("抓取阶段未返回结果")
            return
        yield from self._place_seq(obj, place)

    def _place_target(self, place: str, obj: str | None = None) -> np.ndarray:
        """放置目标 = 放置区中心的 x/y + 物体静置时的高度."""
        t = self.place_pos[place].copy()
        # 松手高度 = 静置高度 + PLACE_CLEARANCE: 闭环对位在 z 上收敛不到那么细
        # (几毫米残差), 按静置高度释放会让物体底面落在台面**以下**, 被求解器
        # 一步弹开。余量又不能大 —— 9cm 高的圆柱从 15mm 落下会倒, 倒了滚出 6cm,
        # 所以取 6mm。
        t[2] = (self.table_z + (self.object_half_height(obj) if obj else 0.030)
                + PLACE_CLEARANCE)
        return t

    def _align_pose(self, obj: str, place: str, tol: float = 0.006):
        """闭环对位: 按物体当前位置与放置目标的偏差平移手 (物体跟着走).

        三个方向都要修。之前只修 x/y, 于是下压段 IK 允许的几厘米误差会把
        手压得太低 —— 释放时物体中心还在台面以下, 被台面顶回正位后, 掌面
        就陷进物体顶部 (实测 3mm 穿模)。修高度等于把物体放到正确高度再松手。
        """
        cur = self.object_pos(obj)
        err = self._place_target(place, obj) - cur
        # 单次修正限幅小一点、多修几次: 现在物体是**摩擦夹持**, 一次挪太多
        # 会在手里滑动, 反而越修越偏
        err = np.clip(err, -0.02, 0.02)
        if float(np.linalg.norm(err)) < tol:
            return self.relative_pose()
        return self.relative_pose(dx=float(err[0]), dy=float(err[1]), dz=float(err[2]))

    def relative_pose(self, dz: float = 0.0, dx: float = 0.0, dy: float = 0.0):
        """当前手位姿在世界系平移 (dz 向上), 姿态不变.

        提起/撤离用这个, 不要再用由物体反解的目标位姿 —— 抓取时接触即停
        会让手停在离名义抓取位几厘米的地方, 再按名义式反解会得到一个需要
        大幅横移的目标, 逆解残差反而把"提起"吃掉。
        """
        p = self.d.xpos[self.kin.hand] + np.array([dx, dy, dz])
        return p, self.d.xquat[self.kin.hand].copy()

    def _done(self, msg: str):
        return _Terminal("SUCCEEDED", msg)

    def _fail(self, msg: str):
        return _Terminal("FAILED", msg)

    # ── 物理循环回调 ─────────────────────────────────────────────────────────
    def update(self, nsteps: int, dt: float) -> None:
        """由 server.py 的物理循环每轮调用一次 (持锁, 已 step 完)."""
        self.sim_time = float(self.d.time)
        # 本轮逆解总预算 (见 Kinematics.ROUND_BUDGET_S): 一轮里可能连着推进
        # 几十个航点, 每个都解一次逆解的话, 单次 0.1s 也能叠成 1.5s
        self.kin.round_deadline = time.perf_counter() + min(
            self.kin.ROUND_BUDGET_S,
            self.kin.IK_BUDGET_RATIO * dt * max(nsteps, 1))
        # 本轮的限速额度, 由本轮所有步骤共享 (见 slew_arm)
        self._slew_budget = ARM_VEL * dt * max(nsteps, 1)
        self._slew_budget_hand = HAND_VEL * dt * max(nsteps, 1)
        if self._running is None or self._steps is None:
            return
        for _ in range(64):                    # 单轮内推进可瞬时完成的步骤
            # next(generator) 不仅取出下一个 Step, 也会继续执行 yield 之间的
            # 生成器代码 (yield from 的编排逻辑/闭环收敛检查), 那里同样可能
            # 抛出 MotionError。必须和 tick 一样在任务状态机内捕获, 否则会
            # 穿过 sim_loop 让整个仿真进程退出, 任务永远停在 RUNNING。
            try:
                if self._step is None:
                    try:
                        self._step = next(self._steps)
                    except StopIteration:
                        self._finish("SUCCEEDED", "完成")
                        return
                    if isinstance(self._step, _Terminal):
                        self._finish(self._step.state, self._step.msg)
                        return
                done = self._step.tick(self, dt, nsteps)
            except MotionError as e:
                log.warning("task motion failed: %s", e)
                self.held = None
                self._finish("FAILED", str(e))
                return
            except Exception as e:             # noqa: BLE001
                log.exception("task step failed")
                self.held = None
                self._finish("FAILED", f"内部错误: {e}")
                return
            if not done:
                return
            self._step = None


class _Terminal:
    def __init__(self, state: str, msg: str) -> None:
        self.state, self.msg = state, msg
