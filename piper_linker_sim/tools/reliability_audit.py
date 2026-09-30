"""仿真可靠性审计: 跑完整抓放矩阵, 逐帧量化三类问题.

  A. 穿模    —— 手部网格顶点压进物体体内多深 / 机械臂穿进台面
  B. 颤抖    —— 相邻控制周期之间执行器指令的跳变、关节速度的突变
  C. 浮空取物 —— 建立抓持时手部网格到物体表面的**实际间隙** (不是"离理论
     掌腔中心多远"那种间接判据, 那个之前把 14~23mm 的空隙误判成合格)

穿模按**几何判定**: 手部网格顶点压进物体体内多深。接触列表里查不到 ——
1mm 量级的接触压缩本身就是正常接触, 只有几何量能区分"指腹压扁"和"指节插进去"。

    ../.venv/bin/python tools/reliability_audit.py

退出码非 0 表示有指标超阈值。
"""
from __future__ import annotations

import sys

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
import manipulation as M  # noqa: E402


SCENE = str(SIM / 'scene.xml')

# 阈值
# 穿模只看**深度**, 不看顶点个数: 现在抓持是真实接触力压出来的 (指尖 2.5N),
# 指尖网格和物体表面本来就有一个 ~1mm 量级的接触压缩 (真机是橡胶指腹变形,
# 这里是 MuJoCo 的接触刚度 m_eff/timeconst²)。同样 1mm 深度, 切向擦过会带出
# 几千个顶点, 正着压只带出几百个 —— 顶点数在这个机制下没有判别力, 只作参考。
# 超过 2mm 就不是"指腹压扁", 而是刚性指节插进物体里了。
CLIP_DEPTH_MAX_MM = 2.0   # 最深穿透 (mm)
ARM_TABLE_PEN_MAX_MM = 3.0   # 机械臂对台面的最大穿透 (mm); MuJoCo 接触
                             # 本身有 1~2mm 柔性, 偶尔擦一下不算问题
CTRL_JUMP_MAX = 0.02      # 相邻采样点之间 |Δctrl| 上限 (rad); 限速下 10ms 最多走 0.012
QVEL_JUMP_MAX = 0.50      # 单次 |Δqvel| 上限. 正常加减速 0.16~0.32, 任务收尾时
                          # 偶发一次 0.47 (一次加速, 不是反复)
CHATTER_MAX = 4           # 抖动次数: 该静止时关节速度反复换向的次数. 单次加速不算,
                          # 真正"颤抖"是相邻采样反复换向, 这个计数会飙升。
                          # 计数门槛 0.05rad/s (≈3°/s): 实测合指瞬间臂会被带动
                          # 出 0.01~0.03rad/s 的停顿残余 (0.7~1.5°/s, 位置伺服 +
                          # 关节摩擦的黏滑噪声), 那不是颤抖, 计进去只会淹没真信号
HOLD_VEL_MAX = 0.15       # 手臂"该静止"时 |qvel| 上限. 实测噪声底: 中位 0.016,
                          # 95 分位 0.028, 偶发 0.13 (位置伺服 + 关节
                          # frictionloss=0.3 的黏滑微动; 0.5s 内关节角变化
                          # <0.011rad ≈ 0.6°, 肉眼不可见)。"持续颤抖"由
                          # CHATTER_MAX 判定, 这里只兜一次性的蠕动
GRASP_GAP_MAX_MM = 3.0    # 建立抓持时手部网格到物体表面的最大间隙. 指尖要
                          # 真的贴上去; 之前用"离掌腔中心多远"当判据, 把
                          # 14~23mm 的空隙判成了合格 (手指根本没碰到)
CHATTER_VEL = 0.05        # 抖动计数的速度门槛 (rad/s), 见 CHATTER_MAX 说明
GRASP_CONTACT_MIN = 3     # 建立抓持时手-物物理接触点个数下限
FLOAT_MM = 3.0            # 物体悬空判定: 未被抓且离台面超过这么多
HOME_TOL_RAD = 0.05       # 复位后 6 个关节相对 home 关键帧的最大偏差 (rad)


def hand_vertex_cloud(model):
    """手部所有网格 geom 的顶点 (去采样到 ~4000 个), 连同 geom id。"""
    hand_ids = {mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_BODY, M.HAND_BODY)}
    changed = True
    while changed:
        changed = False
        for b in range(model.nbody):
            if b not in hand_ids and model.body_parentid[b] in hand_ids:
                hand_ids.add(b)
                changed = True
    geoms = []
    total = 0
    for g in range(model.ngeom):
        if model.geom_bodyid[g] not in hand_ids:
            continue
        gid = model.geom_dataid[g]
        if model.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or gid < 0:
            continue
        n = model.mesh_vertnum[gid]
        geoms.append((g, model.mesh_vertadr[gid], n))
        total += n
    step = max(1, total // 4000)
    cloud = []
    for g, adr, n in geoms:
        idx = np.arange(adr, adr + n, step)
        cloud.append((g, idx))
    return cloud


def surface_gap_mm(d, model, cloud, obj_geom_id, half_hand_frame):
    """手部网格顶点到物体表面的最小距离 (mm); 负值 = 穿透。

    注意 half 要传"物体在 hand 基座坐标系里的半尺寸": 物体竖直时它的半高
    落在 hand 系的 x 轴, 不能直接用物体自身的局部半尺寸。
    """
    pc = d.geom_xpos[obj_geom_id]
    R = d.geom_xmat[obj_geom_id].reshape(3, 3)
    best = 9.0
    for g, idx in cloud:
        v = model.mesh_vert[idx]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        loc = (w - pc) @ R
        dd = np.abs(loc) - half_hand_frame
        inside = np.all(dd <= 0, axis=1)
        if inside.any():
            return -float((half_hand_frame - np.abs(loc[inside])).min()) * 1000
        best = min(best, float(np.linalg.norm(np.maximum(dd, 0.0), axis=1).min()))
    return best * 1000


def clip_metric(d, model, cloud, obj_geom_id):
    """手部网格顶点落在物体体内的情况 -> (个数, 最深穿透 mm).

    个数说明"面积", 深度说明"看得见看不见": 蹭进去 0.2mm 肉眼无感,
    捅进去 5mm 就是明显穿模。
    """
    gid = obj_geom_id
    half = model.geom_size[gid]
    p_obj = d.geom_xpos[gid]
    R_obj = d.geom_xmat[gid].reshape(3, 3)
    gtype = model.geom_type[gid]
    n = 0
    depth = 0.0
    for g, idx in cloud:
        v = model.mesh_vert[idx]
        w = v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g]
        loc = (w - p_obj) @ R_obj
        if gtype == mujoco.mjtGeom.mjGEOM_BOX:
            d_in = half - np.abs(loc)
            inside = np.all(d_in >= 0, axis=1)
            if inside.any():
                n += int(inside.sum())
                depth = max(depth, float(d_in[inside].min(axis=1).max()))
        else:                                   # cylinder: size = (r, half_len, _)
            r = np.hypot(loc[:, 0], loc[:, 1])
            d_in = np.stack([half[0] - r, half[1] - np.abs(loc[:, 2]),
                             np.full(len(loc), 9.9)], axis=1)
            inside = np.all(d_in >= 0, axis=1)
            if inside.any():
                n += int(inside.sum())
                depth = max(depth, float(d_in[inside].min(axis=1).max()))
    return n, depth * 1000


def run_case(model, cloud, target, place, sample_every=5):
    data = mujoco.MjData(model)
    man = M.Manipulator(model, data, None)
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)

    arm_bodies = set()
    for b in range(model.nbody):
        n = model.body(b).name
        if n and (n.startswith('link') or n in ('base_link',) or n.startswith('rh_') or n.startswith('adapter')):
            arm_bodies.add(n)
    obj_g = man.obj_geom[target]
    obj_b = man.obj_body[target]
    # surface_gap_mm 把顶点变换到**物体自身**坐标系, 所以用物体的局部半尺寸
    half_hf = np.array(model.geom_size[obj_g])
    rest_z = data.xpos[obj_b][2]
    table_z = man.table_z

    ok, rid, msg = man.start_pick_and_place(target, place)
    if not ok:
        return {'state': 'REJECT', 'detail': msg}

    stats = {
        'clip': 0, 'clip_depth': 0.0, 'ctrl_jump': 0.0, 'qvel_jump': 0.0, 'arm_pen': 0.0,
        'grasp_contacts': None, 'grasp_palm': None, 'float': 0,
        'min_obj_z_held': 9.9, 'steps': 0, 'ctrl_t': 0.0, 'qvel_t': 0.0,
        'hold_vel': 0.0, 'hold_t': 0.0, 'chatter': 0, 'last_dv': 0.0,
    }
    prev_ctrl = data.ctrl[:6].copy()
    prev_qvel = data.qvel[:6].copy()
    held_seen = False
    n = 10
    for it in range(9000):
        for _ in range(n):
            mujoco.mj_step(model, data)
        man.update(n, model.opt.timestep)
        stats['steps'] += 1

        # B. 颤抖
        dc = float(np.abs(data.ctrl[:6] - prev_ctrl).max())
        dv = float(np.abs(data.qvel[:6] - prev_qvel).max())
        if dc > stats['ctrl_jump']:
            stats['ctrl_jump'], stats['ctrl_t'] = dc, data.time
        if dv > stats['qvel_jump']:
            stats['qvel_jump'], stats['qvel_t'] = dv, data.time
        # 该静止的时候抖不抖: 步骤是 SetHand (只动手指) 或臂已判定到位时,
        # 关节速度应该接近 0。真"颤抖"会在这里冒出来, 而不是在运动段。
        step = man._step
        holding = isinstance(step, M.SetHand) or (
            isinstance(step, M.MoveArm) and step.q is not None
            and man.arm_settled(step.q, 0.05, 0.10))
        if holding:
            k = int(np.argmax(np.abs(data.qvel[:6])))
            v = float(data.qvel[k])
            if abs(v) > stats['hold_vel']:
                stats['hold_vel'], stats['hold_t'] = abs(v), data.time
            # 抖动计数: "该静止"时同一条关节的速度来回换向 = 真颤抖.
            # (运动段加速→减速本来就会换向, 所以只在 holding 里数)
            if abs(v) > CHATTER_VEL and abs(stats['last_dv']) > CHATTER_VEL \
                    and v * stats['last_dv'] < 0:
                stats['chatter'] += 1
            stats['last_dv'] = v if abs(v) > CHATTER_VEL else stats['last_dv']
        else:
            stats['last_dv'] = 0.0
        prev_ctrl = data.ctrl[:6].copy()
        prev_qvel = data.qvel[:6].copy()

        # A. 穿模 (每 sample_every 次采样一次, 够用且不至于太慢)
        if it % sample_every == 0:
            cnt, dep = clip_metric(data, model, cloud, obj_g)
            stats['clip'] = max(stats['clip'], cnt)
            stats['clip_depth'] = max(stats['clip_depth'], dep)
            for j in range(data.ncon):
                c = data.contact[j]
                g1 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom1)
                g2 = mujoco.mj_id2name(model, mujoco.mjtObj.mjOBJ_GEOM, c.geom2)
                if (g1 == 'table_top') != (g2 == 'table_top'):
                    other = c.geom2 if g1 == 'table_top' else c.geom1
                    body = model.body(model.geom_bodyid[other]).name
                    if body in arm_bodies:            # 机械臂本体压进台面
                        stats['arm_pen'] = max(stats['arm_pen'], -c.dist * 1000)

        # C. 浮空取物
        held = man.held == target
        if held and not held_seen:
            held_seen = True
            stats['grasp_contacts'] = man.object_hand_contacts(target)
            stats['grasp_palm'] = surface_gap_mm(data, model, cloud, obj_g, half_hf)
        z = float(data.xpos[obj_b][2])
        if held:
            stats['min_obj_z_held'] = min(stats['min_obj_z_held'], z)
        elif held_seen and z > table_z + 0.06:
            stats['float'] += 1        # 已经放开却还在半空

        if man._running is None:
            break

    st = man.task_status(rid)
    err_cm = float(np.linalg.norm((data.xpos[obj_b] - man.place_pos[place])[:2])) * 100
    stats.update(state=st['state'], detail=st['detail'][:40], err_cm=round(err_cm, 1),
                 t=round(data.time, 1))
    return stats


def check_reset(model) -> list[str]:
    """复位是否干净: 物体回初始位、臂回 home、抓手约束解除。"""
    problems = []
    data = mujoco.MjData(model)
    man = M.Manipulator(model, data, None)
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)
    spawn = {n: data.xpos[man.obj_body[n]].copy() for n in M.OBJECTS}

    man.start_pick('task_red_cube')
    held_once = False
    for _ in range(4000):
        for _ in range(10):
            mujoco.mj_step(model, data)
        man.update(10, model.opt.timestep)
        held_once = held_once or man.held is not None
        if man._running is None:
            break
    if not held_once:
        problems.append('取件阶段没有建立抓持, 复位检查无意义')
    table = man.table_z
    # 复位
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)
    for _ in range(300):
        mujoco.mj_step(model, data)
    for n, p0 in spawn.items():
        p = data.xpos[man.obj_body[n]]
        if float(np.linalg.norm(p - p0)) > 0.01:
            problems.append(f'{n} 复位后偏离初始位 {np.linalg.norm(p-p0)*1000:.0f}mm')
    if man.held is not None:
        problems.append('复位后仍挂着抓持状态')
    # home 关键帧现在是六关节全 0 (与真机 piper_ctrl_by_sdk.move_to_home 一致),
    # 所以直接和关键帧比, 不再写死某个位姿.
    home_q = model.key('home').qpos[:6]
    drift = np.abs(np.asarray(data.qpos[:6]) - home_q)
    if float(drift.max()) > HOME_TOL_RAD:
        problems.append('复位后机械臂偏离 home %.3f rad (joint%d)'
                        % (float(drift.max()), int(drift.argmax()) + 1))
    return problems


def main() -> int:
    model = mujoco.MjModel.from_xml_path(SCENE)
    cloud = hand_vertex_cloud(model)
    reset_problems = check_reset(model)
    print('复位检查: ' + ('OK' if not reset_problems else '; '.join(reset_problems)))
    print(f'手部网格采样点: {sum(len(i) for _, i in cloud)}')

    bad = []
    print('\n%-20s %-7s %-9s %6s %8s %9s %9s %6s %7s %6s %8s  %s' % (
        '任务', '状态', '落点cm', '穿模', 'ctrl跳变', 'qvel跳变', '臂穿台mm',
        '抓持接触', '掌腔mm', '悬空', '静止qvel', '备注'))
    for target in M.OBJECTS:
        for place in M.PLACES:
            r = run_case(model, cloud, target, place)
            if r['state'] == 'REJECT':
                print('%-20s REJECT %s' % (target, r['detail'])); continue
            flags = []
            if r['clip_depth'] > CLIP_DEPTH_MAX_MM:
                flags.append('穿模%.1fmm' % r['clip_depth'])
            if r['ctrl_jump'] > CTRL_JUMP_MAX: flags.append('指令跳变')
            if r['qvel_jump'] > QVEL_JUMP_MAX: flags.append('速度跳变')
            if r['chatter'] > CHATTER_MAX: flags.append('反复抖动%d' % r['chatter'])
            if r['hold_vel'] > HOLD_VEL_MAX: flags.append('静止抖动')
            if r['arm_pen'] > ARM_TABLE_PEN_MAX_MM: flags.append('臂穿台')
            if r['grasp_palm'] is None or r['grasp_palm'] > GRASP_GAP_MAX_MM:
                flags.append('抓空(间隙%.1fmm)' % (r['grasp_palm'] or -1))
            if (r['grasp_contacts'] or 0) < GRASP_CONTACT_MIN:
                flags.append('接触少(%d)' % (r['grasp_contacts'] or 0))
            if r['float']: flags.append('悬空')
            if r['state'] != 'SUCCEEDED': flags.append('任务失败')
            if flags: bad.append((target, place, flags))
            print('%-20s %-7s %-9s %6.2f %8.3f %9.3f %9.1f %6s %7.1f %6d %8.3f  %s' % (
                target[:20], r['state'][:7], r['err_cm'], r['clip_depth'], r['ctrl_jump'],
                r['qvel_jump'], r['arm_pen'], r['grasp_contacts'],
                r['grasp_palm'] if r['grasp_palm'] is not None else -1,
                r['float'], r['hold_vel'], ' '.join(flags) if flags else '抖动计数%d' % r['chatter']))
            if flags:
                print('    └ ctrl 跳变在 t=%.1fs, qvel 跳变在 t=%.1fs' % (r['ctrl_t'], r['qvel_t']))

    print('\n阈值: 穿模深度>%.1fmm / ctrl跳变>%.3f / qvel跳变>%.2f / 臂穿台>%.0fmm / 掌腔偏差>%.0fmm / 静止qvel>%.2f'
          % (CLIP_DEPTH_MAX_MM, CTRL_JUMP_MAX, QVEL_JUMP_MAX, ARM_TABLE_PEN_MAX_MM,
             GRASP_GAP_MAX_MM, HOLD_VEL_MAX))
    print('      穿模判据: 穿透深度>%.1fmm (顶点个数只作参考); 抓取判据: 指尖间隙<%.1fmm 且 接触点>=%d'
          % (CLIP_DEPTH_MAX_MM, GRASP_GAP_MAX_MM, GRASP_CONTACT_MIN))
    if bad:
        print('\n有问题的组合:')
        for t, p, f in bad:
            print('  %s -> %s : %s' % (t, p, ', '.join(f)))
        return 1
    print('\n全部通过')
    return 0


if __name__ == '__main__':
    sys.exit(main())
