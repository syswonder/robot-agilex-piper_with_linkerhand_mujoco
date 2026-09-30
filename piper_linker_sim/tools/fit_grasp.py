"""定抓取点: 物体在掌腔里该放哪儿 —— 用**自由握拳**的手部网格云算干涉量.

判据不是"不穿模就行", 也不是"刚好贴上": 刚贴上 = 夹持力 0, 提不起来物体。
要的是"手指若不受阻, 会插进物体表面 d 毫米" —— 这个 d (干涉量) 就是伺服压出来
的夹持力来源。d 取 2~4mm: 力够 (kp=20 时约 3~6N)、又不会把物体顶飞。

    ../.venv/bin/python tools/fit_grasp.py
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
KP, FR = 20.0, 10.0
# 真机 close_fist() = O6 官方握拳 (与 server.py 页面"握拳"预设同一组)
CLOSE = [float(v) for v in sys.argv[1:7]] or [1.30, 0.58, 1.60, 1.60, 1.60, 1.60]
DETAIL_A = float(sys.argv[7]) if len(sys.argv) > 7 else 0.100
DETAIL_B = float(sys.argv[8]) if len(sys.argv) > 8 else 0.085


def hand_cloud_local(m, d):
    """握拳姿态下手部全部网格顶点 (手基座坐标系) + 每个点的 body 名."""
    ids = {mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, M.HAND_BODY)}
    changed = True
    while changed:
        changed = False
        for b in range(m.nbody):
            if b not in ids and m.body_parentid[b] in ids:
                ids.add(b)
                changed = True
    hb = mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, M.HAND_BODY)
    pts, names = [], []
    for g in range(m.ngeom):
        gid = m.geom_dataid[g]
        if m.geom_bodyid[g] not in ids or m.geom_type[g] != mujoco.mjtGeom.mjGEOM_MESH or gid < 0:
            continue
        v = m.mesh_vert[m.mesh_vertadr[gid]:m.mesh_vertadr[gid] + m.mesh_vertnum[gid]]
        pts.append(v @ d.geom_xmat[g].reshape(3, 3).T + d.geom_xpos[g])
        names += [m.body(m.geom_bodyid[g]).name] * len(v)
    P = np.vstack(pts)
    R = d.xmat[hb].reshape(3, 3)
    return (P - d.xpos[hb]) @ R, np.array(names)


def depth_mm(P, center, half, gtype):
    """每个顶点在物体内的深度 (mm), 负值 = 在体外多远. 只算"若不受阻"的几何."""
    loc = P - center
    if gtype == mujoco.mjtGeom.mjGEOM_BOX:
        return np.min(half - np.abs(loc), axis=1) * 1000
    r = np.hypot(loc[:, 0], loc[:, 1])
    return np.minimum(half[0] - r, half[1] - np.abs(loc[:, 2])) * 1000


def posed_cloud(m, d, hand_ctrl):
    """把手指开到指定角度, 返回 (顶点云(手基座系), body 名数组)."""
    mujoco.mj_resetData(m, d)
    d.qpos[:6] = m.key('home').qpos[:6]
    d.ctrl[:6] = m.key('home').qpos[:6]
    d.ctrl[6:12] = np.array(hand_ctrl)
    for _ in range(3000):
        mujoco.mj_step(m, d)
    return hand_cloud_local(m, d)


def thumb_scan() -> int:
    """扫拇指两个关节: 哪个角度能把拇指送到物体近侧 (跟四指对捏)."""
    m = mujoco.MjModel.from_xml_path(SCENE)
    m.actuator_gainprm[6:12, 0] = KP
    m.actuator_biasprm[6:12, 1] = -KP
    m.actuator_forcerange[6:12] = [-FR, FR]
    d = mujoco.MjData(m)
    man = M.Manipulator(m, d, None)
    gid = man.obj_geom['task_red_cube']
    size = m.geom_size[gid].copy()
    half = np.array([size[2], size[0], size[1]])
    fingers = M.HAND_CLOSED[2:]
    A, B = 0.100, 0.090
    print('四指闭合 %s, 物体在 hand 系 (%0.3f, 0, %0.3f), 半尺寸 %s'
          % (fingers, B, A, np.round(half, 4)))
    print('%-8s' % 'yaw\\pitch' + ''.join('%14s' % ('%.2f' % p) for p in np.arange(0.0, 0.581, 0.1)))
    for yaw in np.arange(0.0, 1.361, 0.2):
        row = []
        for pitch in np.arange(0.0, 0.581, 0.1):
            P, names = posed_cloud(m, d, [yaw, pitch] + list(fingers))
            dep = depth_mm(P, np.array([B, 0.0, A]), half, m.geom_type[gid])
            tm = names == 'rh_thumb_distal'
            deepest, closest = dep[tm].max(), dep[tm].max()
            # 拇指尖在物体近侧还是远侧 (物体 y 半宽只有 15mm)
            tip_y = P[tm][np.argmax(dep[tm])][1]
            row.append('%6.1f/%+5.1f' % (deepest, tip_y * 1000))
        print('%-8.2f' % yaw + ''.join('%14s' % c for c in row))
    print('\n每格 = 拇指末节最深干涉mm / 该点的手系 y 坐标mm (物体侧面在 y=±15mm)')
    return 0


def main() -> int:
    if '--thumb' in sys.argv:
        return thumb_scan()
    m = mujoco.MjModel.from_xml_path(SCENE)
    m.actuator_gainprm[6:12, 0] = KP
    m.actuator_biasprm[6:12, 1] = -KP
    m.actuator_forcerange[6:12] = [-FR, FR]
    d = mujoco.MjData(m)
    man = M.Manipulator(m, d, None)
    mujoco.mj_resetData(m, d)
    d.qpos[:6] = m.key('home').qpos[:6]
    d.ctrl[:6] = m.key('home').qpos[:6]
    d.ctrl[6:12] = np.array(CLOSE)
    for _ in range(3000):
        mujoco.mj_step(m, d)
    P, names = hand_cloud_local(m, d)
    is_thumb = np.array([n.startswith('rh_thumb') for n in names])
    print('握拳手部顶点云: %d 点, 闭合量 %s' % (len(P), CLOSE))

    axes = np.arange(0.085, 0.1301, 0.005)
    for name, meta in M.OBJECTS.items():
        if name != 'task_red_cube':
            continue                      # 三个物体截面/高度一样, 看一个就够
        gid = man.obj_geom[name]
        gtype = m.geom_type[gid]
        size = m.geom_size[gid].copy()
        half = (np.array([size[2], size[0], size[1]]) if gtype == mujoco.mjtGeom.mjGEOM_BOX
                else np.array([size[1], size[0], size[0]]))
        print('\n%s  手基座系半尺寸(竖直,水平,水平)=%s' % (name, np.round(half, 4)))
        print('  每格 = 四指最深干涉 / 拇指最深干涉 (mm), "--"=够不到')
        print('  B\\A  ' + ''.join('%13s' % ('%.3f' % a) for a in axes))
        for b in np.arange(0.070, 0.1051, 0.005):
            row = []
            for a in axes:
                dep = depth_mm(P, np.array([b, 0.0, a]), half, gtype)
                f, t = dep[~is_thumb].max(), dep[is_thumb].max()
                row.append('%13s' % ('--' if f < 0 else '%.1f/%.1f' % (f, t)))
            print('  %.3f' % b + ''.join(row))
        print('\n  逐节节看 (A=%.3f, B=%.3f):' % (DETAIL_A, DETAIL_B))
        dep = depth_mm(P, np.array([DETAIL_B, 0.0, DETAIL_A]), half, gtype)
        for nm in sorted(set(names)):
            print('     %-28s 最深 %+7.2fmm' % (nm, dep[names == nm].max()))
    print('\n表内数字 = 若手指不受阻会插进物体多少 mm ("--" = 压根够不到).')
    print('目标 2~4mm; A 是物体中心沿指尖方向离手基座多远, B 是手基座比物体中心高多少.')
    return 0


if __name__ == '__main__':
    sys.exit(main())
