"""可达性扫描: 桌面上哪些位置能摆到平抓抓取位姿 (IK 残差够小).

改场景布局 (物体摆哪儿、放置区摆哪儿) 之后跑一遍, 确认新位置在手的工作空间里。

    ../.venv/bin/python tools/ik_reachability.py
"""
import sys

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
import manipulation as M  # noqa: E402


m = mujoco.MjModel.from_xml_path(str(SIM / 'scene.xml'))
d = mujoco.MjData(m)
mj = M.Manipulator(m, d, None)
mujoco.mj_resetData(m, d)
d.qpos[:6] = m.key('home').qpos[:6]
mujoco.mj_forward(m, d)

ys = np.arange(-0.32, 0.13, 0.04)
print('物体放在 (x, y) 时, 平抓位姿的 IK 位置误差 (mm); "--" = 解不出来 (>8mm)')
print('  x\\y ' + ''.join('%7.2f' % y for y in ys))
for x in (0.44, 0.48, 0.52, 0.56, 0.60, 0.64):
    row = []
    for y in ys:
        p = np.array([x, y, 0.045])
        tp, tq = mj.kin.hand_for_object(p)
        q, pe, re = mj.kin.solve(tp, tq)
        row.append('%7s' % ('%.1f' % (pe * 1000) if pe < 0.008 else '--'))
    print('%5.2f ' % x + ''.join(row))

print('\n放置区 (x=0.40 一排) 的放置位姿:')
for name, p in mj.place_pos.items():
    tp, tq = mj.kin.hand_for_object(p + np.array([0, 0, 0.06]))
    q, pe, re = mj.kin.solve(tp, tq)
    print('  %-7s y=%+.2f  IK 位置误差 %.1fmm 姿态 %.3frad' % (name, p[1], pe * 1000, re))
