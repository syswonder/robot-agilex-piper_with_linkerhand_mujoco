"""抓放回归矩阵: 3 个任务物体 × 3 个放置区, 走完整抓取/放置序列.

这是改场景布局或抓取参数后应该重跑的回归检查 —— 只改 IK 常数而不跑它,
很容易出现"某个物体在某个方向刚好差几毫米就抓不起来"。

    ../.venv/bin/python tools/pick_place_matrix.py

输出每格: 任务终态 / 仿真耗时 / 落点与放置区中心的水平误差。
放置区标记是 6×6cm 的方块, 落点误差 < 3cm 才算落在标记内。
"""
import sys

import numpy as np
import mujoco

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
import manipulation as M  # noqa: E402


SCENE = str(SIM / 'scene.xml')
TARGETS = ('task_red_cube', 'task_green_box', 'task_blue_cylinder')
PLACES = ('left', 'center', 'right')


def run(model, target, place, seed=0):
    np.random.seed(seed)
    data = mujoco.MjData(model)
    man = M.Manipulator(model, data, None)
    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)

    ok, run_id, msg = man.start_pick_and_place(target, place)
    if not ok:
        return 'REJECT', msg, data.time, float('nan')
    for _ in range(6000):
        n = 10
        for _ in range(n):
            mujoco.mj_step(model, data)
        man.update(n, model.opt.timestep)
        if man._running is None:
            break
    status = man.task_status(run_id)
    pos = data.xpos[man.obj_body[target]]
    err = float(np.linalg.norm((pos - man.place_pos[place])[:2]))
    return status['state'], status['detail'], data.time, err


def main() -> int:
    model = mujoco.MjModel.from_xml_path(SCENE)
    failures = 0
    for target in TARGETS:
        for place in PLACES:
            state, detail, t, err = run(model, target, place)
            flag = 'ok ' if state == 'SUCCEEDED' and err < 0.045 else 'BAD'
            if flag == 'BAD':
                failures += 1
            print(f'[{flag}] {target:20s} -> {place:7s} {state:9s} '
                  f't={t:5.1f}s 落点误差={err*100:4.1f}cm  {detail}')
    print(f'\n{len(TARGETS) * len(PLACES) - failures}/{len(TARGETS) * len(PLACES)} 通过')
    return 1 if failures else 0


if __name__ == '__main__':
    sys.exit(main())
