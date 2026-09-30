"""录制一次完整抓放过程, 输出 MP4.

跑一次 pick → place, 按固定帧率把画面渲成视频, 用来回看"抓的过程"。
不依赖正在跑的服务进程: 自己建模型/数据, 走同一套 manipulation 代码。

    ../.venv/bin/python tools/record_demo.py \
        --target task_red_cube --place right --out /tmp/pick_place.mp4

参数:
    --camera table_cam|front_cam|free   用场景相机还是自定自由相机 (默认 free)
    --fps    输出帧率 (默认 25, 按仿真时间)
    --size   分辨率, 形如 960x720
"""
import argparse
import subprocess
import sys

import mujoco
import numpy as np

from pathlib import Path

SIM = Path(__file__).resolve().parents[1]   # piper_linker_sim/

sys.path.insert(0, str(SIM))
from PIL import Image  # noqa: E402

import manipulation as M  # noqa: E402


SCENE = str(SIM / 'scene.xml')


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument('--target', default='task_red_cube')
    ap.add_argument('--place', default='right')
    ap.add_argument('--out', default='/tmp/pick_place.mp4')
    ap.add_argument('--camera', default='free')
    ap.add_argument('--fps', type=float, default=25.0)
    ap.add_argument('--size', default='960x720')
    ap.add_argument('--lookahead', type=float, default=0.6,
                    help='录到任务结束后再多录几秒, 让画面停在结果上')
    args = ap.parse_args()

    width, height = (int(v) for v in args.size.lower().split('x'))
    model = mujoco.MjModel.from_xml_path(SCENE)
    data = mujoco.MjData(model)
    man = M.Manipulator(model, data, None)

    mujoco.mj_resetData(model, data)
    data.qpos[:6] = model.key('home').qpos[:6]
    data.ctrl[:] = model.key('home').ctrl[:]
    man.reset_task_state()
    mujoco.mj_forward(model, data)

    renderer = mujoco.Renderer(model, height, width)
    cam = mujoco.MjvCamera()
    if args.camera == 'free':
        cam.type = mujoco.mjtCamera.mjCAMERA_FREE
        cam.lookat[:] = [0.52, 0.0, 0.07]
        cam.distance = 0.95
        cam.azimuth = 135
        cam.elevation = -32
    else:
        cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        cam.fixedcamid = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_CAMERA, args.camera)

    opts = mujoco.MjvOption()          # 只留外观几何, 不要碰撞体
    opts.geomgroup[:] = 0
    opts.geomgroup[0] = opts.geomgroup[1] = opts.geomgroup[2] = 1

    ffmpeg = subprocess.Popen(
        ['ffmpeg', '-y', '-loglevel', 'error', '-f', 'rawvideo', '-pix_fmt', 'rgb24',
         '-s', f'{width}x{height}', '-r', str(args.fps), '-i', '-',
         '-c:v', 'libx264', '-pix_fmt', 'yuv420p', '-crf', '20', args.out],
        stdin=subprocess.PIPE)

    steps_per_frame = max(1, int(round(1.0 / (args.fps * model.opt.timestep))))
    frames = 0

    def emit() -> None:
        nonlocal frames
        renderer.update_scene(data, camera=cam, scene_option=opts)
        ffmpeg.stdin.write(Image.fromarray(renderer.render()).tobytes())
        frames += 1

    ok, run_id, msg = man.start_pick_and_place(args.target, args.place)
    print(f'>> {msg}  (accepted={ok}, run_id={run_id})')
    if not ok:
        ffmpeg.stdin.close()
        return 1

    last_detail = None
    hold = 0.0
    while True:
        for _ in range(steps_per_frame):
            mujoco.mj_step(model, data)
        man.update(steps_per_frame, model.opt.timestep)
        status = man.task_status(run_id)
        if status['detail'] != last_detail:
            last_detail = status['detail']
            print(f'   t={data.time:5.1f}s  {last_detail}')
        emit()
        if man._running is None:
            if hold >= args.lookahead:
                break
            hold += steps_per_frame * model.opt.timestep

    ffmpeg.stdin.close()
    ffmpeg.wait()
    print(f'\n{frames} 帧 → {args.out}  ({frames / args.fps:.1f}s @ {args.fps}fps)')
    return 0


if __name__ == '__main__':
    sys.exit(main())
