#!/usr/bin/env python3
"""离线回放渲染：把 ws_walk 的 MuJoCo 日志逐拍摆回 MJCF 位形并出视频/关键帧。

日志 q0..q7 是关节端真值（MPT 口径），base_x 是浮动基座真值——直接写回
qpos 后 mj_forward 即为该拍被控对象位形，无需重新仿真。手爪锚点按日志
gripA/gripB 的 Closed 边沿重建（"夹在哪锚在哪"，与后端同规则）。

用法：
  python3 tools/render_replay.py --log logs/mj_v2_B25.csv \
      --model models/walker_z530.xml --out videos/v2_B25.mp4 [--frames]
"""
import argparse
import csv
from pathlib import Path

import imageio.v2 as imageio
import mujoco
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
GRIP_OPEN, GRIP_CLOSING, GRIP_CLOSED, GRIP_OPENING = 0, 1, 2, 3


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True)
    ap.add_argument("--model", default="models/walker_z530.xml")
    ap.add_argument("--out", required=True, help="输出 mp4 路径")
    ap.add_argument("--frames", action="store_true", help="另存周期边界关键帧 png")
    ap.add_argument("--fps", type=int, default=50, help="200Hz 日志抽帧到视频帧率")
    ap.add_argument("--cam-z", type=float, default=0.30, help="相机注视点 z（walker_z530 用 0.30）")
    ap.add_argument("--cam-distance", type=float, default=0.95)
    ap.add_argument("--cam-elev", type=float, default=-10.0)
    ap.add_argument("--cam-azim", type=float, default=120.0)
    ap.add_argument("--width", type=int, default=1280)
    ap.add_argument("--height", type=int, default=720)
    args = ap.parse_args()

    rows = list(csv.DictReader(open(ROOT / args.log)))
    m = mujoco.MjModel.from_xml_path(str(ROOT / args.model))
    d = mujoco.MjData(m)

    baseadr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "base_x")]
    jadr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)]
            for n in ("A_Y1", "A_P1", "A_P2", "A_Y2",
                      "B_Y1", "B_P1", "B_P2", "B_Y2")]
    tips = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, f"{g}_tip") for g in "AB"]
    mocaps = [m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, f"{g}_grip")]
              for g in "AB"]

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.azimuth, cam.elevation = args.cam_distance, args.cam_azim, args.cam_elev
    opt = mujoco.MjvOption()
    opt.flags[mujoco.mjtVisFlag.mjVIS_CONSTRAINT] = True
    # group 2 = 简化 capsule / 手爪小球（物理参考几何），渲染时关掉，
    # 只显示 group 1 的真实 STL
    opt.geomgroup[2] = 0

    out = ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    step = max(1, round(200 / args.fps))
    writer = imageio.get_writer(out, fps=args.fps, macro_block_size=8)
    renderer = mujoco.Renderer(m, args.height, args.width)

    grip_prev = ["2", "2"]
    anchors = [None, None]
    boundary_shots = []
    prev_phase = 0.0
    n_frames = 0
    for k, r in enumerate(rows):
        d.qpos[baseadr] = float(r["base_x"])
        for i, a in enumerate(jadr):
            d.qpos[a] = float(r[f"q{i}"])
        mujoco.mj_forward(m, d)
        # 锚点重建：Closed 边沿把 mocap 钉到当前末端；Open 期间隐藏约束
        for leg in (0, 1):
            g = r["gripA"] if leg == 0 else r["gripB"]
            if g == str(GRIP_CLOSED) and grip_prev[leg] != str(GRIP_CLOSED):
                anchors[leg] = d.site_xpos[tips[leg]].copy()
            if anchors[leg] is not None:
                d.mocap_pos[mocaps[leg]] = anchors[leg]
            d.eq_active[leg] = 1 if g == str(GRIP_CLOSED) else 0
            grip_prev[leg] = g
        mujoco.mj_forward(m, d)

        if k % step == 0:
            cam.lookat[:] = [float(r["base_x"]) + 0.10, -0.05, args.cam_z]
            renderer.update_scene(d, camera=cam, scene_option=opt)
            img = renderer.render()
            writer.append_data(img)
            n_frames += 1
            ph = float(r["phase"])
            if args.frames and ph < prev_phase - 0.5:
                boundary_shots.append((r["t_s"], img.copy()))
            prev_phase = ph

    writer.close()
    renderer.close()
    print(f"[replay] {out} frames={n_frames} t={rows[-1]['t_s']}s")
    if args.frames:
        for t, img in boundary_shots:
            p = out.with_name(out.stem + f"_cycle_t{float(t):.2f}.png")
            imageio.imwrite(p, img)
            print(f"[replay] {p}")


if __name__ == "__main__":
    main()