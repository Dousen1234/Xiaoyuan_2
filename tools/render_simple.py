#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""精简回放渲染：日志 qpos → MuJoCo 帧 → mp4。

与 tools/render_replay.py 的区别：
  · 每帧只调用一次 mj_forward（原脚本调两次）
  · 用 imageio_ffmpeg 流式写盘（不缓存帧）
  · 打印进度，便于判断是"慢"还是"卡死"
  · 相机参数全部可调

用法:
    MUJOCO_GL=egl python3 tools/render_simple.py --log logs/board_3c.csv \
        --model models/walker_urdf.xml --out videos/x.mp4 \
        --fps 20 --width 960 --height 540 --cam-z -0.62 --cam-distance 2.0
"""
import argparse
import csv
import os
import sys
import time

import numpy as np

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
JN = ("A_Y1", "A_P1", "A_P2", "A_Y2", "B_Y1", "B_P1", "B_P2", "B_Y2")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", required=True)
    ap.add_argument("--model", default="models/walker_urdf.xml")
    ap.add_argument("--out", required=True)
    ap.add_argument("--fps", type=int, default=20)
    ap.add_argument("--width", type=int, default=960)
    ap.add_argument("--height", type=int, default=540)
    ap.add_argument("--cam-z", type=float, default=-0.62)
    ap.add_argument("--cam-distance", type=float, default=2.0)
    ap.add_argument("--cam-elev", type=float, default=-6.0)
    ap.add_argument("--cam-azim", type=float, default=118.0)
    ap.add_argument("--lookahead", type=float, default=0.10)
    ap.add_argument("--t0", type=float, default=None)
    ap.add_argument("--t1", type=float, default=None)
    a = ap.parse_args()

    import mujoco
    import imageio_ffmpeg

    rows = list(csv.DictReader(open(os.path.join(ROOT, a.log))))
    if a.t0 is not None:
        rows = [r for r in rows if float(r["t_s"]) >= a.t0]
    if a.t1 is not None:
        rows = [r for r in rows if float(r["t_s"]) <= a.t1]

    m = mujoco.MjModel.from_xml_path(os.path.join(ROOT, a.model))
    d = mujoco.MjData(m)
    baseadr = m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, "base_x")]
    jadr = [m.jnt_qposadr[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_JOINT, n)] for n in JN]
    tips = [mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_SITE, g + "_tip") for g in "AB"]
    mocaps = [m.body_mocapid[mujoco.mj_name2id(m, mujoco.mjtObj.mjOBJ_BODY, g + "_grip")]
              for g in "AB"]

    cam = mujoco.MjvCamera()
    cam.type = mujoco.mjtCamera.mjCAMERA_FREE
    cam.distance, cam.azimuth, cam.elevation = a.cam_distance, a.cam_azim, a.cam_elev
    opt = mujoco.MjvOption()
    opt.flags[mujoco.mjtVisFlag.mjVIS_CONSTRAINT] = True
    opt.geomgroup[2] = 0          # 隐藏简化 capsule / 手爪小球，只显示真实 STL

    r = mujoco.Renderer(m, a.height, a.width)
    step = max(1, round(200 / a.fps))
    out = os.path.join(ROOT, a.out)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    wr = imageio_ffmpeg.write_frames(out, (a.width, a.height), fps=a.fps,
                                     codec="libx264", quality=7,
                                     macro_block_size=1)
    wr.send(None)

    anchors = [None, None]
    prev = ["2", "2"]
    n = 0
    t_start = time.time()
    for k, row in enumerate(rows):
        d.qpos[baseadr] = float(row["base_x"])
        for i, ad in enumerate(jadr):
            d.qpos[ad] = float(row["q%d" % i])
        # 夹持：Closed 边沿把 mocap 钉到当前末端，之后保持不变
        for leg in (0, 1):
            g = row["gripA"] if leg == 0 else row["gripB"]
            if g == "2" and prev[leg] != "2":
                anchors[leg] = None
            if g != "2":
                if anchors[leg] is None:
                    mujoco.mj_kinematics(m, d)
                    anchors[leg] = d.site_xpos[tips[leg]].copy()
                d.mocap_pos[mocaps[leg]] = anchors[leg]
            prev[leg] = g
        mujoco.mj_forward(m, d)

        if k % step == 0:
            cam.lookat[:] = [float(row["base_x"]) + a.lookahead, -0.05, a.cam_z]
            r.update_scene(d, camera=cam, scene_option=opt)
            wr.send(r.render().tobytes())
            n += 1
            if n % 40 == 0:
                el = time.time() - t_start
                print("  %4d 帧  t=%5.2fs  已用 %.0fs  预计总 %.0fs"
                      % (n, float(row["t_s"]), el, el / n * (len(rows) / step)),
                      flush=True)
    wr.close()
    r.close()
    print("[done] %s  %d 帧  %dx%d  %dfps  %.1fs"
          % (a.out, n, a.width, a.height, a.fps, float(rows[-1]["t_s"])))


if __name__ == "__main__":
    main()
