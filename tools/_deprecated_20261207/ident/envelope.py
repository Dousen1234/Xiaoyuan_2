#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""envelope.py —— 单关节辨识轨迹的**空间扫掠包络**（上机前的碰撞判据）

为什么需要它
------------
安全预检只看关节限位余量，**看不到腿会扫到哪去**。
本机器人两条腿的髋只相距 450 mm（A 在 x=+225、B 在 x=−225），
A2 摆到 −70° 时足端 x ≈ −211，已经贴到 B 腿轴线（−225）——关节限位完全合规，
但会撞上另一条腿。

所以上机前必须做两件事：
  1. 把**不参与测试的关节全部归零**（否则腿的起始构型不确定，包络算不出来）；
  2. 用本脚本算足端/膝/踝的扫掠包围盒，与另一条腿、板、线缆比对。

几何口径与 src/core/kinematics.cpp 的 planar 一致：
  Y1 在 (hip_x, 0, −30)；P1 = Y1 正下方 130；P2 = P1 + rot(q2)·(0,0,−257)；
  Y2 = P2 + rot(q2+q3)·(70,0,−103.91)；H = Y2 + rot(q2+q3)·(0,0,−129)
用法
----
    python3 envelope.py --traj traj/A2_s1.csv --joint A2
    python3 envelope.py --leg A            # 四个关节全算
"""
import argparse
import csv
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 103.91
L_END = 129.0
HIP_X = {"A": 225.0, "B": -225.0}
HIP_Z = -30.0


def rot(q, v):
    c, s = math.cos(q), math.sin(q)
    x, y, z = v
    return (x * c - z * s, y, x * s + z * c)


def fk(hip_x, q1, q2, q3, q4):
    """返回 (P1, P2, Y2, H)。q1/q4 目前只影响绕竖轴/末端滚转，不影响矢状面位置。"""
    y1 = (hip_x, 0.0, HIP_Z)
    p1 = (y1[0], 0.0, y1[2] - L1)
    a = rot(q2, (0, 0, -L2))
    p2 = (p1[0] + a[0], 0.0, p1[2] + a[2])
    b = rot(q2 + q3, (D1, 0, -L4))
    y2 = (p2[0] + b[0], 0.0, p2[2] + b[2])
    c = rot(q2 + q3, (0, 0, -L_END))
    h = (y2[0] + c[0], 0.0, y2[2] + c[2])
    return p1, p2, y2, h


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    cols = list(rows[0].keys())
    return cols[1], [(float(r["time_s"]), float(r[cols[1]])) for r in rows]


def analyse(leg, name, path, other_leg_x, min_gap=120.0):
    col, data = load(path)
    hip = HIP_X[leg]
    pts = {"knee": [], "ankle": [], "foot": []}
    # ★ 必须把轨迹值放进它自己的那一维：A1→q1, A2→q2, A3→q3, A4→q4。
    #   早先一律当 q2 用，把 A3 的包络算成了 A2 的（假报警）。
    jidx = int(name[1]) - 1
    for _, q in data:
        qq = [0.0, 0.0, 0.0, 0.0]
        qq[jidx] = q
        p1, p2, y2, h = fk(hip, qq[0], qq[1], qq[2], qq[3])
        pts["knee"].append(p2)
        pts["ankle"].append(y2)
        pts["foot"].append(h)
    out = {}
    for k, v in pts.items():
        xs = [p[0] for p in v]
        zs = [p[2] for p in v]
        out[k] = (min(xs), max(xs), min(zs), max(zs))
    # 与另一条腿的最近距离：另一条腿归零后是一条竖线 x=other_leg_x, z∈[-30,-650]
    worst = 1e9
    worst_at = None
    for k, v in pts.items():
        for p in v:
            if -650.0 <= p[2] <= HIP_Z:
                gap = abs(p[0] - other_leg_x)
                if gap < worst:
                    worst, worst_at = gap, (k, p[0], p[2])
    print(f"\n{name}  轨迹 {os.path.basename(path)}")
    for k in ("knee", "ankle", "foot"):
        x0, x1, z0, z1 = out[k]
        print(f"   {k:6s} x∈[{x0:+7.1f},{x1:+7.1f}]  z∈[{z0:+7.1f},{z1:+7.1f}]")
    if worst_at:
        print(f"   到另一条腿(轴线 x={other_leg_x:+.0f}) 最近 {worst:.1f} mm"
              f" @ {worst_at[0]}(x={worst_at[1]:+.1f}, z={worst_at[2]:+.1f})"
              f"  {'✓' if worst >= min_gap else '✗ 过近，需收窗口'}")
    else:
        print("   （扫掠区域内没有另一条腿的高度带，无碰撞风险）")
    return out, worst


def main(argv):
    ap = argparse.ArgumentParser(description="单关节轨迹空间扫掠包络")
    ap.add_argument("--leg", choices=("A", "B"))
    ap.add_argument("--joint", help="只算一个，如 A2")
    ap.add_argument("--traj", help="直接给轨迹 CSV（配合 --joint 用）")
    ap.add_argument("--min-gap", type=float, default=120.0, help="与另一腿的最小允许距离 mm")
    a = ap.parse_args(argv)
    here = os.path.dirname(os.path.abspath(__file__))
    jobs = []
    if a.joint and a.traj:
        jobs.append((a.joint[0], a.joint, a.traj))
    elif a.leg:
        for j in (1, 2, 3, 4):
            n = f"{a.leg}{j}"
            jobs.append((a.leg, n, os.path.join(here, "traj", f"{n}_s1.csv")))
    else:
        ap.error("给 --leg 或 --joint+--traj")

    print("几何：髋 A x=+225 / B x=−225（间距 450），Y1 z=−30，腿全长约 620")
    print("前提：不参与测试的三个关节都已归零（否则本包络不成立）")
    worst_all = 1e9
    for leg, name, path in jobs:
        if not os.path.exists(path):
            print(f"\n{name}: 缺轨迹 {path}")
            continue
        _, w = analyse(leg, name, path, HIP_X["B" if leg == "A" else "A"], a.min_gap)
        worst_all = min(worst_all, w)
    print(f"\n最紧一处：{worst_all:.1f} mm（门限 {a.min_gap:.0f} mm）")
    return 0 if worst_all >= a.min_gap else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
