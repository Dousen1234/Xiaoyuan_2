#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gen_s2_couple.py —— S2 双 P 关节耦合重力辨识（静态姿态网格）

为什么必须做这一步（而不是在步态轨迹上拟合）
--------------------------------------------
步态里 q2 与 q3 由同一个足端位置 s 决定，两者同步变化 ⇒ 设计矩阵近似共线。
在那条一维路径上拟合 `A cos q + B sin q + C` 只能得到"沿路径的等效曲线"，
换一条轨迹即失效。

重力项的真实结构是二元的（A23 已实测验证）：

    G_2(q2, q3) = A·sin(q2) + B·sin(q2 + q3) + C2
    G_3(q2, q3) =               B·sin(q2 + q3) + C3

A、B 只能在**二维姿态网格**上分离。所以本脚本生成一个 5×6 的 (q2,q3) 网格，
每个姿态驻留 2 s 读稳态力矩，**正序一遍 + 逆序一遍**：
    · 同一姿态两次驻留 → (τ⁺+τ⁻)/2 消摩擦得 G，(τ⁺−τ⁻)/2 得该姿态的摩擦不对称量
    · 两个方向 → 可检出回差/齿隙造成的迟滞

窗口约束（用户 2026-12-07 裁决：跟踪门 5°）
--------------------------------------------
    q3 上界 ≤ 50 − (2 + 5 + 5) = +38 ⇒ 本网格取到 +33 留 5° 余量
    ★ 步态实际用到 q3 = +37.6°，比辨识上界高 4.6°。拟合是线性的，
      这点外推可接受，但必须在 S6 验证时专门看这一段残差。

用法
----
    python3 gen_s2_couple.py --leg A
    python3 gen_s2_couple.py --leg B -o traj
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from traj_lib import Traj, R2D, self_check, write_csv_named, write_marks

# 网格（度）。q2/q3 上界都留够 5° 余量。
# q2 下限按「两腿不撞」定：−60° 时足端 x=−155，离另一腿轴线只剩 70 mm；
# −48° 时 132 mm。上界 +10° 已覆盖步态（步态 q2 最大 +7）。
Q2_GRID = [-48.0, -33.5, -19.0, -4.5, 10.0]
Q3_GRID = [3.0, 9.0, 15.0, 21.0, 27.0, 33.0]

DWELL_S = 2.0
V_MOVE_DEG_S = 22.0     # 姿态间移动速度上限（度/秒）
A_MOVE = 1.5            # 五次多项式峰值加速度上限（rad/s²）
# 短距离移动若只按速度算时长，加速度会飙到 6 rad/s² 以上，激起结构振动，
# 污染紧接着的静态驻留。所以时长同时受加速度上限约束。


def move_dur(qa, qb):
    """两轴同步 p2p 的时长：同时满足速度上限与加速度上限。"""
    dq_deg = max(abs(qb[0] - qa[0]), abs(qb[1] - qa[1]))
    if dq_deg < 1e-9:
        return 0.0
    dq = dq_deg * math.pi / 180.0
    t_v = dq_deg / V_MOVE_DEG_S
    t_a = math.sqrt(5.7735 * dq / A_MOVE)
    return max(t_v, t_a, 0.30)


def build(leg="A", gap_s=2.0):
    tr = Traj(n=2)
    n2 = f"{leg}2"
    n3 = f"{leg}3"
    tr.dwell([0.0, 0.0], 2.0, tag="start")

    poses = [(a, b) for a in Q2_GRID for b in Q3_GRID]

    for pass_no, seq in enumerate((poses, list(reversed(poses))), start=1):
        for k, (a, b) in enumerate(seq):
            cur = [tr.qs[-1][0] * R2D, tr.qs[-1][1] * R2D]
            dur = move_dur(cur, (a, b))
            if math.hypot(a - cur[0], b - cur[1]) < 1e-6:
                pass
            else:
                tr.p2p_multi([a, b], dur, tag="move")
            tr.dwell([a, b], DWELL_S, tag="pose")
            # 记录姿态标签，供拟合脚本分箱
            kind, t0, t1, info = tr.marks[-1]
            info["pass"] = pass_no
            info["idx"] = k

    # 回零
    cur = [tr.qs[-1][0] * R2D, tr.qs[-1][1] * R2D]
    if math.hypot(cur[0], cur[1]) > 1e-6:
        tr.p2p_multi([0.0, 0.0], move_dur(cur, (0.0, 0.0)), tag="move")
    tr.dwell([0.0, 0.0], 2.0, tag="end")
    tr.finish([0.0, 0.0])
    return tr, (n2, n3)


def main(argv):
    ap = argparse.ArgumentParser(description="S2 双 P 关节耦合重力静态网格")
    ap.add_argument("--leg", choices=("A", "B"), default="A")
    ap.add_argument("-o", "--outdir", default=os.path.join(os.path.dirname(
        os.path.abspath(__file__)), "traj"))
    ap.add_argument("--gap", type=float, default=2.0)
    a = ap.parse_args(argv)

    tr, names = build(a.leg, a.gap)
    soft = [(-110.0, 110.0), (-170.0, 50.0)]
    ratio = [2.0, 2.0]
    s = self_check(tr, f"{a.leg}23_couple", soft=soft, gate=5.0, ratio=ratio)

    os.makedirs(a.outdir, exist_ok=True)
    path = os.path.join(a.outdir, f"{a.leg}23_s2.csv")
    write_csv_named(path, tr, names)
    write_marks(path + ".marks.json", tr,
                extra=dict(leg=a.leg, joints=list(names),
                           q2_grid=Q2_GRID, q3_grid=Q3_GRID,
                           dwell_s=DWELL_S, passes=2, gap_s=a.gap))

    print(f"[ OK ] {a.leg}23 耦合网格：{s['n']} 点  {s['dur']:.1f}s ({s['dur']/60:.1f} min)")
    for j, r in enumerate(s["joints"]):
        print(f"        {names[j]}: [{r['qmin']:+7.2f},{r['qmax']:+7.2f}]°  "
              f"|v|≤{r['vmax']:.2f} 余量 上{r['m_hi']:.0f}/下{r['m_lo']:.0f}°")
    print(f"        姿态 {len(Q2_GRID)}×{len(Q3_GRID)} = {len(Q2_GRID)*len(Q3_GRID)} 个 × 2 遍")
    print(f"        → {path}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
