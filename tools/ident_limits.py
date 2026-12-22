#!/usr/bin/env python3
"""辨识轨迹极值 / 干涉边界 复核工具

从昨天实际使用的轨迹 CSV 里算出：
  · 位置极值（含发生时刻）与软限位余量
  · 峰值速度、峰值加速度
  · A2 全行程对另一条腿（B）的最小中心距扫描

不接硬件、不发任何帧，纯离线。

用法
  python3 tools/ident_limits.py --all
  python3 tools/ident_limits.py --all --prep ~/WorkBuddy/spaces/2026_12_06_16-08-52/ident_preprep
  python3 tools/ident_limits.py --single A2/A2_all.csv --joint A2
"""
from __future__ import annotations

import argparse
import csv
import math
import os

import numpy as np

# ── URDF 几何（mm） ──
L_UP = 130.0
L_THIGH = 257.0
Y2_DX, Y2_DZ = 70.0, -103.91
L_SHIN = 129.0
HIP_X = 225.0
HIP_Z = -19.0
SEG_R = 20.0          # 连杆半径（截面 40 mm）

# 软限位（与 params/legs_joint_params.json 一致）
LIMIT = {
    "A1": (-130.0, 130.0), "A2": (-110.0, 110.0),
    "A3": (-170.0, 50.0),  "A4": (-130.0, 130.0),
}

DEFAULT_PREP = os.path.expanduser("~/WorkBuddy/spaces/2026_12_06_16-08-52/ident_preprep")


def load_single(path):
    rows = list(csv.DictReader(open(path)))
    g = lambda k: np.array([float(r[k]) for r in rows])
    return g("time_s"), g("target_pos_rad"), g("target_vel_rad_s")


def load_multi(path):
    rows = list(csv.DictReader(open(path)))
    t = np.array([float(r["time_s"]) for r in rows])
    cols = [c for c in rows[0] if c != "time_s"]
    return t, {c: np.array([float(r[c]) for r in rows]) for c in cols}


def fk(hip, q2, q3):
    """URDF 正解：返回 p1/p2/y2/palm 的 (x, z)，单位 mm。"""
    p1 = (hip, HIP_Z - L_UP)
    a3 = q2 + q3
    p2 = (p1[0] + L_THIGH * math.sin(q2), p1[1] - L_THIGH * math.cos(q2))
    y2 = (p2[0] + Y2_DX * math.cos(a3) - Y2_DZ * math.sin(a3),
          p2[1] + Y2_DX * math.sin(a3) + Y2_DZ * math.cos(a3))
    palm = (y2[0] + L_SHIN * math.sin(a3), y2[1] - L_SHIN * math.cos(a3))
    return p1, p2, y2, palm


def seg_min(A, B, n=16):
    """两腿（各 3 段）之间的最小中心距。"""
    best = 1e9
    for i in range(3):
        for j in range(3):
            for u in np.linspace(0, 1, n):
                P = (A[i][0] + (A[i + 1][0] - A[i][0]) * u,
                     A[i][1] + (A[i + 1][1] - A[i][1]) * u)
                for v in np.linspace(0, 1, n):
                    Q = (B[j][0] + (B[j + 1][0] - B[j][0]) * v,
                         B[j][1] + (B[j + 1][1] - B[j][1]) * v)
                    d = math.hypot(P[0] - Q[0], P[1] - Q[1])
                    if d < best:
                        best = d
    return best


def table_single(name, path):
    t, q, v = load_single(path)
    qd, vd = np.degrees(q), np.degrees(v)
    ad = np.degrees(np.gradient(v, t))
    lo, hi = LIMIT[name]
    i_lo, i_hi, i_v = int(np.argmin(qd)), int(np.argmax(qd)), int(np.argmax(np.abs(vd)))
    print(f"  {name}  {os.path.basename(path)}")
    print(f"     时长 {t[-1]-t[0]:7.1f} s   点数 {len(t):7d}   采样 {np.median(np.diff(t))*1000:5.2f} ms")
    print(f"     位置 极小 {qd[i_lo]:+8.2f}° @{t[i_lo]:7.1f}s   极大 {qd[i_hi]:+8.2f}° @{t[i_hi]:7.1f}s")
    print(f"     软限位 [{lo:+7.1f}, {hi:+7.1f}]°   余量 下 {qd[i_lo]-lo:6.2f}°  上 {hi-qd[i_hi]:6.2f}°"
          f"   {'OK' if (qd[i_lo]-lo >= 5 and hi-qd[i_hi] >= 5) else '⚠ 余量不足 5°'}")
    print(f"     峰值速度 {np.abs(vd).max():8.2f} °/s @{t[i_v]:7.1f}s"
          f"   峰值加速度 {np.abs(ad).max():8.1f} °/s²")
    return dict(name=name, qmin=qd[i_lo], qmax=qd[i_hi], vmax=np.abs(vd).max(),
                amax=np.abs(ad).max(), dur=t[-1] - t[0], n=len(t))


def table_multi(tag, path):
    t, cols = load_multi(path)
    print(f"  {tag}  {os.path.basename(path)}")
    print(f"     时长 {t[-1]-t[0]:7.1f} s   点数 {len(t):7d}   采样 {np.median(np.diff(t))*1000:5.2f} ms")
    for c, q in cols.items():
        qd = np.degrees(q)
        vd = np.degrees(np.gradient(q, t))
        ad = np.degrees(np.gradient(np.gradient(q, t), t))
        lo, hi = LIMIT[c]
        i_lo, i_hi = int(np.argmin(qd)), int(np.argmax(qd))
        print(f"     {c}: 位置 {qd[i_lo]:+8.2f}°@{t[i_lo]:6.0f}s ~ {qd[i_hi]:+8.2f}°@{t[i_hi]:6.0f}s"
              f"  余量 {qd[i_lo]-lo:5.1f}/{hi-qd[i_hi]:5.1f}°"
              f"  峰速 {np.abs(vd).max():6.1f}°/s  峰加速 {np.abs(ad).max():7.1f}°/s²")


def fk_yaw(hip, q1, q2, q3):
    """含 A1 偏航的正解：返回 P1/P2/Y2/palm 的 (x,y,z)。"""
    p1 = (0.0, 0.0, -L_UP)
    p2 = (L_THIGH * math.sin(q2), 0.0, -L_UP - L_THIGH * math.cos(q2))
    a3 = q2 + q3
    y2 = (p2[0] + Y2_DX * math.cos(a3) - Y2_DZ * math.sin(a3), 0.0,
          p2[2] + Y2_DX * math.sin(a3) + Y2_DZ * math.cos(a3))
    pm = (y2[0] + L_SHIN * math.sin(a3), 0.0, y2[2] - L_SHIN * math.cos(a3))
    c, sn = math.cos(q1), math.sin(q1)
    return [(hip + q[0] * c - q[1] * sn, q[0] * sn + q[1] * c, q[2])
            for q in (p1, p2, y2, pm)]


def bbox(tag, arr):
    A = np.array(arr)
    return (f"{tag}: x {A[:,0].min():+7.1f}~{A[:,0].max():+7.1f}   "
            f"y {A[:,1].min():+6.1f}~{A[:,1].max():+6.1f}   "
            f"z {A[:,2].min():+7.1f}~{A[:,2].max():+7.1f}   "
            f"[{A[:,0].max()-A[:,0].min():.0f}×{A[:,1].max()-A[:,1].min():.0f}"
            f"×{A[:,2].max()-A[:,2].min():.0f}]")


def envelope(prep):
    """每条轨迹的扫掠包络（其余关节按 0°，最保守）。"""
    print("\n" + "=" * 78)
    print("运动包络（其余关节置 0；mm，base_link 系：x 前 / y 左 / z 上）")
    print("=" * 78)

    r = math.radians
    print("[A1] q1 ∈ [-60,+60]°")
    print("   " + bbox("足端 palm", [fk_yaw(HIP_X, r(q), 0, 0)[3] for q in np.linspace(-60, 60, 121)]))
    print("[A2] q2 ∈ [-90,+90]°")
    print("   " + bbox("足端 palm", [fk_yaw(HIP_X, 0, r(q), 0)[3] for q in np.linspace(-90, 90, 181)]))
    print("   " + bbox("膝  P2  ", [fk_yaw(HIP_X, 0, r(q), 0)[1] for q in np.linspace(-90, 90, 181)]))
    print("[A3] q3 ∈ [-114.00,+26.88]°")
    print("   " + bbox("足端 palm", [fk_yaw(HIP_X, 0, 0, r(q))[3] for q in np.linspace(-114, 26.88, 181)]))
    p = fk_yaw(HIP_X, 0, 0, 0)[3]
    print(f"[A4] q4 ∈ [-45,+45]°  掌心固定 ({p[0]:+.1f},{p[1]:+.1f},{p[2]:+.1f})，"
          f"掌面/手指扫半径 ≈ {math.hypot(40, 100):.0f} mm")

    for tag, rel in (("A23_G", "A23/A23_G.csv"), ("A23_D", "A23/A23_D.csv")):
        path = os.path.join(prep, rel)
        if not os.path.exists(path):
            continue
        rows = list(csv.DictReader(open(path)))
        q2 = [float(x["A2"]) for x in rows]
        q3 = [float(x["A3"]) for x in rows]
        pm = [fk_yaw(HIP_X, 0, a, b)[3] for a, b in zip(q2, q3)]
        kn = [fk_yaw(HIP_X, 0, a, b)[1] for a, b in zip(q2, q3)]
        print(f"[{tag}] q2 ∈ [{math.degrees(min(q2)):+.1f},{math.degrees(max(q2)):+.1f}]°  "
              f"q3 ∈ [{math.degrees(min(q3)):+.1f},{math.degrees(max(q3)):+.1f}]°")
        print("   " + bbox("足端 palm", pm))
        print("   " + bbox("膝  P2  ", kn))

    print("\n提醒：A2/A23 的 x 跨度接近 1 m；A23 足端会升到 z=+104（高于髋 123 mm）；")
    print("      A1 是纯 y 向 ±61 mm，x-z 投影看不见；A4 掌心不动、只扫半径 108 的圆柱。")
    print("      另：A2 走到 -90° 时足端到 x=-265，会与 B 腿自然垂位相交（净 -36.6 mm），")
    print("      请按包络把 B 腿整条摆到 x∈[-265,+720] 之外。")


def scan_a2():
    print("\n" + "=" * 78)
    print("A2 全行程 −90°~+90° 对 B 腿的最小中心距（B 腿摆角扫描）")
    print("=" * 78)
    print(f"{'B2':>6}{'B3':>6}{'最小中心距':>12}{'净间隙':>10}{'判定':>8}")
    best = (-1, None)
    for b2 in (0, 40, -60, -70, -80, -90, -100, -110):
        B = fk(-HIP_X, math.radians(b2), 0.0)
        w = min(seg_min(fk(HIP_X, math.radians(q2), 0.0), B)
                for q2 in range(-90, 91, 3))
        gap = w - 2 * SEG_R
        verdict = "OK" if gap > 15 else ("临界" if gap > 0 else "相交")
        print(f"{b2:6d}{0:6d}{w:12.1f}{gap:10.1f}{verdict:>8}")
        if w > best[0]:
            best = (w, b2)
    print(f"\n最佳 B2 = {best[1]}°，最小中心距 {best[0]:.1f} mm（净 {best[0]-2*SEG_R:+.1f}）")

    print("\n对照：A2 行程收窄时（B 腿自然垂位）")
    Bv = fk(-HIP_X, 0.0, 0.0)
    for lim in (90, 75, 60, 50):
        w = min(seg_min(fk(HIP_X, math.radians(q2), 0.0), Bv)
                for q2 in range(-lim, lim + 1, 2))
        print(f"   A2 ∈ [{-lim:+3d},{lim:+3d}]°  最小中心距 {w:6.1f} mm  净 {w-2*SEG_R:+6.1f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--prep", default=DEFAULT_PREP, help="ident_preprep 目录")
    ap.add_argument("--all", action="store_true")
    ap.add_argument("--envelope", action="store_true", help="只打印运动包络")
    ap.add_argument("--single", help="单个轨迹文件（相对 --prep）")
    ap.add_argument("--joint", help="配合 --single 指定关节名")
    a = ap.parse_args()

    if a.single:
        table_single(a.joint or "A2", os.path.join(a.prep, a.single))
        return

    if a.envelope and not a.all:
        envelope(a.prep)
        return
    if not a.all:
        ap.print_help()
        return

    print("=" * 78)
    print("单关节轨迹（昨日实际使用，采样 500 Hz）")
    print("=" * 78)
    for name, rel in (("A1", "full/Y1_full.csv"), ("A2", "A2/A2_all.csv"),
                      ("A3", "A3/B1_rest6.csv"), ("A4", "full/Y2_full.csv")):
        p = os.path.join(a.prep, rel)
        if os.path.exists(p):
            table_single(name, p)
        else:
            print(f"  {name}: 找不到 {p}")

    print("\n" + "=" * 78)
    print("双 P 耦合轨迹（100 Hz）")
    print("=" * 78)
    for tag, rel in (("A23_G", "A23/A23_G.csv"), ("A23_D", "A23/A23_D.csv")):
        p = os.path.join(a.prep, rel)
        if os.path.exists(p):
            table_multi(tag, p)
        else:
            print(f"  {tag}: 找不到 {p}")

    envelope(a.prep)
    scan_a2()

    print("\n注：轨迹文件里的 target_torque_nm 全为 0（辨识时前馈置 0），")
    print("    真实力矩极值只能从实测日志读，不在轨迹里。")


if __name__ == "__main__":
    main()
