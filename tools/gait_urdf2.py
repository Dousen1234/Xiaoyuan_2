#!/usr/bin/env python3
"""连贯尺蠖步态 · 严格按 URDF 正解生成的示意图（v7）

为什么改成 2D 侧视 + 断面
--------------------------------------------------------------------------
之前几版用 matplotlib 3D，zorder 靠深度排序，斜视下"腿端点"与"横梁"的
屏幕位置会错开，看起来像脱节；而手指夹在板两侧，在 x-z 投影里必然与板重叠，
看起来像穿模。这两件事都是**投影造成的假象**，却正好掩盖真实错误。

本版改成两张严格按数值绘制的 2D 图：
  左：x-z 侧视 —— 关节角、掌心位置、板的关系全部按毫米等比例画
  右：y-z 断面 —— 在支撑腿掌心处切开，显示板厚 25 mm 与两指在 ±18 的真实间隙

运动学：单一一维轨迹 s(t)
--------------------------------------------------------------------------
  掌面水平 ⇒ q3 = −q2 ⇒ 掌心锁在半径 257 的圆上（相对 P1）：
      s = 257·sin q2 + 70 ,   depth = 362.91 + 257·cos q2
  支撑相：掌心世界位置固定 ⇒ s 从 S_GRASP 线性减到 S_RELEASE
  摆动相：掌心世界位置在旧/新抓点之间插值（机体继续前进），同样由 FK 定关节角
  两腿相位差 Tc/2；机体 z 由支撑腿的 depth 决定（底盘沿 z 起伏）

用法
  python3 gait_urdf.py --check                 # 数值自检（不渲染）
  python3 gait_urdf.py --stills 1.0,3.0,5.0    # 出 PNG
  python3 gait_urdf.py --out docs/xxx.mp4      # 出片
"""
from __future__ import annotations

import argparse
import math
import os

import numpy as np

# ─────────────────────────── URDF 几何（mm） ───────────────────────────
L_UP = 130.0                     # Y1 → P1（固定偏移，不随 q2 转）
L_THIGH = 257.0                  # P1 → P2
Y2_DX, Y2_DZ = 70.0, -103.91     # P2 → Y2（在 q2+q3 旋转下）
L_SHIN = 129.0                   # Y2 → 掌心
HIP_X = {"A": 225.0, "B": -225.0}
HIP_Z = -19.0                    # Y1 轴相对 base_link 的 z
P2_TO_PALM_Z = -(Y2_DZ - L_SHIN) * -1.0   # 103.91+129 = 232.91（正的向下长度）

# ─────────────────────────── 板与手爪（mm） ───────────────────────────
Z_PALM = 0.0
BOARD_TOP = Z_PALM - 15.0
BOARD_TH = 25.0
BOARD_BOT = BOARD_TOP - 400.0
BOARD_X0, BOARD_X1 = -1500.0, 4200.0
PALM_W, PALM_T = 80.0, 8.0
FINGER_L, FINGER_W = 100.0, 8.0
FINGER_Y_GRIP = 18.0       # 指中心；内侧面 14，板面 12.5 ⇒ 单侧 1.5
FINGER_Y_OPEN = 30.0
SEG_W = 40.0               # 连杆面内宽度（URDF 用 mesh，取实机估值）
LIFT_KNEE = 0.42           # 摆动相屈膝量（rad，≈24°）→ 掌心抬约 32 mm

# ─────────────────────────── 步态参数 ───────────────────────────
V = 220.0
L_STEP = 230.0
OVERLAP = 0.05
TFIX = L_STEP / V
TC = 2.0 * (TFIX - OVERLAP)
TFLY = TC - TFIX
S_GRASP = 70.0 + V * TC / 4.0
S_RELEASE = S_GRASP - L_STEP
DUTY = TFIX / TC

T_ZERO = 1.2
T_HOLD = 1.5
T_WALK = T_ZERO + T_HOLD
N_CYC = 3
T_END = T_WALK + N_CYC * TC + 0.5


# ─────────────────────────── 运动学 ───────────────────────────


def d_of_q2(q2: float) -> float:
    """掌面水平（a3=0）时掌心在 Y1 轴下方的深度。"""
    return L_UP + L_THIGH * math.cos(q2) + (L_SHIN - Y2_DZ)


LA_ARM = math.hypot(Y2_DX, L_SHIN - Y2_DZ)     # P2→掌心 等效臂长 = 243.2
EPS_ARM = math.atan2(Y2_DX, L_SHIN - Y2_DZ)    # = 16.73°


def ik_leg(s: float, d: float):
    """平面 IK：机体系掌心 (s, depth) → (q2, q3)，取"膝朝后"分支（tilt 自由）。

    用三角形解，再按"P2 落在 P1→掌心 连线的哪一侧"选分支，保证与 q=0 构型同侧、
    沿轨迹连续。摆动相用它弯膝抬脚；支撑相另有解析解（q3 = −q2）不用这里。
    """
    w = d - L_UP
    R = math.hypot(s, w)
    if R >= L_THIGH + LA_ARM - 1e-9 or R <= abs(L_THIGH - LA_ARM) + 1e-9:
        return None
    theta1 = math.atan2(s, w)
    cosb = (L_THIGH ** 2 + R * R - LA_ARM ** 2) / (2.0 * L_THIGH * R)
    beta = math.acos(max(-1.0, min(1.0, cosb)))
    best = None
    for sgn in (+1.0, -1.0):
        q2 = theta1 - sgn * beta
        p2x = L_THIGH * math.sin(q2)
        p2d = L_THIGH * math.cos(q2)          # 深度（向下为正）
        # cross_z = (掌心−P1) × (P2−P1)；> 0 表示 P2 在连线左侧（膝朝后）
        cross = s * p2d - w * p2x
        # P2→掌心 的方向角比腿轴 a3 多出 EPS_ARM（P2→掌心的固定偏置）
        a3_dir = math.atan2(s - p2x, w - p2d)
        a3 = a3_dir - EPS_ARM
        if cross > 0.0:
            return q2, a3 - q2
        if best is None:
            best = (q2, a3 - q2)
    return best


def q2_of_s(s: float) -> float:
    return math.asin(max(-1.0, min(1.0, (s - Y2_DX) / L_THIGH)))


def fk_leg(q2: float, q3: float) -> dict:
    """URDF 链路正解（相对 Y1 点的坐标，x 向前、z 向上、单位 mm）。"""
    p1 = (0.0, -L_UP)
    a2 = q2
    p2 = (p1[0] + L_THIGH * math.sin(a2), p1[1] - L_THIGH * math.cos(a2))
    a3 = q2 + q3
    # (x,z) 面内绕 y 旋转 a3：(x,z) → (x·cos − z·sin, x·sin + z·cos)
    y2 = (p2[0] + Y2_DX * math.cos(a3) - Y2_DZ * math.sin(a3),
          p2[1] + Y2_DX * math.sin(a3) + Y2_DZ * math.cos(a3))
    palm = (y2[0] - (-L_SHIN) * math.sin(a3), y2[1] + (-L_SHIN) * math.cos(a3))
    return dict(y1=(0.0, 0.0), p1=p1, p2=p2, y2=y2, palm=palm,
                a2=a2, a3=a3, tilt=q2 + q3)


def s5(u: float) -> float:
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 1.0
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def leg_state(t: float, leg: str) -> dict:
    """该腿状态：机体系 s/q2/q3、世界掌心 x、是否支撑。"""
    if t < T_WALK:
        info = fk_leg(0.0, 0.0)
        # 抓板段最后 0.5 s 才闭合；之前是张开的
        closed = t >= (T_ZERO + 0.5 * T_HOLD)
        return dict(s=Y2_DX, q2=0.0, q3=0.0, tilt=0.0, sup=True, closed=closed,
                    phase="park", u=0.0, info=info, px_world=None)

    off = 0.0 if leg == "A" else TC / 2.0
    tt = t - T_WALK + off
    n = math.floor(tt / TC)
    ph = tt - n * TC
    if ph < TFIX:
        u = ph / TFIX
        s = S_GRASP + (S_RELEASE - S_GRASP) * u
        sup = True
        phase = "support"
    else:
        u = (ph - TFIX) / TFLY
        sup = False
        phase = "swing"
        # 摆动相：q2 沿解析解插值，再叠加"屈膝量" k 抬脚。
        # k=0 ⇒ tilt=0，与支撑相两端严格衔接（不跳变）；
        # 中间 k>0 ⇒ a3=k ⇒ 掌面随腿微转、掌心抬高并略前移（此时爪已张开，不与板接触）。
        q2r, q2g = q2_of_s(S_RELEASE), q2_of_s(S_GRASP)
        q2 = q2r + (q2g - q2r) * s5(u)
        k = LIFT_KNEE * math.sin(math.pi * u) ** 2
        q3 = -q2 + k
        info = fk_leg(q2, q3)
        return dict(s=info["palm"][0], q2=q2, q3=q3, tilt=q2 + q3, sup=sup,
                    closed=False, phase=phase, u=u, info=info, px_world=None)
    q2 = q2_of_s(s)
    return dict(s=s, q2=q2, q3=-q2, tilt=0.0, sup=sup, closed=sup,
                phase=phase, u=u, info=fk_leg(q2, -q2), px_world=None)


def support_q2(t: float, leg: str):
    """只判断"是否支撑相"和"支撑相时的 q2"，不碰 body_z（避免递归）。"""
    if t < T_WALK:
        return True, 0.0
    off = 0.0 if leg == "A" else TC / 2.0
    ph = (t - T_WALK + off) % TC
    if ph >= TFIX:
        return False, None
    u = ph / TFIX
    s = S_GRASP + (S_RELEASE - S_GRASP) * u
    return True, q2_of_s(s)


def body_z(t: float) -> float:
    """base_link 的世界 z（使支撑腿掌心落在 Z_PALM）。"""
    if t < T_WALK:
        return Z_PALM - HIP_Z + d_of_q2(0.0)
    ds = []
    for lg in ("A", "B"):
        sup, q2 = support_q2(t, lg)
        if sup:
            ds.append(d_of_q2(q2))
    if not ds:
        ds = [d_of_q2(0.0)]
    return Z_PALM - HIP_Z + sum(ds) / len(ds)


def world(t: float, leg: str) -> tuple[dict, dict, float, float]:
    """世界坐标下的关节点（x,z）。"""
    st = leg_state(t, leg)
    X, Z = V * t, body_z(t)
    pts = {k: (X + HIP_X[leg] + v[0], Z + HIP_Z + v[1])
           for k, v in st["info"].items() if k in ("y1", "p1", "p2", "y2", "palm")}
    return pts, st, X, Z


# ─────────────────────────── 自检 ───────────────────────────


def check(samples: int = 500) -> None:
    print(f"参数  v={V:.0f} mm/s   L={L_STEP:.0f} mm/支撑相   Tfix={TFIX:.3f} s   "
          f"Tfly={TFLY:.3f} s   Tc={TC:.3f} s   overlap={OVERLAP:.3f} s   duty={DUTY:.3f}")
    print(f"      s: {S_GRASP:+.1f} → {S_RELEASE:+.1f} mm    "
          f"q2: {math.degrees(q2_of_s(S_GRASP)):+.1f}° → {math.degrees(q2_of_s(S_RELEASE)):+.1f}°")
    print(f"      每周期前进 v·Tc = {V*TC:.0f} mm；基座 x 平均 {V/1000:.3f} m/s")
    zr = d_of_q2(0.0) - min(d_of_q2(q2_of_s(S_GRASP)), d_of_q2(q2_of_s(S_RELEASE)))
    print(f"      机体 z 起伏 {zr:.1f} mm（中段高、两端低）\n")

    errs, tilts, q2s, q3s = [], [], [], []
    for t in np.linspace(T_WALK, T_WALK + TC, samples):
        for leg in ("A", "B"):
            pts, st, X, Z = world(t, leg)
            if not st["sup"]:
                continue
            off = 0.0 if leg == "A" else TC / 2.0
            n = math.floor((t - T_WALK + off) / TC)
            anchor = V * (T_WALK + n * TC - off) + HIP_X[leg] + S_GRASP
            errs.append(abs(pts["palm"][0] - anchor))
            tilts.append(math.degrees(st["tilt"]))
            q2s.append(math.degrees(st["q2"]))
            q3s.append(math.degrees(st["q3"]))
    print(f"支撑相 {len(errs)} 采样：掌心世界位置误差 max {max(errs):.6f} mm；"
          f"掌面 tilt ∈ [{min(tilts):+.3f}°, {max(tilts):+.3f}°]")
    print(f"  q2 ∈ [{min(q2s):+.1f}, {max(q2s):+.1f}]°   q3 ∈ [{min(q3s):+.1f}, {max(q3s):+.1f}]°"
          f"   （软限位 P1 ±110 / P2 −170~+50）")

    print("\n逐点碰撞自检（前 3 项为间隙，>0 即安全）：")
    print(f"{'t':>7}{'掌心−板顶':>10}{'支撑指间隙':>11}{'摆动指间隙':>11}{'腿间中心距':>11}{'判定':>6}")
    bad = 0
    for t in np.linspace(T_WALK, T_WALK + TC, 11):
        pa, sa, X, Z = world(t, "A")
        pb, sb, _, _ = world(t, "B")
        palm_clear = min(pa["palm"][1], pb["palm"][1]) - BOARD_TOP
        grip_gap = FINGER_Y_GRIP - FINGER_W / 2 - BOARD_TH / 2
        open_gap = FINGER_Y_OPEN - FINGER_W / 2 - BOARD_TH / 2
        # 腿间：采样轴线最小距离
        best = 1e9
        for i, (k1, k2) in enumerate((("p1", "p2"), ("p2", "y2"), ("y2", "palm"))):
            for j, (k3, k4) in enumerate((("p1", "p2"), ("p2", "y2"), ("y2", "palm"))):
                for u in np.linspace(0, 1, 9):
                    P = (pa[k1][0] + (pa[k2][0] - pa[k1][0]) * u,
                         pa[k1][1] + (pa[k2][1] - pa[k1][1]) * u)
                    for v in np.linspace(0, 1, 9):
                        Q = (pb[k3][0] + (pb[k4][0] - pb[k3][0]) * v,
                             pb[k3][1] + (pb[k4][1] - pb[k3][1]) * v)
                        best = min(best, math.hypot(P[0] - Q[0], P[1] - Q[1]))
        ok = palm_clear >= 0 and best - SEG_W > 0
        bad += 0 if ok else 1
        print(f"{t:7.2f}{palm_clear:10.2f}{grip_gap:11.2f}{open_gap:11.2f}"
              f"{best:11.1f}{'OK' if ok else 'FAIL':>6}")
    print(f"\n结论：{'全部通过' if bad == 0 else f'{bad} 项不通过'}")
    print("注：手指夹在板的两侧（y=±18 vs 板面 ±12.5），x-z 投影里与板重叠是投影必然，"
          "真实间隙见上图右断面。")


# ─────────────────────────── 渲染 ───────────────────────────


def build():
    import matplotlib
    matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "WenQuanYi Zen Hei",
                                              "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False
    import matplotlib.pyplot as plt

    BG = "#FBFAF6"
    fig = plt.figure(figsize=(13.6, 8.4), facecolor=BG)

    ax = fig.add_axes([0.048, 0.185, 0.600, 0.645])
    ax.set_facecolor(BG)
    ax.set_aspect("equal", adjustable="box")
    ax.tick_params(colors="#8A867A", labelsize=8)
    for sp in ax.spines.values():
        sp.set_color("#D8D4C8")
    ax.set_xlabel("x  (mm，+x = 前进方向)", fontsize=9, color="#6B6A64")
    ax.set_ylabel("z  (mm)", fontsize=9, color="#6B6A64")
    ax.grid(color="#EFEBE1", lw=0.6)

    ax2 = fig.add_axes([0.712, 0.545, 0.250, 0.330])
    ax2.set_facecolor(BG)
    ax2.set_aspect("equal", adjustable="box")
    ax2.tick_params(colors="#8A867A", labelsize=7)
    for sp in ax2.spines.values():
        sp.set_color("#D8D4C8")
    ax2.set_xlabel("y  (mm)", fontsize=8, color="#6B6A64")
    ax2.set_ylabel("z  (mm)", fontsize=8, color="#6B6A64")
    ax2.set_title("断面：支撑腿掌心处（y 方向）", fontsize=9, color="#5F5E5A", pad=4)

    return fig, ax, ax2, BG


COL = {"A": "#1F6FB2", "B": "#C86A18"}


def draw(ax, ax2, t):
    import matplotlib.patches as mp

    ax.clear()
    ax2.clear()
    ax.set_facecolor("#FBFAF6")
    ax2.set_facecolor("#FBFAF6")
    ax.set_aspect("equal", adjustable="box")
    ax2.set_aspect("equal", adjustable="box")
    ax.tick_params(colors="#8A867A", labelsize=8)
    ax2.tick_params(colors="#8A867A", labelsize=7)
    for sp in ax.spines.values():
        sp.set_color("#D8D4C8")
    for sp in ax2.spines.values():
        sp.set_color("#D8D4C8")
    ax.grid(color="#EFEBE1", lw=0.6)
    ax.set_xlabel("x  (mm，+x = 前进方向)", fontsize=9, color="#6B6A64")
    ax.set_ylabel("z  (mm)", fontsize=9, color="#6B6A64")

    X, Z = V * t, body_z(t)

    # ── 板：竖直薄墙，侧视里只填很淡的底，重点画顶面线与板面线 ──
    ax.add_patch(mp.Rectangle((BOARD_X0, BOARD_BOT), BOARD_X1 - BOARD_X0,
                              BOARD_TOP - BOARD_BOT,
                              facecolor="#F3EEE1", edgecolor="none", alpha=0.85, zorder=1))
    # 斜线阴影：明确表示"侧视里这是板体的投影范围"，手指落在其中不等于穿透
    ax.add_patch(mp.Rectangle((BOARD_X0, BOARD_BOT), BOARD_X1 - BOARD_X0,
                              BOARD_TOP - BOARD_BOT, facecolor="none",
                              edgecolor="#CFC8B6", hatch="///", lw=0.0,
                              alpha=0.35, zorder=1))
    ax.plot([BOARD_X0, BOARD_X1], [BOARD_TOP, BOARD_TOP], color="#9A9382", lw=2.0, zorder=2)
    ax.text(BOARD_X1 - 40, BOARD_TOP + 14, "板顶面（比掌心低 15 mm）",
            fontsize=8, color="#8A8474", ha="right", va="bottom")
    ax.text(X - 445, BOARD_TOP - 52,
            "板体：竖直薄墙，厚 25 mm 沿 y\n阴影是侧视投影，指落在其中 ≠ 穿透",
            fontsize=8.2, color="#6E6858", ha="left", va="top", linespacing=1.6,
            bbox=dict(boxstyle="round,pad=0.34", facecolor="#FBFAF6",
                      edgecolor="#DDD7C7", lw=0.6), zorder=9)

    # 历史抓点
    if t >= T_WALK:
        for leg in ("A", "B"):
            off = 0.0 if leg == "A" else TC / 2.0
            n = math.floor((t - T_WALK + off) / TC)
            for k in range(max(n, 0) + 1):
                gx = V * (T_WALK + k * TC - off) + HIP_X[leg] + S_GRASP
                ax.plot([gx], [BOARD_TOP], marker="v", ms=7.5, color="#2E7D32", zorder=8)
                ax.plot([gx, gx], [BOARD_TOP, BOARD_TOP + 26], color="#2E7D32",
                        lw=1.0, alpha=0.7, zorder=2)

    # ── 悬吊 ──
    ax.plot([X, X], [Z + HIP_Z + 40, Z + HIP_Z + 330], color="#A8A292",
            lw=1.3, ls=(0, (7, 5)), zorder=1)
    ax.text(X, Z + HIP_Z + 342, "悬吊（承担 70% 自重 · 悬浮模式随 z）",
            fontsize=8.5, color="#8A867A", ha="center", va="bottom")

    # ── 基座横梁 ──
    ax.add_patch(mp.FancyBboxPatch((X - 235, Z + HIP_Z + 2), 470, 48,
                                   boxstyle="round,pad=0,rounding_size=10",
                                   facecolor="#5A5850", edgecolor="none", zorder=4))
    ax.add_patch(mp.Rectangle((X - 58, Z + HIP_Z + 50), 116, 14,
                              facecolor="#7A776C", edgecolor="none", zorder=4))

    # ── 两条腿 ──
    lw = SEG_W * 0.42      # mm → pt 的近似（等比例图下足够）
    for leg in ("A", "B"):
        pts, st, _, _ = world(t, leg)
        sup = st["sup"]
        col = COL[leg]
        alpha = 1.0 if sup else 0.62
        # 杆件
        for k1, k2, w in (("y1", "p1", 0.86), ("p1", "p2", 0.76),
                          ("p2", "y2", 0.62), ("y2", "palm", 0.55)):
            ax.plot([pts[k1][0], pts[k2][0]], [pts[k1][1], pts[k2][1]],
                    color=col, lw=lw * w, solid_capstyle="round",
                    alpha=alpha, zorder=5)
        # 关节
        for k, sz in (("y1", 30), ("p1", 26), ("p2", 25), ("y2", 22)):
            ax.add_patch(mp.Circle(pts[k], sz / 2, facecolor="#FFFFFF",
                                   edgecolor=col, lw=1.6, alpha=alpha, zorder=6))

        # 掌面（80×8，随 a3 旋转）
        palm = pts["palm"]
        a3 = st["info"]["a3"]
        ang = math.degrees(a3)
        ax.add_patch(mp.Rectangle((palm[0] - PALM_W / 2, palm[1]),
                                  PALM_W, PALM_T, angle=ang, rotation_point="xy",
                                  facecolor=col, edgecolor="#2A2A26", lw=0.8,
                                  alpha=alpha, zorder=7))
        # 手指（两根，侧视里沿 x 各偏 6 mm 画开，只为可辨；真实两者沿 ±y 分列）
        spread = 7.0 if st["closed"] else 13.0   # 张开时侧视里两指也拉开一点
        for dx in (-spread, spread):
            if st["closed"]:
                ax.add_patch(mp.Rectangle((palm[0] + dx - FINGER_W / 2, palm[1] - FINGER_L),
                                          FINGER_W, FINGER_L,
                                          facecolor="#3A3A34", edgecolor="#FFFFFF",
                                          lw=1.1, alpha=1.0, zorder=8))
            else:
                # 摆动相：指已张开、在板两侧滑过，用虚线轮廓表示"不接触"
                ax.add_patch(mp.Rectangle((palm[0] + dx - FINGER_W / 2, palm[1] - FINGER_L),
                                          FINGER_W, FINGER_L, facecolor="#FBFAF6",
                                          edgecolor="#6A665C", lw=1.0, ls=(0, (3, 2)),
                                          alpha=0.9, zorder=8))

    # 掌心坐标标注（用于核对图形与数值一致）
    for leg in ("A", "B"):
        pts, st, _, _ = world(t, leg)
        pm = pts["palm"]
        ax.annotate(f"{leg}({pm[0]:.0f},{pm[1]:.0f})", xy=pm, xytext=(8, -26),
                    textcoords="offset points", fontsize=7.6, color=COL[leg],
                    bbox=dict(boxstyle="round,pad=0.15", facecolor="#FBFAF6",
                              edgecolor="none", alpha=0.85), zorder=10)

    ax.set_xlim(X - 470, X + 500)
    ax.set_ylim(BOARD_TOP - 190, BOARD_TOP + 720)

    # ── 断面图（y-z）：板厚 25，两种指位都画出来
    sup_leg = "A" if leg_state(t, "A")["closed"] else "B"
    pts, st, _, _ = world(t, sup_leg)
    palm_z = pts["palm"][1]
    ax2.add_patch(mp.Rectangle((-BOARD_TH / 2, BOARD_TOP - 150), BOARD_TH, 150,
                               facecolor="#D9D2C0", edgecolor="#9A9382", lw=0.9, zorder=2))
    ax2.add_patch(mp.Rectangle((-PALM_W / 2 * 0.62, palm_z), PALM_W * 0.62, PALM_T,
                               facecolor=COL[sup_leg], edgecolor="#2A2A26",
                               lw=0.8, zorder=3))
    # 实心 = 夹紧（支撑相），虚线 = 张开（摆动相）
    for gap, ls, lbl, zoff in ((FINGER_Y_GRIP, "-", "夹紧 ±18", 0.0),
                               (FINGER_Y_OPEN, (0, (4, 3)), "张开 ±30", 0.0)):
        for sgn in (-1, 1):
            ax2.add_patch(mp.Rectangle((sgn * gap - FINGER_W / 2, palm_z - FINGER_L),
                                       FINGER_W, FINGER_L,
                                       facecolor="#3A3A34" if ls == "-" else "none",
                                       edgecolor="#3A3A34", lw=1.0, ls=ls,
                                       alpha=0.95 if ls == "-" else 0.55, zorder=4))
    ax2.set_xlim(-78, 78)
    ax2.set_ylim(palm_z - 152, palm_z + 96)
    ax2.axhline(BOARD_TOP, color="#9A9382", lw=0.8, ls=":", zorder=5)
    g1 = FINGER_Y_GRIP - FINGER_W / 2 - BOARD_TH / 2
    g2 = FINGER_Y_OPEN - FINGER_W / 2 - BOARD_TH / 2
    ax2.text(0, palm_z + 66, f"夹紧 间隙 {g1:.1f}", fontsize=7.6, color="#2E2D28",
             ha="center")
    ax2.text(0, palm_z + 44, f"张开 间隙 {g2:.1f} mm", fontsize=7.6, color="#6B6A64",
             ha="center")
    ax2.annotate("", xy=(12.5, BOARD_TOP - 26), xytext=(-12.5, BOARD_TOP - 26),
                 arrowprops=dict(arrowstyle="<->", color="#7A7466", lw=0.8), zorder=6)
    ax2.text(0, BOARD_TOP - 34, "板厚 25", fontsize=7.2, color="#5F5B4E", ha="center",
             va="top", zorder=7,
             bbox=dict(boxstyle="round,pad=0.16", facecolor="#FBFAF6",
                       edgecolor="none"))
    _cl = leg_state(t, sup_leg)["closed"]
    ax2.set_title(f"断面：{'夹紧' if _cl else '张开'}状态（y 方向）", fontsize=9,
                  color="#5F5E5A", pad=4)

    return t


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/尺蠖步态_URDF.mp4")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--stills", help="逗号分隔时刻，出 /tmp/v7_*.png")
    ap.add_argument("--check", action="store_true")
    a = ap.parse_args()

    if a.check:
        check()
        return

    fig, ax, ax2, BG = build()
    fig.text(0.030, 0.958, "尺蠖步态 · 严格按 URDF 正解生成的连续轨迹",
             fontsize=17, color="#1C1C1A")
    fig.text(0.030, 0.922,
             f"v = {V:.0f} mm/s · 每支撑相前进 {L_STEP:.0f} mm · Tc = {TC:.2f} s · "
             f"duty = {DUTY:.2f} · 支撑相掌面水平(q2+q3=0) · 掌心世界零平移",
             fontsize=10.5, color="#5F5E5A")

    ttl = fig.text(0.030, 0.878, "", fontsize=12.5, color="#2E2D28")
    sub = fig.text(0.030, 0.850, "", fontsize=10.5, color="#6B6A64")
    info = fig.text(0.718, 0.485, "", fontsize=9.5, color="#3C3B36", va="top",
                    family="monospace")

    fig.text(0.030, 0.074,
             "左图 x-z 侧视（毫米等比例，严格由 URDF 正解逐点算出）。板体在侧视里是投影，"
             "两根手指沿 y 分列板两侧，所以与阴影重叠属必然 —— 真实间隙见右上断面。",
             fontsize=9.5, color="#8A867A")
    fig.text(0.030, 0.038,
             "深色 = 支撑相（夹紧，掌心相对板零平移）；浅色 = 摆动相（张开 30 mm，抬离后沿板滑过）。"
             "绿三角 = 板上历史抓点。",
             fontsize=9.5, color="#8A867A")

    def frame(t):
        draw(ax, ax2, t)
        if t < T_ZERO:
            ttl.set_text("1  全零位（q = 0）")
            sub.set_text("两腿伸直，掌心正好落在板上、掌面水平；双爪张开")
        elif t < T_WALK:
            ttl.set_text("2  双爪闭合 → 双支撑")
            sub.set_text("q=0 即抓取位（掌心深度 619.91 = 板顶位置 + 15）；悬吊承担 70% 自重")
        else:
            sa, sb = leg_state(t, "A"), leg_state(t, "B")
            who = ("A 支撑 · B 摆动" if sa["sup"] and not sb["sup"] else
                   "B 支撑 · A 摆动" if sb["sup"] and not sa["sup"] else "双支撑")
            ttl.set_text(f"3  连续行走（每周期前进 {V*TC:.0f} mm）")
            tilts = [math.degrees(x["tilt"]) for x in (sa, sb) if not x["sup"]]
            tmax = max((abs(v) for v in tilts), default=0.0)
            sub.set_text(f"{who}　·　支撑相 tilt = 0°　·　摆动相 tilt ≤ {tmax:.0f}°（爪张开，不接触板）")
        sa, sb = leg_state(t, "A"), leg_state(t, "B")
        info.set_text("\n".join([
            f"t        {t:7.2f} s",
            f"x_base   {V*t:7.1f} mm",
            f"z_base   {body_z(t):7.1f} mm",
            f"pitch      0.0 deg",
            "",
            f"A {sa['phase']:<8s}",
            f"  q2  {math.degrees(sa['q2']):+7.2f} deg",
            f"  q3  {math.degrees(sa['q3']):+7.2f} deg",
            f"  tilt{math.degrees(sa['tilt']):+7.2f} deg",
            f"B {sb['phase']:<8s}",
            f"  q2  {math.degrees(sb['q2']):+7.2f} deg",
            f"  q3  {math.degrees(sb['q3']):+7.2f} deg",
            f"  tilt{math.degrees(sb['tilt']):+7.2f} deg",
        ]))
        fig.canvas.draw()

    if a.stills:
        for tok in a.stills.split(","):
            t = float(tok)
            frame(t)
            p = f"/tmp/v7_{t:.1f}.png"
            fig.savefig(p, facecolor=BG, dpi=110)
            print("saved", p)
        return

    import imageio_ffmpeg
    n = int(T_END * a.fps)
    frame(0.0)
    w, h = fig.canvas.get_width_height()
    w -= w % 2
    h -= h % 2
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    wr = imageio_ffmpeg.write_frames(a.out, (w, h), fps=a.fps, codec="libx264",
                                     pix_fmt_in="rgb24", pix_fmt_out="yuv420p")
    wr.send(None)
    for i in range(n):
        t = i / a.fps
        frame(t)
        buf = np.asarray(fig.canvas.buffer_rgba())[:h, :w, :3]
        wr.send(np.ascontiguousarray(buf).tobytes())
        if i % 45 == 0:
            print(f"  {i}/{n}  t={t:.1f}s")
    wr.close()
    print("视频 →", a.out)


if __name__ == "__main__":
    main()
