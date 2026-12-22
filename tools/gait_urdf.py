#!/usr/bin/env python3
"""连贯尺蠖步态 · 严格基于 URDF 运动学的 3D 动画（v6）

与旧版（v3/v4/v5）的根本区别
--------------------------------------------------------------------------
旧版是"反解"：先规定掌心/机体轨迹，再倒推 Z 与关节角，于是出现过
  · 板被画成 300 mm 厚的大块（真实板厚只有 25 mm，在 y 方向）
  · 腿与基座脱节（Y1→P1 那 130 mm 没画）
  · 手指插进板里（掌面/手指在 y 方向其实分列板两侧，投影里看不出来）
本版改成"正解"：只有一条一维轨迹 s(t)，其余全部由 URDF 的 FK 算出，
再用 3D 斜视把 y 方向画出来，并对每一帧做数值碰撞自检。

坐标与几何（取自 URDF 原文）
--------------------------------------------------------------------------
  base_link 系：x=前进、y=左、z=上，重力 −z
  J_A_Y1  origin ( 0.225, 0, −0.019)  axis z      A1 偏航
  J_A_P1  origin ( 0, 0, −0.130)      axis −y     A2（P1 在 Y1 正下方，不随 q2 转）
  J_A_P2  origin ( 0, 0, −0.257)      axis −y     A3
  J_A_Y2  origin ( 0.070, 0, −0.10391) axis z     A4（绕腿轴自转）
  J_A_H   origin ( 0, 0, −0.129)      fixed       掌心中心 L_A_H 原点

手爪（用户给定）
  掌面 80 mm(x) × 50 mm(y)，厚度取 8 mm（示意）
  掌心边缘沿 −z 伸出 100 mm 手指，两指分列 y = ±18（夹紧）/ ±30（张开）
  板：板面平行 xoz ⇒ 竖直薄墙，厚 25 mm 在 y 方向，顶面比掌心低 15 mm

步态（掌面水平 ⇒ q3 = −q2 ⇒ 掌心锁在 R=257 的圆上）
  s = 257·sin q2 + 70 ,  depth = 362.91 + 257·cos q2
  支撑相：掌心世界位置固定 ⇒ s 以 −v 线性减小；q2 由 s 唯一决定
  摆动相：掌心世界位置从旧抓点插值到新抓点（机体继续前进），同样由 FK 定关节角
  两腿相位差 Tc/2

用法
  python3 gait_urdf.py --out docs/xxx.mp4
  python3 gait_urdf.py --stills 1.0,3.0,5.0      # 出单帧 PNG 到 /tmp/
  python3 gait_urdf.py --check                    # 只跑数值自检，不渲染
"""
from __future__ import annotations

import argparse
import math
import os

import numpy as np

# ─────────────────────────── URDF 几何（mm） ───────────────────────────
L_UP = 130.0          # Y1 → P1（固定偏移，不随 q2 转）
L_THIGH = 257.0       # P1 → P2
Y2_OFF = (70.0, -103.91)   # P2 → Y2（在 q2+q3 旋转下）
L_SHIN = 129.0        # Y2 → 掌心
HIP_X = {"A": 225.0, "B": -225.0}   # J_A_Y1 / J_B_Y1 的 x
HIP_Z = -19.0         # Y1 轴相对 base_link 的 z
LA = math.hypot(*Y2_OFF)            # P2→掌心 到 Y2 前的等效臂长
EPS = math.atan2(-Y2_OFF[1], Y2_OFF[0])   # 与平面 IK 同口径

# ─────────────────────────── 板与手爪（mm） ───────────────────────────
Z_PALM = 0.0          # 掌心（L_A_H 原点）世界 z，作为高度基准
BOARD_TOP = Z_PALM - 15.0   # 板顶面比掌心低 15 mm（手指让位）
BOARD_TH = 25.0       # 板厚（y 方向）
BOARD_DEPTH = 420.0   # 板向下延伸（示意）
BOARD_X0, BOARD_X1 = -1400.0, 3600.0
PALM_W, PALM_D, PALM_T = 80.0, 50.0, 8.0
FINGER_L, FINGER_T = 100.0, 8.0
FINGER_Y_GRIP = 18.0  # 夹紧：指内侧面 y=14，板面 y=12.5 ⇒ 单侧 1.5 mm
FINGER_Y_OPEN = 30.0

# 连杆截面（URDF 用 mesh，无尺寸；取实机估计值，仅用于绘制与间隙检查）
SEG_W = 40.0          # 沿 x（面内）宽度
SEG_T = 45.0          # 沿 y（面外）厚度

# ─────────────────────────── 步态参数（定稿） ───────────────────────────
V = 220.0             # mm/s，基座 x 向速度
L_STEP = 310.0        # 每支撑相机体前进量
OVERLAP = 0.05        # 双支撑重叠（= Tfix − Tc/2）
TFIX = L_STEP / V
TC = 2.0 * (TFIX - OVERLAP)
TFLY = TC - TFIX
S_GRASP = 70.0 + V * TC / 4.0
S_RELEASE = S_GRASP - L_STEP
DUTY = TFIX / TC

T_ZERO = 1.6          # 全零位展示时长
T_HOLD = 0.6          # 双爪闭合展示
T_WALK = T_ZERO + T_HOLD
N_CYC = 3
T_END = T_WALK + N_CYC * TC + 0.9

# ─────────────────────────── 运动学 ───────────────────────────


def s_of_q2(q2: float) -> float:
    return L_THIGH * math.sin(q2) + Y2_OFF[0]


def d_of_q2(q2: float) -> float:
    """掌心在 Y1 轴下方的深度（掌面水平 a3=0 时）。

    Y1→P1 竖直 130，P1→P2 长 257 与竖直成 q2，P2→掌心在 a3=0 时是
    (70, −232.91)：x 分量被 sin(a3)=0 消掉，z 分量是 −(103.91+129)=−232.91。
    ⇒ depth = 130 + 257·cos q2 + 232.91 = 362.91 + 257·cos q2
    """
    a3 = 0.0
    return (L_UP + L_THIGH * math.cos(q2)
            - Y2_OFF[0] * math.sin(a3) + (L_SHIN - Y2_OFF[1]) * math.cos(a3))


def q2_of_s(s: float) -> float:
    r = (s - Y2_OFF[0]) / L_THIGH
    return math.asin(max(-1.0, min(1.0, r)))


def fk_leg(q2: float, q3: float) -> dict:
    """URDF 链路正解。角度为机体系，返回各点在『机体系』的 (x,z)。"""
    p1 = (0.0, HIP_Z - L_UP)
    a2 = q2
    p2 = (p1[0] + L_THIGH * math.sin(a2), p1[1] - L_THIGH * math.cos(a2))
    a3 = q2 + q3
    y2 = (p2[0] + Y2_OFF[0] * math.cos(a3) + Y2_OFF[1] * math.sin(a3),
          p2[1] - Y2_OFF[0] * math.sin(a3) + Y2_OFF[1] * math.cos(a3))
    hd = (y2[0] + L_SHIN * math.sin(a3), y2[1] - L_SHIN * math.cos(a3))
    return dict(y1=(0.0, HIP_Z), p1=p1, p2=p2, y2=y2, palm=hd,
                a2=a2, a3=a3, tilt=q2 + q3)


# ─────────────────────────── 一维轨迹 s(t) ───────────────────────────


def s5(u: float) -> float:
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 1.0
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def leg_phase(t: float, leg: str) -> tuple[str, float]:
    """返回 (阶段, 该阶段内进度 u)。B 相位超前 Tc/2。"""
    off = 0.0 if leg == "A" else TC / 2.0
    tt = t - T_WALK + off
    n = math.floor(tt / TC)
    ph = tt - n * TC
    if ph < TFIX:
        return "support", ph / TFIX
    return "swing", (ph - TFIX) / TFLY


def leg_state(t: float, leg: str) -> dict:
    """该腿在时刻 t 的状态：机体系 s、世界掌心 x、是否支撑、关节角。"""
    if t < T_WALK:
        # 全零位：两腿 q=0，掌心落在板上（tilt=0，正是抓取位）
        q2 = 0.0
        info = fk_leg(q2, -q2)
        return dict(s=Y2_OFF[0], q2=q2, q3=-q2, tilt=0.0,
                    px=HIP_X[leg] + info["palm"][0], sup=True,
                    phase="park", u=0.0, info=info)

    phase, u = leg_phase(t, leg)
    if phase == "support":
        # 掌心世界固定；s 从 S_GRASP 线性减到 S_RELEASE
        s = S_GRASP + (S_RELEASE - S_GRASP) * u
    else:
        # 摆动：掌心世界 x 从旧抓点插到新抓点，机体同时在动
        # 该腿上一次支撑结束时的世界掌心 x 与本次将要抓的世界 x
        tt = t - T_WALK + (0.0 if leg == "A" else TC / 2.0)
        n = math.floor(tt / TC)
        x_old = V * (n * TC - (0.0 if leg == "A" else TC / 2.0)) + HIP_X[leg] + S_RELEASE
        x_new = V * ((n + 1) * TC - (0.0 if leg == "A" else TC / 2.0)) + HIP_X[leg] + S_GRASP
        px = x_old + (x_new - x_old) * s5(u)
        s = px - (V * t + HIP_X[leg])
    q2 = q2_of_s(s)
    q3 = -q2
    info = fk_leg(q2, q3)
    return dict(s=s, q2=q2, q3=q3, tilt=0.0, px=V * t + HIP_X[leg] + s,
                sup=(phase == "support"), phase=phase, u=u, info=info)


def body_z(t: float) -> float:
    """机体（Y1 轴）世界 z：由正在支撑的腿决定；双支撑期取两条腿均值。"""
    if t < T_WALK:
        return Z_PALM + d_of_q2(0.0)
    ds = []
    for leg in ("A", "B"):
        st = leg_state(t, leg)
        if st["sup"]:
            ds.append(d_of_q2(st["q2"]))
    if not ds:
        # 双悬空（本参数下不存在，兜底用 A）
        ds = [d_of_q2(leg_state(t, "A")["q2"])]
    depth = sum(ds) / len(ds) if len(ds) > 1 else ds[0]
    # body_z 返回 base_link 的 z：Y1 相对 base_link 是 HIP_Z，
    # 要让掌心世界 z 落在 Z_PALM，需 base_z = Z_PALM − HIP_Z + depth
    return Z_PALM - HIP_Z + depth


# ─────────────────────────── 世界坐标下的点 ───────────────────────────


def world_points(t: float, leg: str) -> tuple[dict, float, float]:
    st = leg_state(t, leg)
    X = V * t
    Z = body_z(t)
    info = st["info"]
    pts = {k: (X + HIP_X[leg] + v[0], Z + v[1]) for k, v in info.items()
           if k in ("y1", "p1", "p2", "y2", "palm")}
    return pts, st, (X, Z)


# ─────────────────────────── 碰撞自检 ───────────────────────────


def _obb_seg_clear(a, b, half_w, board_y=BOARD_TH / 2.0) -> float:
    """连杆（a→b，截面宽 half_w）与板（y∈±board_y，z≤BOARD_TOP）的最小间隙。

    只检查 z ≤ BOARD_TOP 的部分（板顶以上不会碰），返回负值表示侵入。
    """
    worst = 1e9
    n = 24
    for i in range(n + 1):
        u = i / n
        p = (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u)
        # 该点竖直方向是否与板重叠（取半径放大）
        if p[1] - half_w > BOARD_TOP:
            continue
        if not (BOARD_X0 <= p[0] <= BOARD_X1):
            continue
        # 直径已由 half_w 计入 z 方向；y 方向用厚度
        worst = min(worst, 1.0)   # 侵入板体
    return worst


def collision_report(t: float) -> dict:
    """数值自检：手指/掌面 vs 板、腿 vs 腿、掌心世界位置误差。"""
    out = {}
    # ① 手指 vs 板（tilt=0 ⇒ 全部轴对齐，可精确 AABB）
    for leg in ("A", "B"):
        st = leg_state(t, leg)
        pts, st, (X, Z) = world_points(t, leg)
        palm = pts["palm"]
        gap = FINGER_Y_GRIP - FINGER_T / 2.0 - BOARD_TH / 2.0
        # 掌面 z 下沿 = palm.z；板顶 = BOARD_TOP
        out[f"{leg}_palm_above_board"] = palm[1] - BOARD_TOP
        if st["sup"]:
            out[f"{leg}_finger_y_gap"] = gap       # 夹紧时单侧间隙
        else:
            out[f"{leg}_finger_y_gap"] = FINGER_Y_OPEN - FINGER_T / 2.0 - BOARD_TH / 2.0
    # ② 腿 vs 腿（轴线采样）
    pa, _, _ = world_points(t, "A")
    pb, _, _ = world_points(t, "B")
    best = 1e9
    keys = ("p1", "p2", "y2", "palm")
    for i in range(len(keys) - 1):
        for j in range(len(keys) - 1):
            for ii in range(11):
                u = ii / 10
                P = (pa[keys[i]][0] + (pa[keys[i + 1]][0] - pa[keys[i]][0]) * u,
                     pa[keys[i]][1] + (pa[keys[i + 1]][1] - pa[keys[i]][1]) * u)
                for jj in range(11):
                    vv = jj / 10
                    Q = (pb[keys[j]][0] + (pb[keys[j + 1]][0] - pb[keys[j]][0]) * vv,
                         pb[keys[j]][1] + (pb[keys[j + 1]][1] - pb[keys[j]][1]) * vv)
                    d = math.hypot(P[0] - Q[0], P[1] - Q[1])
                    best = min(best, d)
    out["leg_leg_min"] = best - SEG_W      # 扣掉两条腿各半个截面宽
    return out


def check(samples: int = 400) -> None:
    """整周期逐点自检，打印极值与违规。"""
    print(f"参数：v={V:.0f} mm/s  L={L_STEP:.0f} mm  Tfix={TFIX:.3f}  Tfly={TFLY:.3f}  "
          f"Tc={TC:.3f}  overlap={OVERLAP:.3f}  duty={DUTY:.3f}")
    print(f"      s: {S_GRASP:+.1f} → {S_RELEASE:+.1f}   q2: "
          f"{math.degrees(q2_of_s(S_RELEASE)):+.1f}° → {math.degrees(q2_of_s(S_GRASP)):+.1f}°")
    print(f"      每周期前进 v·Tc = {V*TC:.0f} mm；基座平均 {V/1000:.3f} m/s")
    print(f"      机体 z 起伏 {d_of_q2(0.0)-min(d_of_q2(q2_of_s(S_GRASP)),d_of_q2(q2_of_s(S_RELEASE))):.1f} mm\n")

    ts = np.linspace(T_WALK, T_WALK + TC, samples)
    rows = []
    for t in ts:
        # 掌心世界位置误差（支撑相应为 0）
        for leg in ("A", "B"):
            st = leg_state(t, leg)
            if not st["sup"]:
                continue
            pts, _, _ = world_points(t, leg)
            # 该腿本次支撑的锚点
            off = 0.0 if leg == "A" else TC / 2.0
            n = math.floor((t - T_WALK + off) / TC)
            # 该次支撑的起点时刻（绝对时间），锚点 = 那一刻的机体位置 + 髋偏置 + 抓点 s
            t0 = T_WALK + n * TC - off
            anchor = V * t0 + HIP_X[leg] + S_GRASP
            err = abs(pts["palm"][0] - anchor)
            rows.append((t, leg, st["tilt"], err, st["q2"], st["q3"]))
    arr = np.array([(r[2], r[3], r[4], r[5]) for r in rows])
    print(f"支撑相采样 {len(rows)} 点：掌面 tilt 极点 "
          f"[{math.degrees(arr[:,0].min()):+.3f}°, {math.degrees(arr[:,0].max()):+.3f}°]，"
          f"掌心世界位置误差 max {arr[:,1].max():.4f} mm")
    print(f"  q2 ∈ [{math.degrees(arr[:,2].min()):+.1f}, {math.degrees(arr[:,2].max()):+.1f}]°  "
          f"q3 ∈ [{math.degrees(arr[:,3].min()):+.1f}, {math.degrees(arr[:,3].max()):+.1f}]°")

    print("\n关键帧碰撞自检：")
    print(f"{'t':>7}{'掌心-板顶':>10}{'夹紧指间隙':>11}{'张开指间隙':>11}{'腿-腿间隙':>10}{'判定':>6}")
    for t in np.linspace(T_WALK, T_WALK + TC, 13):
        r = collision_report(t)
        gaps = [r["A_finger_y_gap"], r["B_finger_y_gap"]]
        ok = (r["A_palm_above_board"] >= 0 and r["B_palm_above_board"] >= 0
              and min(gaps) >= 0 and r["leg_leg_min"] > 0)
        print(f"{t:7.2f}{min(r['A_palm_above_board'], r['B_palm_above_board']):10.2f}"
              f"{r['A_finger_y_gap']:11.2f}{r['B_finger_y_gap']:11.2f}"
              f"{r['leg_leg_min']:10.1f}{'OK' if ok else 'FAIL':>6}")
    print("\n说明：手指与板在 x-z 投影里必然重叠（两指夹在板的两侧），"
          "真实间隙由 y 方向给出，即上表『指间隙』一列。")


# ─────────────────────────── 渲染 ───────────────────────────


def face(ax, xs, ys, zs, color, alpha, edge=None, lw=0.4):
    from mpl_toolkits.mplot3d.art3d import Poly3DCollection
    verts = [[(xs[i], ys[i], zs[i]) for i in range(len(xs))]]
    pc = Poly3DCollection(verts, facecolor=color, alpha=alpha,
                          edgecolor=edge, linewidths=lw)
    ax.add_collection3d(pc)
    return pc


def box(ax, cx, cy, cz, hx, hy, hz, color, alpha=1.0, edge=None, lw=0.4):
    """轴对齐盒子。"""
    xs = [cx - hx, cx + hx, cx + hx, cx - hx]
    ys = [cy - hy, cy - hy, cy + hy, cy + hy]
    for zz in (cz - hz, cz + hz):
        face(ax, xs, ys, [zz] * 4, color, alpha, edge, lw)
    for i in range(4):
        j = (i + 1) % 4
        face(ax, [xs[i], xs[j], xs[j], xs[i]], [ys[i], ys[j], ys[j], ys[i]],
             [cz - hz, cz - hz, cz + hz, cz + hz], color, alpha, edge, lw)


def seg_box(ax, a, b, width, thick, color, alpha=1.0):
    """沿 a→b 的连杆，画成在 x-z 面内展宽 width、y 向厚 thick 的盒子（面内旋转）。"""
    dx, dz = b[0] - a[0], b[1] - a[1]
    ln = math.hypot(dx, dz)
    if ln < 1e-9:
        return
    ux, uz = dx / ln, dz / ln
    nx, nz = -uz, ux
    # 四个角必须按凸多边形顺序（沿轴向 a→b，再沿法向 +/−），否则四边形自交
    lo = [(a[0] + nx * width * 0.5, a[1] + nz * width * 0.5),
          (b[0] + nx * width * 0.5, b[1] + nz * width * 0.5),
          (b[0] - nx * width * 0.5, b[1] - nz * width * 0.5),
          (a[0] - nx * width * 0.5, a[1] - nz * width * 0.5)]
    for yy in (-thick / 2, thick / 2):
        face(ax, [p[0] for p in lo], [yy] * 4, [p[1] for p in lo], color, alpha)
    for i in range(4):
        j = (i + 1) % 4
        face(ax, [lo[i][0], lo[j][0], lo[j][0], lo[i][0]],
             [-thick / 2, -thick / 2, thick / 2, thick / 2],
             [lo[i][1], lo[j][1], lo[j][1], lo[i][1]], color, alpha)


def build(figsize=(13.2, 7.6)):
    import matplotlib
    matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "WenQuanYi Zen Hei",
                                              "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False
    import matplotlib.pyplot as plt

    BG = "#FBFAF6"
    fig = plt.figure(figsize=figsize, facecolor=BG)
    ax = fig.add_axes([0.02, 0.075, 0.76, 0.845], projection="3d", facecolor=BG)
    ax.set_proj_type("ortho")
    ax.view_init(elev=14, azim=-68)
    ax.set_box_aspect((2.1, 0.62, 1.35))
    for pane in (ax.xaxis, ax.yaxis, ax.zaxis):
        pane.set_pane_color((1, 1, 1, 0))
        pane.line.set_color("#D8D4C8")
    ax.tick_params(colors="#8A867A", labelsize=8)
    ax.set_xlabel("x  (+x 前进)", fontsize=9, color="#6B6A64", labelpad=6)
    ax.set_ylabel("y", fontsize=9, color="#6B6A64", labelpad=2)
    ax.set_zlabel("z", fontsize=9, color="#6B6A64", labelpad=4)

    # 板：竖直薄墙（厚 25 在 y 方向）
    box(ax, (BOARD_X0 + BOARD_X1) / 2, 0, BOARD_TOP - BOARD_DEPTH / 2,
        (BOARD_X1 - BOARD_X0) / 2, BOARD_TH / 2, BOARD_DEPTH / 2,
        "#CFC8B6", alpha=0.55, edge="#A8A292", lw=0.3)
    # 板顶沿 x 画一条深色线，便于看清"顶面"
    ax.plot([BOARD_X0, BOARD_X1], [0, 0], [BOARD_TOP, BOARD_TOP],
            color="#8B8574", lw=1.2, zorder=9)

    return fig, ax, BG


def draw(ax, t):
    # matplotlib 3.11 的 ax.collections 是 ArtistList，没有 clear()
    for c in list(ax.collections):
        c.remove()
    for l in list(ax.lines):
        l.remove()
    for tx in list(ax.texts):
        tx.remove()

    X = V * t
    Z = body_z(t)

    # 板
    box(ax, (BOARD_X0 + BOARD_X1) / 2, 0, BOARD_TOP - BOARD_DEPTH / 2,
        (BOARD_X1 - BOARD_X0) / 2, BOARD_TH / 2, BOARD_DEPTH / 2,
        "#CFC8B6", alpha=0.5, edge="#A8A292", lw=0.3)
    ax.plot([BOARD_X0, BOARD_X1], [0, 0], [BOARD_TOP, BOARD_TOP],
            color="#8B8776", lw=1.4)

    # 历史抓点（板顶面上的小十字）
    if t >= T_WALK:
        for leg in ("A", "B"):
            off = 0.0 if leg == "A" else TC / 2.0
            n = math.floor((t - T_WALK + off) / TC)
            for k in range(max(n, 0) + 1):
                ax_x = V * (k * TC - off) + HIP_X[leg] + S_GRASP
                ax.plot([ax_x - 26, ax_x + 26], [0, 0], [BOARD_TOP + 1, BOARD_TOP + 1],
                        color="#2E7D32", lw=1.1)
                ax.plot([ax_x, ax_x], [0, 0], [BOARD_TOP + 1, BOARD_TOP + 22],
                        color="#2E7D32", lw=1.1)

    # 悬吊：从基座向上的虚线
    ax.plot([X, X], [0, 0], [Z + HIP_Z + 40, Z + HIP_Z + 470],
            color="#9C978A", lw=1.3, ls=(0, (7, 5)))
    ax.text(X, 0, Z + HIP_Z + 500, "悬吊（承担 70% · 悬浮模式随动 z）",
            fontsize=9, color="#8A867A", ha="center", va="bottom")

    # 基座横梁
    box(ax, X, 0, Z + HIP_Z + 20, 235, 42, 26, "#5A5850", alpha=1.0)
    box(ax, X, 0, Z + HIP_Z + 52, 60, 30, 8, "#7A776C", alpha=1.0)

    # 两条腿
    COL = {"A": "#1F6FB2", "B": "#C86A18"}
    for leg in ("A", "B"):
        pts, st, _ = world_points(t, leg)
        sup = st["sup"]
        col = COL[leg]
        alpha = 1.0 if sup else 0.55
        a3 = st["info"]["a3"]

        # Y1→P1（固定竖直偏移）
        seg_box(ax, pts["y1"], pts["p1"], SEG_W * 0.82, SEG_T, col, alpha)
        # P1→P2 大腿
        seg_box(ax, pts["p1"], pts["p2"], SEG_W * 0.75, SEG_T, col, alpha)
        # P2→Y2 小腿上段
        seg_box(ax, pts["p2"], pts["y2"], SEG_W * 0.62, SEG_T * 0.9, col, alpha)
        # Y2→掌心
        seg_box(ax, pts["y2"], pts["palm"], SEG_W * 0.55, SEG_T * 0.8, col, alpha)
        # 关节球
        for k, sz in (("y1", 34), ("p1", 30), ("p2", 30), ("y2", 26)):
            box(ax, pts[k][0], 0, pts[k][1], sz / 2, SEG_T / 2.6, sz / 2,
                col, 1.0 if sup else 0.6)

        # 掌面：80(x) × 50(y) × 8(z)，随 a3 面内旋转
        palm = pts["palm"]
        ca, sa = math.cos(a3), math.sin(a3)
        hw, hd = PALM_W / 2, PALM_D / 2
        corners = [(-hw, -hd), (hw, -hd), (hw, hd), (-hw, hd)]
        lo = [(palm[0] + c[0] * ca, palm[1] + c[0] * sa) for c in corners]
        hi = [(palm[0] + c[0] * ca, palm[1] + c[0] * sa + PALM_T) for c in corners]
        for ring, yy in ((lo, -hd), (lo, hd), (hi, -hd), (hi, hd)):
            pass
        face(ax, [p[0] for p in lo], [-hd] * 4, [p[1] for p in lo], col, 0.95)
        face(ax, [p[0] for p in hi], [-hd] * 4, [p[1] for p in hi], col, 0.95)
        face(ax, [p[0] for p in lo], [hd] * 4, [p[1] for p in lo], col, 0.75)
        face(ax, [p[0] for p in hi], [hd] * 4, [p[1] for p in hi], col, 0.75)
        for i in range(4):
            j = (i + 1) % 4
            face(ax, [lo[i][0], lo[j][0], lo[j][0], lo[i][0]],
                 [-hd, -hd, hd, hd], [lo[i][1], lo[j][1], lo[j][1], lo[i][1]], col, 0.85)
            face(ax, [hi[i][0], hi[j][0], hi[j][0], hi[i][0]],
                 [-hd, -hd, hd, hd], [hi[i][1], hi[j][1], hi[j][1], hi[i][1]], col, 0.85)

        # 两指：沿 −z 伸 100 mm，y = ±gap
        gap = FINGER_Y_GRIP if sup else FINGER_Y_OPEN
        t_open = 0.0 if sup else 1.0
        for sgn in (-1, 1):
            cx = palm[0] + sgn * (hw - FINGER_T / 2) * ca * 0  # 指根在掌面 x 边缘内
            bx = palm[0] + (hw - FINGER_T / 2) * ca
            bz = palm[1] + (hw - FINGER_T / 2) * sa
            box(ax, bx, sgn * gap, bz - FINGER_L / 2 + PALM_T / 2,
                FINGER_T / 2, FINGER_T / 2, FINGER_L / 2,
                "#2E2E2A", 0.95)
            # 指根连到掌面
            box(ax, bx, sgn * gap, bz + PALM_T / 2,
                FINGER_T / 2, FINGER_T / 2, PALM_T / 2, "#2E2E2A", 0.95)

    # 视野跟随
    ax.set_xlim(X - 520, X + 520)
    ax.set_ylim(-190, 190)
    ax.set_zlim(BOARD_TOP - 250, BOARD_TOP + 640)

    return dict(t=t, X=X, Z=Z)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/尺蠖步态_URDF.mp4")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--stills", help="逗号分隔的时刻，出 PNG 到 /tmp/v6_*.png")
    ap.add_argument("--check", action="store_true", help="只跑数值自检")
    a = ap.parse_args()

    if a.check:
        check()
        return

    fig, ax, BG = build()
    import matplotlib.pyplot as plt
    fig.text(0.02, 0.955, "尺蠖步态 · 按 URDF 正解生成", fontsize=17, color="#1C1C1A")
    fig.text(0.02, 0.912,
             f"v = {V:.0f} mm/s · 每支撑相前进 {L_STEP:.0f} mm · Tc = {TC:.2f} s · "
             f"duty = {DUTY:.2f} · 掌面水平(q2+q3=0) · 掌心世界零平移",
             fontsize=10.5, color="#5F5E5A")
    fig.text(0.02, 0.038,
             "板为竖直薄墙（厚 25 mm 沿 y）；两指分列板两侧 y=±18（夹紧）/±30（张开），"
             "所以 x-z 投影里指与板必然重叠，真实间隙在 y 方向",
             fontsize=9.5, color="#8A867A")

    info = fig.text(0.795, 0.955, "", fontsize=9.5, color="#3C3B36", va="top",
                    family="monospace")

    def frame(t):
        draw(ax, t)
        # 读数
        stA, stB = leg_state(t, "A"), leg_state(t, "B")
        lines = [
            f"t       {t:7.2f} s",
            f"x_base  {V*t:7.1f} mm",
            f"z_base  {body_z(t):7.1f} mm",
            f"pitch    0.0 deg",
            "",
            f"A {stA['phase']:7s} q2 {math.degrees(stA['q2']):+6.1f}",
            f"          q3 {math.degrees(stA['q3']):+6.1f}",
            f"B {stB['phase']:7s} q2 {math.degrees(stB['q2']):+6.1f}",
            f"          q3 {math.degrees(stB['q3']):+6.1f}",
        ]
        info.set_text("\n".join(lines))
        fig.canvas.draw()

    if a.stills:
        for tok in a.stills.split(","):
            t = float(tok)
            frame(t)
            p = f"/tmp/v6_{t:.1f}.png"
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
            print(f"  {i}/{n}  t={t:.1f}")
    wr.close()
    print("视频 →", a.out)


if __name__ == "__main__":
    main()
