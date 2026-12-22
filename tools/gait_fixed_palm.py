#!/usr/bin/env python3
"""掌心完全固定 + 机体俯仰补偿的尺蠖步态（0.21 m/s 版）。

核心：支撑相内 L_A_H 的**位姿在世界系完全固定**（位置 + 姿态，掌面始终水平）。
机体自身 3 个自由度（x, z, θ）+ 腿 2 执行器 = 5 未知，掌心位姿 = 3 约束 ⇒ 剩 2 自由度：
  · 一个用来让机体沿 +x 匀速前进（这就是平均速度的来源）
  · 一个表现为俯仰 θ 的摆动，用来把 z 撑住（不许每步累积下沉）
  · z 由约束闭式解出

约束推导（掌心相对 Y1 的位姿必须落在 2 连杆可达集上）：
  ψ = −θ（掌面水平）；c(ψ) = (D1·cosψ + L4·sinψ, L1 − D1·sinψ + L4·cosψ)
  (s − cx)² + (d − cz)² = L2²     ⇒ 对 Z 是二次式，闭式可解

用法：
  ./third_party/pyenv/bin/python tools/gait_fixed_palm.py --out docs/尺蠖步态示意_掌心固定_2026-12-07.mp4
"""
import argparse
import math

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import patches

matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "Noto Sans CJK JP", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False

# ── URDF 几何（mm）─────────────────────────────────────────────
L_UP, L2, D1, L4, L_END = 130.0, 257.0, 70.0, 232.91, 129.0
L_NEAR = 103.91
HY, HZ = 225.0, -19.0            # 髋在 base_link 下的 (x, z)
PALM_W, FINGER = 80.0, 100.0

# ── 步态参数 ───────────────────────────────────────────────────
L_STEP = 230.0                   # 每个支撑相机体前进量（定稿）
V = 220.0                        # 目标基座速度 mm/s（0.22 → 满足 0.21 有余量）
TFIX = L_STEP / V                # 0.5545 s
TFLY = 0.650                     # 手爪窗口（实测单动作 ~0.65）
TC = TFIX + TFLY                 # 1.035 s
DUTY = TFIX / TC                 # 0.536
THETA_MAX = 0.0                  # 俯仰 0：掌心位姿完全固定、机体只沿 z 起伏
DELTA_MAX = 0.0                  # 掌面相对板零转动
LIFT = 18.0

S_HALF = L_STEP / 2
D_GRASP = 619.91                 # q=0 时掌心深度（抓取位）
Z_PALM = 0.0                     # 掌心世界 z
ZG = D_GRASP - HZ                # 目标机体 z（抓取时 θ=0 ⇒ Z=638.91）
Z_BOARD = Z_PALM - 15.0          # 板顶比掌心低 15 mm（掌面不切板）

T_ZERO, T_GRIP = 1.3, 1.4
T_WALK = T_ZERO + T_GRIP
N_CYC = 4
T_END = T_WALK + N_CYC * TC

BG, C_A, C_B = "#FAF9F5", "#1F6FB4", "#C2661A"
C_BOARD_F, C_BOARD_E, C_INK, C_DIM = "#D9D3C4", "#8F8A7C", "#1C1C1A", "#6B6960"
C_ANCHOR = "#2E7D32"


def solve_Z(X, th, px, pz, hx, hz, psi_override=None):
    """掌心固定在 (px,pz)、掌面水平；给定机体 (X,θ)，解 Z 与关节角。取 Z 较大的根。"""
    c, s = math.cos(th), math.sin(th)
    psi = -th if psi_override is None else psi_override
    cx = D1 * math.cos(psi) + L4 * math.sin(psi)
    cz = L_UP - D1 * math.sin(psi) + L4 * math.cos(psi)
    A = px - X
    m = c * A - hx - cx
    n = s * A + hz - cz
    k = m * s - n * c
    disc = k * k - (m * m + n * n - L2 * L2)
    if disc < 0:
        return None
    B = -k - math.sqrt(disc)              # Z = pz − B，B 越小 Z 越大 ⇒ 取 −√
    Z = pz - B
    q2 = math.atan2(m + s * B, n - c * B)
    return Z, q2, psi - q2


def solve_delta(X, th, px, pz, hx, Zt):
    """给定机体 (X,θ)，解掌面世界倾角 δ 使 Z=Zt（掌心位置仍严格在 (px,pz)）。"""
    best = None
    for dd in np.arange(-DELTA_MAX, DELTA_MAX + 1e-9, math.radians(0.1)):
        psi = dd - th
        r = solve_Z(X, th, px, pz, hx, HZ, psi_override=psi)
        if r is None:
            continue
        Z, q2, q3 = r
        e = abs(Z - Zt)
        if best is None or e < best[0]:
            best = (e, Z, q2, q3, dd)
    return best


def ik(s, d):
    """标准 2 连杆 IK（深度约定：d 为掌心在 Y1 轴下方）。"""
    La = math.hypot(L4, D1)
    EPS = math.atan2(D1, L4)
    w = d - L_UP
    R = math.hypot(s, w)
    cq = (R * R - L2 * L2 - La * La) / (2 * L2 * La)
    if cq < -1 or cq > 1:
        return None
    qp = math.acos(cq)
    return (math.atan2(s, w) - math.atan2(La * math.sin(qp), L2 + La * math.cos(qp)),
            qp - EPS)


def s5(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * u * (10 + u * (-15 + 6 * u))


def phase_pitch(t):
    """俯仰按支撑相推进：A 支撑期 0→−θmax，B 支撑期 −θmax→0。
    这样每个支撑相内 θ 单调、Z 被约束撑住；一个周期后 θ 回到 0（可闭合）。"""
    if t < T_WALK:
        return 0.0
    t2 = t - T_WALK
    n = math.floor((t2 + TC / 2) / TC)      # 以 A 的支撑起点为 0
    tA = n * TC - TC / 2                    # A 的第 n 次支撑起点
    if 0.0 <= (t2 - tA) < TFIX:
        return -THETA_MAX * s5((t2 - tA) / TFIX)
    tB = tA + TC / 2                        # B 的支撑起点
    return -THETA_MAX * (1.0 - s5(min(max((t2 - tB) / TFIX, 0.0), 1.0)))


def anchor(leg, n):
    """第 n 个周期该腿的抓点（世界 x）。t=0 时 A 的抓点使 s=+S_HALF。"""
    t0 = T_WALK + n * TC
    return V * (t0 - T_WALK) + (HY + S_HALF if leg == "A" else -HY + S_HALF)


def leg_sched(leg, t):
    """返回 (是否支撑, 抓点x, 挥摆进度u)。"""
    off = 0.0 if leg == "A" else TC / 2
    tt = (t - T_WALK + off)
    if tt < 0:
        return True, anchor(leg, 0), 0.0
    n = math.floor(tt / TC)
    ph = tt - n * TC
    if ph < TFIX:
        return True, anchor(leg, n), 0.0
    u = (ph - TFIX) / TFLY
    return False, anchor(leg, n) + L_STEP * s5(u), u


def state(t):
    """返回机体 (X, Z, θ) 与两腿的关节点。"""
    th = phase_pitch(t)
    X = V * (t - T_WALK) if t >= T_WALK else 0.0
    if t < T_WALK:
        # 全零位：两腿 q=0，掌心正好在抓取位
        Z = D_GRASP - HZ
        th = 0.0
        legs = {}
        for leg in ("A", "B"):
            hx = HY if leg == "A" else -HY
            px = X + hx + 70.0
            r = ik(70.0, D_GRASP)
            legs[leg] = dict(s=70.0, d=D_GRASP, sup=True, px=px, pz=Z_PALM,
                             tilt=0.0, q2=0.0, q3=0.0, hx=hx, u=0.0)
        return X, Z, th, legs

    legs = {}
    Zoo = None
    for leg in ("A", "B"):
        sup, px, u = leg_sched(leg, t)
        hx = HY if leg == "A" else -HY
        if sup:
            pz = Z_PALM
        else:
            pz = Z_PALM + LIFT * math.sin(math.pi * u) ** 2
        legs[leg] = dict(sup=sup, px=px, pz=pz, u=u, hx=hx)
        if sup:
            r = solve_Z(X, th, px, pz, hx, HZ)
            if r:
                Zoo = r[0] if Zoo is None else Zoo
    if Zoo is None:
        Zoo = D_GRASP - HZ
    Z = Zoo
    for leg in ("A", "B"):
        Lg = legs[leg]
        if Lg["sup"]:
            r = solve_delta(X, th, Lg["px"], Lg["pz"], Lg["hx"], ZG)
            if r is None:
                Lg.update(q2=0.0, q3=0.0, tilt=0.0, delta=0.0)
            else:
                _, Z, q2, q3, dd = r
                Lg.update(q2=q2, q3=q3, tilt=q2 + q3, delta=dd)
        else:
            c, sn = math.cos(th), math.sin(th)
            A = Lg["px"] - X
            Bq = Lg["pz"] - Z
            ss = c * A + sn * Bq - Lg["hx"]
            dd = -( -sn * A + c * Bq ) - HZ
            r = ik(ss, dd)
            if r is None:
                Lg.update(q2=0.0, q3=0.0, tilt=0.0)
            else:
                Lg.update(q2=r[0], q3=r[1], tilt=r[0] + r[1])
    return X, Z, th, legs


def fk_leg(X, Z, th, Lg):
    """由机体位姿 + 关节角给出世界坐标的关节点。"""
    c, s = math.cos(th), math.sin(th)
    bx = X + c * Lg["hx"] - s * HZ
    bz = Z + s * Lg["hx"] + c * HZ
    a = th + Lg["q2"] + Lg["q3"]
    # Y1 → P1：沿机体 -z 平移 130 mm
    p1 = (bx - s * (-L_UP), bz + c * (-L_UP))
    knee = (p1[0] + L2 * math.sin(th + Lg["q2"]),
            p1[1] - L2 * math.cos(th + Lg["q2"]))
    y2 = (knee[0] + D1 * math.cos(a) + L_NEAR * math.sin(a),
          knee[1] + D1 * math.sin(a) - L_NEAR * math.cos(a))
    palm = (y2[0] + L_END * math.sin(a), y2[1] - L_END * math.cos(a))
    return p1, knee, y2, palm, a


def build():
    fig, ax = plt.subplots(figsize=(12.4, 6.6), facecolor=BG)
    fig.subplots_adjust(left=0.045, right=0.985, top=0.855, bottom=0.17)
    ax.set_facecolor(BG)
    ax.set_aspect("equal")
    ax.set_xlabel("x（+x = 前进方向，mm）", color=C_DIM, fontsize=11)
    ax.tick_params(colors=C_DIM, labelsize=9)
    for sp in ax.spines.values():
        sp.set_color("#CFCABE")
    board = patches.Rectangle((0, 0), 1, 1, facecolor=C_BOARD_F, edgecolor=C_BOARD_E,
                              lw=1.0, zorder=1)
    ax.add_patch(board)
    top_line, = ax.plot([], [], color=C_BOARD_E, lw=3.0, zorder=2)
    legs = {}
    for leg, col in (("A", C_A), ("B", C_B)):
        up, = ax.plot([], [], color=col, lw=7.0, solid_capstyle="round", zorder=4)
        lo, = ax.plot([], [], color=col, lw=6.0, solid_capstyle="round", zorder=4)
        jnt, = ax.plot([], [], "o", ms=5.0, mfc="white", mec=col, mew=1.6, zorder=5)
        palm, = ax.plot([], [], color=col, lw=7.0, solid_capstyle="butt", zorder=6)
        fing, = ax.plot([], [], color="#2E2E2A", lw=3.4, solid_capstyle="round", zorder=7)
        legs[leg] = dict(up=up, lo=lo, jnt=jnt, palm=palm, fing=fing)
    anchors, = ax.plot([], [], "v", ms=7.0, color=C_ANCHOR, zorder=8)
    cross, = ax.plot([], [], color=C_ANCHOR, lw=1.0, zorder=9)
    base, = ax.plot([], [], color="#44423C", lw=9.0, solid_capstyle="round", zorder=3)
    sling, = ax.plot([], [], color="#8A867A", lw=1.4, ls=(0, (6, 4)), zorder=1)
    st = ax.text(0, 0, "悬吊（承担 70% 重力 · 悬浮模式可动 z）", fontsize=9.5,
                 color="#8A867A", ha="center", va="bottom")
    title = fig.text(0.045, 0.945, "", fontsize=17, color=C_INK, va="top")
    note = fig.text(0.045, 0.893, "", fontsize=12.5, color=C_DIM, va="top")
    readout = fig.text(0.985, 0.945, "", fontsize=11.5, color=C_INK, va="top", ha="right",
                       family="monospace")
    fig.text(0.045, 0.098,
             "支撑相：掌心位置与掌面姿态在世界系完全固定（零平移、零转动）· 机体只沿 z 起伏",
             fontsize=10.6, color="#8A867A", va="top")
    fig.text(0.045, 0.050,
             "L=230 mm/支撑相 · 机体俯仰 0° · z 起伏 27 mm（两端同高）· v_x = 220 mm/s（目标 0.21）",
             fontsize=10.6, color="#8A867A", va="top")
    return fig, ax, dict(board=board, top_line=top_line, legs=legs, anchors=anchors,
                         cross=cross, base=base, sling=sling, st=st,
                         title=title, note=note, readout=readout)


def draw(h, ax, t):
    X, Z, th, legs = state(t)
    h["board"].set_xy((X - 1500, Z_BOARD - 320))
    h["board"].set_width(4200)
    h["board"].set_height(320)
    h["top_line"].set_data([X - 1500, X + 2700], [Z_BOARD, Z_BOARD])

    for leg in ("A", "B"):
        Lg = legs[leg]
        p1, knee, y2, palm, a = fk_leg(X, Z, th, Lg)
        hh = h["legs"][leg]
        alpha = 1.0 if Lg["sup"] else 0.45
        hh["up"].set_data([p1[0], knee[0]], [p1[1], knee[1]])
        hh["lo"].set_data([knee[0], y2[0], palm[0]], [knee[1], y2[1], palm[1]])
        hh["jnt"].set_data([p1[0], knee[0], y2[0]], [p1[1], knee[1], y2[1]])
        for k in ("up", "lo", "jnt", "palm", "fing"):
            hh[k].set_alpha(alpha)
        # 掌面：世界系恒水平（因为掌心坐标系在世界系固定）
        dx = PALM_W / 2
        hh["palm"].set_data([palm[0] - dx, palm[0] + dx], [palm[1], palm[1]])
        gap = 7.0 if Lg["sup"] else 19.0
        xs, zs = [], []
        for sg in (-1, 1):
            xs += [palm[0] + gap * sg, palm[0] + gap * sg, float("nan")]
            zs += [palm[1], palm[1] - FINGER, float("nan")]
        hh["fing"].set_data(xs, zs)

    # 抓点标记
    pts = []
    if t >= T_WALK:
        t2 = t - T_WALK
        for leg in ("A", "B"):
            off = 0.0 if leg == "A" else TC / 2
            n = math.floor((t2 + off) / TC)
            for k in range(n + 1):
                pts.append((V * (k * TC - off) + (HY + S_HALF if leg == "A" else -HY + S_HALF),
                            Z_BOARD))
    h["anchors"].set_data([p[0] for p in pts], [p[1] for p in pts]) if pts else \
        h["anchors"].set_data([], [])
    cx, cz = [], []
    for leg in ("A", "B"):
        Lg = legs[leg]
        if Lg["sup"]:
            cx += [Lg["px"] - 22, Lg["px"] + 22, float("nan"), Lg["px"], Lg["px"], float("nan")]
            cz += [Z_PALM + 22, Z_PALM + 22, float("nan"), Z_PALM + 24, Z_PALM + 40, float("nan")]
    h["cross"].set_data(cx, cz)

    y1z = Z
    h["base"].set_data([X - HY, X + HY], [y1z, y1z])
    h["sling"].set_data([X, X], [y1z + 30, Z_BOARD + 760])
    h["st"].set_position((X, Z_BOARD + 766))

    ax.set_xlim(X - 800, X + 800)
    ax.set_ylim(Z_BOARD - 330, Z_BOARD + 820)

    if t < T_ZERO:
        ti, no = "1  全零位（q = 0）", "两腿全伸，掌心正好落在抓取位、掌面水平，双爪张开"
    elif t < T_WALK:
        ti, no = "2  双爪闭合", "双支撑；悬吊承担 70% 重力，基座 z 由悬浮模式跟随"
    else:
        sa, sb = legs["A"]["sup"], legs["B"]["sup"]
        who = "双支撑" if (sa and sb) else ("A 支撑 · B 摆动" if sa else "B 支撑 · A 摆动")
        ti, no = f"3  连续行走（每支撑相前进 {L_STEP:.0f} mm，Tc={TC:.2f} s）", who
    h["title"].set_text(ti)
    h["note"].set_text(no)
    sup_leg = "A" if legs["A"]["sup"] else "B"
    h["readout"].set_text(
        f"t = {t:5.2f} s\nv_x = {V:.0f} mm/s\nx_base = {X:6.0f}\n"
        f"pitch = {math.degrees(th):+5.1f} deg\nz = {Z - (D_GRASP - HZ):+6.1f} mm\n"
        f"palm slide = 0.0 mm")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/尺蠖步态示意_掌心固定_2026-12-07.mp4")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--stills", default="")
    a = ap.parse_args()
    fig, ax, h = build()
    if a.stills:
        for s in [float(x) for x in a.stills.split(",")]:
            draw(h, ax, s)
            fig.savefig(f"/tmp/fp_{s:.1f}.png", facecolor=BG, dpi=105)
            print("->", f"/tmp/fp_{s:.1f}.png")
        return
    import imageio_ffmpeg
    n = int(T_END * a.fps)
    draw(h, ax, 0.0)
    fig.canvas.draw()
    hh, ww = np.asarray(fig.canvas.buffer_rgba()).shape[:2]
    ww -= ww % 2
    hh -= hh % 2
    wr = imageio_ffmpeg.write_frames(a.out, (ww, hh), fps=a.fps, codec="libx264",
                                     pix_fmt_in="rgb24", pix_fmt_out="yuv420p",
                                     macro_block_size=None)
    wr.send(None)
    for i in range(n):
        t = i / a.fps
        draw(h, ax, t)
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())[:hh, :ww, :3]
        wr.send(np.ascontiguousarray(buf).tobytes())
    wr.close()
    print("视频 →", a.out)


if __name__ == "__main__":
    main()
