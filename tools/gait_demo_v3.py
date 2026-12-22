#!/usr/bin/env python3
"""尺蠖步态示意动画 v3 —— 按实机—URDF 映射与手爪几何重画。

几何口径（全部来自 URDF，见 docs/..._v3_手爪几何_2026-12-07.md §1）：
  P1 轴在 Y1 下方 130 mm；P2 轴在 P1 下方 257 mm（随 q2）；Y2 自 P2 起 (70, -103.91)；
  掌心（L_A_H 原点）自 Y2 起 129 mm，故 P2→掌心 = 232.91 mm。
  掌面 80(x) × 50(y)，两指自掌心边缘沿 -z 伸出 100 mm。
  tilt = q2 + q3 为掌面俯仰角；抓持判据要求抓取瞬间 tilt + φ = 0，取 φ = -20.8°。

设计点：S=148.5, v=220 mm/s, Tfix=1.35 s, Tfly=0.95 s, Tc=2.30 s,
        每周期基座前进 v·Tc = 506 mm，基座平均 0.220 m/s。

用法：
  ./third_party/pyenv/bin/python tools/gait_demo_v3.py --out docs/尺蠖步态示意_v3.mp4
"""
import argparse
import math
import os

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import patches

matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "Noto Sans CJK JP", "DejaVu Sans"]
matplotlib.rcParams["axes.unicode_minus"] = False

# ── 几何常量（mm） ───────────────────────────────────────────────
L_UP, L_LO, D1, L_END = 130.0, 257.0, 70.0, 129.0
L4_NEAR = 103.91                         # P2 → Y2
L4 = L4_NEAR + L_END                     # P2 → 掌心 = 232.91
La = math.hypot(L4, D1)
EPS = math.atan2(D1, L4)
HIP_X = {"A": +225.0, "B": -225.0}
DEPTH = 619.91                           # 掌心深度 = q=0 时的全伸长度 ⇒ 全零位即抓取位
PHI = 0.0                                # 手爪 z 与 Y2 的 z 严格同轴 ⇒ 无安装俯仰角
PALM_W, PALM_T = 80.0, 12.0              # 掌面 80 × 厚 12（侧视）
FINGER = 100.0                           # 手指长度
BOARD_T = 25.0                           # 板厚（y 向，侧视看不见，仅标注）
BOARD_D = 320.0                          # 板向下延伸的可视长度

# ── 步态参数 ─────────────────────────────────────────────────────
S = 70.0
V = 220.0
TFIX = 2 * S / V                         # 0.636
TFLY = 0.580
TC = TFIX + TFLY                         # 1.216
P_STEP = V * TC                          # 268
LIFT = 16.0                              # 摆动抬升（需大于 0 才能脱离板顶）
ZERO_S, ZERO_D = 70.0, 619.91            # q=0 时掌心位置（D1 偏置 + 全伸长度）= 抓取位
Z_BOARD = -15.0                          # 板顶面的世界 z（比掌心低 15 mm：掌面倾斜时不切板）
Z_Y1 = DEPTH                             # Y1 轴世界 z ⇒ 掌心在 z=0
Z_PALM = 0.0                             # 掌心（抓取点）世界 z；板顶在 −15

# ── 时间轴 ───────────────────────────────────────────────────────
T_ZERO = 1.4                             # 全零位展示
T_GRIP = 1.6                             # 双爪闭合（不需要下放：零位即抓取位）
T_WALK = T_ZERO + T_GRIP                 # 3.2 s 起走
N_CYC = 4
T_END = T_WALK + N_CYC * TC

BG = "#FAF9F5"
C_A, C_B = "#1F6FB4", "#C2661A"
C_BOARD_F, C_BOARD_E = "#D9D3C4", "#8F8A7C"
C_INK, C_DIM = "#1C1C1A", "#6B6960"
C_ANCHOR = "#2E7D32"


def ik(s, depth):
    """前伸量 s、掌心深度 depth（均相对 P1 轴/Y1 轴）→ (q2, q3)。"""
    w = depth - L_UP
    R = math.hypot(s, w)
    cq = (R * R - L_LO * L_LO - La * La) / (2 * L_LO * La)
    if cq < -1.0 or cq > 1.0:
        return None
    qp = math.acos(cq)
    q2 = math.atan2(s, w) - math.atan2(La * math.sin(qp), L_LO + La * math.cos(qp))
    return q2, qp - EPS


def s5(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * u * (10 + u * (-15 + 6 * u))


def leg_state(leg, t):
    """返回该腿在时刻 t 的 (掌心世界 x, 掌心世界 z, 是否支撑)。

    锚点 = 「该腿这一轮支撑开始时刻的机体位置 + 髋偏置 + S」：
      支撑起点在全局时间是 T_WALK + n·Tc − off，
      机体在该时刻已前进 v·(n·Tc − off)。
    早期版本把全局时间与相位时间混用，导致锚点漂到 900 mm、IK 不可达（腿画不出来）。
    """
    off = 0.0 if leg == "A" else TC / 2
    t2 = t - T_WALK
    if t2 < 0.0:
        return None
    tt = t2 + off
    n = math.floor(tt / TC)
    ph = tt - n * TC
    anchor = V * (n * TC - off) + HIP_X[leg] + S
    if ph < TFIX:
        return anchor, Z_PALM, True
    u = (ph - TFIX) / TFLY
    return anchor + P_STEP * s5(u), Z_PALM + LIFT * math.sin(math.pi * u) ** 2, False


BASE_DROP = 145.0        # 零位基座比工作位高 145 mm：掌心离板 105 mm，手指（100 mm）才不碰板


def zy1(t):
    """Y1 轴的世界 z：工作位固定（悬吊承担 70% 重力，基座 z 由悬浮模式跟随）。"""
    return Z_Y1


def xbase(t):
    """全零位/下放阶段不动；抓板完成后以 v 匀速前进。"""
    if t <= T_WALK:
        return 0.0
    return V * (t - T_WALK)


def pose(leg, t):
    """该腿的关节点（世界坐标）。返回 dict 或 None。"""
    ls = leg_state(leg, t)
    xb = xbase(t)
    if ls is None:
        # 抓板之前：q=0 构型 —— 掌心正好落在板上（深度 619.91），掌面天然水平
        s = ZERO_S
        depth = ZERO_D
        sup = True
    else:
        tx, tz, sup = ls
        s = tx - xb - HIP_X[leg]
        depth = Z_Y1 - tz
    r = ik(s, depth)
    if r is None:
        return None
    q2, q3 = r
    a = q2 + q3
    p1 = (xb + HIP_X[leg], zy1(t) - L_UP)
    knee = (p1[0] + L_LO * math.sin(q2), p1[1] - L_LO * math.cos(q2))
    # 世界 z 向上：rot(a) 作用于 (D1, -103.91) 与 (0, -129)
    y2 = (knee[0] + D1 * math.cos(a) + L4_NEAR * math.sin(a),
          knee[1] + D1 * math.sin(a) - L4_NEAR * math.cos(a))
    palm = (y2[0] + L_END * math.sin(a), y2[1] - L_END * math.cos(a))
    return dict(p1=p1, knee=knee, y2=y2, palm=palm, tilt=a, sup=sup, q2=q2, q3=q3)


def build():
    fig, ax = plt.subplots(figsize=(12.4, 6.4), facecolor=BG)
    fig.subplots_adjust(left=0.045, right=0.985, top=0.86, bottom=0.175)
    ax.set_facecolor(BG)
    ax.set_aspect("equal")
    ax.set_xlabel("x（`+x` = 前进方向，mm）", color=C_DIM, fontsize=11)
    ax.set_ylabel("z", color=C_DIM, fontsize=11)
    ax.tick_params(colors=C_DIM, labelsize=9)
    for sp in ax.spines.values():
        sp.set_color("#CFCABE")

    board = patches.Rectangle((0, 0), 1, 1, facecolor=C_BOARD_F,
                              edgecolor=C_BOARD_E, linewidth=1.0, zorder=1)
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

    anchors, = ax.plot([], [], "v", ms=7.5, color=C_ANCHOR, zorder=8)
    cross, = ax.plot([], [], color=C_ANCHOR, lw=1.1, zorder=9)
    pdot, = ax.plot([], [], "o", ms=8.5, mfc="none", mec="#C0392B", mew=1.8, zorder=10)
    base, = ax.plot([], [], color="#44423C", lw=9.0, solid_capstyle="round", zorder=3)
    sling, = ax.plot([], [], color="#8A867A", lw=1.4, ls=(0, (6, 4)), zorder=1)
    sling_txt = ax.text(0, 0, "悬吊（承担 70% 重力 · 悬浮模式可动 z）", fontsize=9.5,
                        color="#8A867A", ha="center", va="bottom")

    title = fig.text(0.045, 0.945, "", fontsize=17, color=C_INK, va="top")
    note = fig.text(0.045, 0.895, "", fontsize=12.5, color=C_DIM, va="top")
    readout = fig.text(0.985, 0.945, "", fontsize=11.5, color=C_INK, va="top", ha="right",
                       family="monospace")
    fig.text(0.045, 0.098,
             "板：沿 x 的直板，板面 ∥ xoz，厚 25 mm　｜　绿三角 = 历史抓点（板上固定）　"
             "深色腿 = 支撑相，浅色 = 摆动相", fontsize=10.6, color="#8A867A", va="top")
    fig.text(0.045, 0.048,
             "手爪 z 与 Y2 的 z 同轴（只有绕腿轴自转，无腕部俯仰）；掌面俯仰 = q2+q3，抓取时 q2+q3=0 ⇒ 掌面水平；"
             "支撑相内掌面随腿转 ≈16°，掌心高于板顶 15 mm 以免切板", fontsize=10.6, color="#8A867A", va="top")
    return fig, ax, dict(board=board, top_line=top_line, legs=legs, anchors=anchors, base=base,
                         cross=cross, pdot=pdot,
                         sling=sling, sling_txt=sling_txt,
                         title=title, note=note, readout=readout)


def draw(handles, ax, t):
    xb = xbase(t)
    # 板
    handles["board"].set_xy((xb - 1500.0, Z_BOARD - BOARD_D))
    handles["board"].set_width(4000.0)
    handles["board"].set_height(BOARD_D)
    handles["top_line"].set_data([xb - 1500.0, xb + 2500.0], [Z_BOARD, Z_BOARD])

    axl = []
    axr = []
    for leg in ("A", "B"):
        st = pose(leg, t)
        h = handles["legs"][leg]
        if st is None:
            for k in ("up", "lo", "jnt", "palm", "fing"):
                h[k].set_data([], [])
            continue
        p1, knee, y2, palm = st["p1"], st["knee"], st["y2"], st["palm"]
        a = st["tilt"]   # 手爪 z 与 Y2 同轴 ⇒ 掌面俯仰 = q2+q3，无腕部调平自由度
        alpha = 1.0 if st["sup"] else 0.45
        y1 = (xb + HIP_X[leg], zy1(t))
        h["up"].set_data([y1[0], p1[0], knee[0]], [y1[1], p1[1], knee[1]])
        h["lo"].set_data([knee[0], y2[0], palm[0]], [knee[1], y2[1], palm[1]])
        for k in ("up", "lo", "jnt", "palm"):
            h[k].set_alpha(alpha)
        h["jnt"].set_data([y1[0], p1[0], knee[0], y2[0]],
                          [y1[1], p1[1], knee[1], y2[1]])
        # 掌面：以掌心为中心、沿 (cos a, sin a) 方向的 80 mm 板
        dx, dz = math.cos(a) * PALM_W / 2, math.sin(a) * PALM_W / 2
        h["palm"].set_data([palm[0] - dx, palm[0] + dx], [palm[1] - dz, palm[1] + dz])
        # 手指：自掌面两端沿掌面法向（-z 随 a 旋转）伸出 100 mm
        nx, nz = math.sin(a), -math.cos(a)
        xs, zs = [], []
        gap = 7.0 if st["sup"] else 19.0     # 夹紧 / 张开（侧视把两指拉开一点以便看清）
        for sgn in (-1, 1):
            k = gap * sgn
            ox, oz = palm[0] + k, palm[1]
            xs += [ox, ox + FINGER * nx, float("nan")]
            zs += [oz, oz + FINGER * nz, float("nan")]
        h["fing"].set_data(xs, zs)
        h["fing"].set_alpha(alpha)
        axl += [p1[0], palm[0]]
        axr += [palm[0]]

    # 历史抓点
    pts = []
    if t >= T_WALK:
        t2 = t - T_WALK
        for leg in ("A", "B"):
            off = 0.0 if leg == "A" else TC / 2
            n = math.floor((t2 + off) / TC)
            for k in range(n + 1):
                pts.append((V * (k * TC - off) + HIP_X[leg] + S, Z_BOARD))
    if pts:
        handles["anchors"].set_data([p[0] for p in pts], [p[1] for p in pts])
    else:
        handles["anchors"].set_data([], [])

    # 抓点十字 + 掌心圆点：支撑相内必须重合（证明掌面无平移）
    cx, cz = [], []
    if t >= T_WALK:
        for leg in ("A", "B"):
            ls2 = leg_state(leg, t)
            st2 = pose(leg, t)
            if ls2 and st2 and st2["sup"]:
                a0, az, _ = ls2
                cx += [a0 - 20, a0 + 20, float("nan"), a0, a0, float("nan")]
                cz += [az + 20, az - 20, float("nan"), az + 20, az - 20, float("nan")]
    handles["cross"].set_data(cx, cz)
    pd = [(st["palm"][0], st["palm"][1]) for leg in ("A", "B")
          for st in [pose(leg, t)] if st and st["sup"]]
    handles["pdot"].set_data([p[0] for p in pd], [p[1] for p in pd])

    y1z = zy1(t)
    handles["base"].set_data([xb + HIP_X["B"], xb + HIP_X["A"]], [y1z, y1z])
    handles["sling"].set_data([xb, xb], [y1z + 22.0, Z_BOARD + 740.0])
    handles["sling_txt"].set_position((xb, Z_BOARD + 745.0))

    ax.set_xlim(xb - 780, xb + 780)
    ax.set_ylim(Z_BOARD - 300, Z_BOARD + 800)

    if t < T_ZERO:
        ti, no = "1  全零位（q = 0）", "q=0 时掌心深度 619.91 = 板顶位置 ⇒ 全零位就是抓取位，掌面恰好水平（tilt=0），双爪张开"
    elif t < T_WALK:
        ti, no = "2  双爪闭合（全零位即抓取位，掌面已水平）", "双爪闭合 → 双支撑。悬吊承担 70% 重力，基座 z 由悬浮模式跟随"
    else:
        la, lb = leg_state("A", t), leg_state("B", t)
        sa = la[2] if la else True
        sb = lb[2] if lb else True
        if sa and sb:
            who = "双支撑"
        elif sa:
            who = "A 支撑 · B 摆动"
        else:
            who = "B 支撑 · A 摆动"
        ti, no = f"3  连续行走（周期 {TC:.2f} s，每周期前进 {P_STEP:.0f} mm，步距 {2*S:.0f} mm）", who
    handles["title"].set_text(ti)
    handles["note"].set_text(no)
    tilt_txt = "—"
    if t >= T_WALK:
        sts = [pose(leg, t) for leg in ("A", "B")]
        sts = [x for x in sts if x]
        sup_st = next((x for x in sts if x["sup"]), None) or (sts[0] if sts else None)
        if sup_st:
            tilt_txt = f"{math.degrees(sup_st['tilt']):+6.1f}°"
    handles["readout"].set_text(
        f"t = {t:5.2f} s\nv = {V:.0f} mm/s\nx_base = {xb:6.0f} mm\n"
        f"palm vs board\n  slide  0.0 mm\n  rot    {tilt_txt}\n"
        f"S = {S:.0f}  Tfix = {TFIX:.2f}  Tfly = {TFLY:.2f}")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="docs/尺蠖步态示意_v3.mp4")
    ap.add_argument("--fps", type=int, default=30)
    ap.add_argument("--stills", default="", help="逗号分隔的时刻，只出静态图到 /tmp")
    a = ap.parse_args()

    fig, ax, handles = build()
    if a.stills:
        for s in [float(x) for x in a.stills.split(",")]:
            draw(handles, ax, s)
            fig.savefig(f"/tmp/v3_{s:.1f}.png", facecolor=BG, dpi=105)
            print("stills ->", f"/tmp/v3_{s:.1f}.png")
        return

    import imageio_ffmpeg
    n = int(T_END * a.fps)
    os.makedirs(os.path.dirname(os.path.abspath(a.out)), exist_ok=True)
    draw(handles, ax, 0.0)
    fig.canvas.draw()
    h, w = np.asarray(fig.canvas.buffer_rgba()).shape[:2]
    w -= w % 2
    h -= h % 2
    writer = imageio_ffmpeg.write_frames(a.out, (w, h), fps=a.fps,
                                         codec="libx264", pix_fmt_in="rgb24",
                                         pix_fmt_out="yuv420p", macro_block_size=None)
    writer.send(None)
    for i in range(n):
        t = i / a.fps
        draw(handles, ax, t)
        fig.canvas.draw()
        buf = np.asarray(fig.canvas.buffer_rgba())[:h, :w, :3]
        writer.send(np.ascontiguousarray(buf).tobytes())
        if i % 60 == 0:
            print(f"  {i}/{n}  t={t:.1f}s")
    writer.close()
    print("视频 →", a.out)


if __name__ == "__main__":
    main()
