#!/usr/bin/env python3
"""连贯尺蠖步态演示视频（URDF 几何 · 纯运动学可视化）。

坐标：x 前进，z 向上（重力 -z）；板沿 x 延伸、板面平行 xoz、厚 25 mm（y 方向）。
基座在板顶上方，两腿在 x-z 矢状面内前后摆动，三指爪夹住板的上边缘。

运动学与 kinematics.cpp 的 planar 口径一致（IK↔FK 自洽误差 <1e-13）。
板上带 500 mm 刻度 + 绿三角历史抓点，用于目视核对"机体相对锚点前进"。
"""
import math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from mpl_toolkits.mplot3d.art3d import Poly3DCollection

matplotlib.rcParams['font.sans-serif'] = ['Noto Sans CJK SC', 'Noto Sans CJK JP', 'DejaVu Sans']
matplotlib.rcParams['axes.unicode_minus'] = False

# ────────────────────────── URDF 几何 ──────────────────────────
L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1)
EPS = math.atan2(D1, L4)
HIP = {'A': 225.0, 'B': -225.0}       # A 在前（+x）、B 在后（-x）
Y1_DZ = -30.0                          # Y1 轴相对 base_link 原点
Y1_TO_P1 = 130.0                       # 固定偏移，不随 q2 旋转

Z_RAIL = 580.0                         # 足端深度（Y1 轴下方）
ZERO_Z = L1 + L2 + L4                  # 619.91 零位深度
ZERO_S = D1                            # +70 零位前伸
LIFT = 5.0                             # 摆动相抬升
PLATE_TH = 25.0                        # 板厚（y 方向）
BASE_DROP = -50.0                      # 抓板前基座整体下降（吊装）
PLATE_TOP_Z = BASE_DROP - (30.0 + Z_RAIL)   # 板顶面世界 z = -660
PLATE_H = 150.0                        # 视觉板高

# ────────────────────────── 设计点 ──────────────────────────
S, V = 161.0, 220.0
TFLY = 1.064
TFIX = 2.0 * S / V
TC = TFIX + TFLY
OVERLAP = (TFIX - TFLY) / 2.0
W_WORLD = 2.0 * S + V * TFLY


def s5(u):
    u = min(max(u, 0.0), 1.0)
    return u ** 3 * (10.0 + u * (-15.0 + 6.0 * u))


def rot(q, v):
    c, s = math.cos(q), math.sin(q)
    x, y, z = v
    return np.array([x * c - z * s, y, x * s + z * c])


def fk(hip_x, q2, q3):
    y1 = np.array([hip_x, 0.0, Y1_DZ])
    p1 = y1 + np.array([0.0, 0.0, -Y1_TO_P1])
    p2 = p1 + rot(q2, np.array([0.0, 0.0, -L2]))
    y2 = p2 + rot(q2 + q3, np.array([D1, 0.0, -103.91]))
    h = y2 + rot(q2 + q3, np.array([0.0, 0.0, -129.0]))
    return np.array([y1, p1, p2, y2, h])


def ik(s, z):
    w = z - L1
    R = math.hypot(s, w)
    cq = (R * R - L2 * L2 - La * La) / (2.0 * L2 * La)
    if cq < -1.0 or cq > 1.0:
        return None
    qp = math.acos(cq)
    return (math.atan2(s, w) - math.atan2(La * math.sin(qp), L2 + La * math.cos(qp)),
            qp - EPS)


# ────────────────────────── 时间轴 ──────────────────────────
T_ZERO = 1.30
T_GRIP = 2.90
T_SPA = T_GRIP + TFLY
T_SPB = T_SPA + TFLY
T_WALK = T_SPB
N_CYCLE = 3
T_END = T_WALK + N_CYCLE * TC


def grip_of(u_rel):
    """摆动相抓取程度：1=夹紧，0=张开。"""
    if u_rel < 0.10:
        return 1.0 - u_rel / 0.10
    if u_rel < 0.86:
        return 0.0
    return min(1.0, (u_rel - 0.86) / 0.14)


def leg_cycle(tl):
    """周期步态单腿：返回 (s, z, 支撑?, 抓取度)。"""
    if tl < TFIX:
        return S - V * tl, Z_RAIL, True, 1.0
    u = (tl - TFIX) / TFLY
    z = Z_RAIL - LIFT * math.sin(math.pi * u) ** 2
    return -S + W_WORLD * s5(u) - V * TFLY * u, z, False, grip_of(u)


def swing_once(s0, s1, u):
    z = Z_RAIL - LIFT * math.sin(math.pi * u) ** 2
    return s0 + (s1 - s0) * s5(u), z, grip_of(u)


def state(t):
    if t < T_ZERO:
        return dict(bx=0.0, sA=ZERO_S, zA=ZERO_Z, sB=ZERO_S, zB=ZERO_Z,
                    gA=0.0, gB=0.0, supA=False, supB=False,
                    bz=0.0,
                    title='1  全零位（q = 0）', note='两腿伸直悬空于板上方 10 mm，双爪张开')
    if t < T_GRIP:
        u = s5((t - T_ZERO) / (T_GRIP - T_ZERO))
        z = ZERO_Z + (Z_RAIL - ZERO_Z) * u
        g = max(0.0, (u - 0.80) / 0.20)
        return dict(bx=0.0, bz=BASE_DROP * u, sA=ZERO_S, zA=z, sB=ZERO_S, zB=z,
                    gA=g, gB=g, supA=True, supB=True,
                    title='2  下放：基座下降 + 腿回收，落到板上',
                    note='足端落到板顶（爪尖贴板面），双爪闭合 → 双支撑')
    if t < T_SPA:
        u = (t - T_GRIP) / TFLY
        sA, zA, gA = swing_once(ZERO_S, S, u)
        return dict(bx=0.0, bz=BASE_DROP, sA=sA, zA=zA, sB=ZERO_S, zB=Z_RAIL,
                    gA=gA, gB=1.0, supA=(u > 0.97), supB=True,
                    title='3  起步：A 腿前摆到步幅起点', note='B 单腿支撑，A 在空中前移 91 mm')
    if t < T_SPB:
        u = (t - T_SPA) / TFLY
        sB, zB, gB = swing_once(ZERO_S, S - V * TC / 2.0, u)
        return dict(bx=0.0, bz=BASE_DROP, sA=S, zA=Z_RAIL, sB=sB, zB=zB,
                    gA=1.0, gB=gB, supA=True, supB=(u > 0.97),
                    title='4  起步：B 腿后摆，进入周期起始相位', note='A 单腿支撑，B 落到机身后方 → 准备起走')
    tw = t - T_WALK
    bx = V * tw
    sA, zA, supA, gA = leg_cycle(tw % TC)
    sB, zB, supB, gB = leg_cycle((tw + TC / 2.0) % TC)
    cyc = int(tw // TC) + 1
    if supA and supB:
        who = '双支撑（两爪同时抓板）'
    elif supA:
        who = 'A 支撑 · B 摆动　（抬升仅 5 mm，爪贴板面滑过）'
    else:
        who = 'B 支撑 · A 摆动　（抬升仅 5 mm，爪贴板面滑过）'
    return dict(bx=bx, bz=BASE_DROP, sA=sA, zA=zA, sB=sB, zB=zB, gA=gA, gB=gB,
                supA=supA, supB=supB,
                title=f'5  周期步态　第 {min(cyc, N_CYCLE)} / {N_CYCLE} 周期', note=who)


# ────────────────────────── 渲染 ──────────────────────────
BG = '#FAF9F5'
C_PLATE = '#B9B4A6'
C_A = '#1F6FB2'
C_B = '#C97A1E'
C_BASE = '#33332F'


def build_figure():
    fig = plt.figure(figsize=(11.2, 6.6), dpi=110)
    fig.patch.set_facecolor(BG)
    ax = fig.add_subplot(111, projection='3d')
    ax.set_facecolor(BG)
    ax.view_init(elev=15, azim=-77)
    # 真实比例：x 跨度 960 mm、z 跨度 870 mm（不拉伸，避免腿形失真）
    ax.set_box_aspect((1.00, 0.34, 0.906))
    for a in (ax.xaxis, ax.yaxis, ax.zaxis):
        a.set_pane_color((0, 0, 0, 0))
        a.line.set_color('#E2DED2')
    ax.grid(False)
    ax.set_axis_off()
    return fig, ax


def plate_geometry(x0, x1):
    hy = PLATE_TH / 2.0
    zt, zb = PLATE_TOP_Z, PLATE_TOP_Z - PLATE_H
    return [
        [(x0, -hy, zt), (x1, -hy, zt), (x1, hy, zt), (x0, hy, zt)],
        [(x0, -hy, zt), (x1, -hy, zt), (x1, -hy, zb), (x0, -hy, zb)],
        [(x0, hy, zt), (x1, hy, zt), (x1, hy, zb), (x0, hy, zb)],
    ]


def main():
    import imageio_ffmpeg
    fig, ax = build_figure()

    ax.add_collection3d(Poly3DCollection(
        plate_geometry(-1200.0, 3600.0), facecolor=C_PLATE,
        edgecolor='#8F8A7C', linewidths=0.45, alpha=0.62))

    tick_x = np.arange(-1000, 3501, 500.0)
    ax.plot(tick_x, np.zeros_like(tick_x), np.full_like(tick_x, PLATE_TOP_Z),
            linestyle='none', marker='|', markersize=9, color='#7C776A', zorder=3)

    anchor_pt = ax.plot([], [], [], linestyle='none', marker='v', markersize=9,
                        markerfacecolor='#9BC98A', markeredgecolor='#3F7A2E',
                        markeredgewidth=0.9, zorder=8)[0]

    legs = {}
    for name, col in (('A', C_A), ('B', C_B)):
        tail, = ax.plot([], [], [], color=col, linewidth=2.2, alpha=0.45, zorder=4)
        ln, = ax.plot([], [], [], color=col, linewidth=8.0,
                      solid_capstyle='round', zorder=5)
        jt = ax.plot([], [], [], linestyle='none', marker='o', markersize=6.5,
                     markerfacecolor='#FFFFFF', markeredgecolor=col,
                     markeredgewidth=1.6, zorder=6)[0]
        gripdot = ax.plot([], [], [], linestyle='none', marker='s', markersize=7,
                          color='#2E7D32', zorder=9)[0]
        fingers = [ax.plot([], [], [], color='#2E2E2A', linewidth=3.8,
                           solid_capstyle='round', zorder=7)[0] for _ in range(2)]
        legs[name] = dict(line=ln, joints=jt, fingers=fingers, tail=tail, grip=gripdot)

    base_ln, = ax.plot([], [], [], color=C_BASE, linewidth=10.0,
                       solid_capstyle='round', zorder=4)
    base_box, = ax.plot([], [], [], linestyle='none', marker='s', markersize=12,
                        color=C_BASE, zorder=4)
    arrow, = ax.plot([], [], [], color='#8A867A', linewidth=2.2, zorder=4)

    title = fig.text(0.038, 0.955, '', fontsize=18.5, color='#1C1C1A', va='top')
    note = fig.text(0.038, 0.902, '', fontsize=13, color='#5F5E5A', va='top')
    hud = fig.text(0.966, 0.955, '', fontsize=13, color='#5F5E5A',
                   va='top', ha='right', family='monospace', linespacing=1.8)
    fig.text(0.038, 0.086,
             '板：沿 x 延伸 · 板面平行 xoz · 厚 25 mm　｜　'
             '绿三角 = 历史抓点（板上固定，机体相对它前进）　｜　浅色 = 摆动相',
             fontsize=10.6, color='#8A867A', va='top')

    bar_ax = fig.add_axes([0.038, 0.030, 0.924, 0.014])
    bar_ax.set_axis_off()
    bar_ax.set_xlim(0, 1)
    bar_ax.set_ylim(0, 1)
    bar_ax.add_patch(plt.Rectangle((0, 0), 1, 1, color='#E8E4D8'))
    bar_fg = bar_ax.add_patch(plt.Rectangle((0, 0), 0, 1, color='#7A776E'))
    for tm in (T_ZERO, T_GRIP, T_SPA, T_SPB, T_WALK):
        xf = tm / T_END
        bar_ax.plot([xf, xf], [0, 1], color='#FAF9F5', linewidth=1.3)

    fps = 30
    nfr = int(round(T_END * fps))
    tail_len = int(0.22 * fps)
    histA, histB = [], []
    anchors_x = []
    canvas = fig.canvas

    frames = []
    for k in range(nfr):
        t = k / fps
        st = state(t)
        tips = {}
        for name in ('A', 'B'):
            s = st['sA'] if name == 'A' else st['sB']
            z = st['zA'] if name == 'A' else st['zB']
            sup = st['supA'] if name == 'A' else st['supB']
            g = st['gA'] if name == 'A' else st['gB']
            r = ik(s, z)
            P = fk(HIP[name], *r) + np.array([st['bx'], 0.0, st['bz']])
            tips[name] = (P[4], sup)
            L = legs[name]
            L['line'].set_data_3d(P[:, 0], P[:, 1], P[:, 2])
            L['line'].set_alpha(1.0 if sup else 0.5)
            L['joints'].set_data_3d(P[:, 0], P[:, 1], P[:, 2])
            tip = P[4]
            gap = 31.0 - 18.0 * g
            for i, sgn in enumerate((-1.0, 1.0)):
                L['fingers'][i].set_data_3d(
                    [tip[0] + 5.0, tip[0] - 10.0], [sgn * gap, sgn * (gap - 17.0)],
                    [tip[2] + 16.0, tip[2] - 30.0])
            if sup:
                L['grip'].set_data_3d([tip[0]], [0.0], [PLATE_TOP_Z + 5.0])
                L['grip'].set_alpha(0.95)
            else:
                L['grip'].set_alpha(0.0)

        histA.append(tips['A'][0].copy())
        histB.append(tips['B'][0].copy())
        for name, hist in (('A', histA), ('B', histB)):
            sup = st['supA'] if name == 'A' else st['supB']
            if sup:
                legs[name]['tail'].set_alpha(0.0)
                continue
            seg = np.array(hist[-tail_len:])
            legs[name]['tail'].set_data_3d(seg[:, 0], seg[:, 1], seg[:, 2])
            legs[name]['tail'].set_alpha(0.42)

        if t >= T_WALK:
            tw = t - T_WALK
            for name in ('A', 'B'):
                tl = (tw % TC) if name == 'A' else ((tw + TC / 2.0) % TC)
                if 0 <= tl < 1.0 / fps:
                    xt = tips[name][0][0]
                    if not anchors_x or abs(anchors_x[-1] - xt) > 60:
                        anchors_x.append(xt)
        if anchors_x:
            aa = np.array(anchors_x[-10:])
            anchor_pt.set_data_3d(aa, np.zeros_like(aa),
                                  np.full_like(aa, PLATE_TOP_Z + 4.0))
        else:
            anchor_pt.set_data_3d([], [], [])

        base_ln.set_data_3d([HIP['B'] + st['bx'], HIP['A'] + st['bx']],
                            [0, 0], [Y1_DZ + st['bz'], Y1_DZ + st['bz']])
        base_box.set_data_3d([st['bx']], [0.0], [Y1_DZ + 14.0 + st['bz']])
        arrow.set_data_3d([st['bx'] - 55, st['bx'] + 65], [0, 0],
                          [Y1_DZ + 46 + st['bz'], Y1_DZ + 46 + st['bz']])

        cx = st['bx']
        ax.set_xlim(cx - 480, cx + 480)
        ax.set_ylim(-340, 340)
        ax.set_zlim(-835, 35)

        title.set_text(st['title'])
        note.set_text(st['note'])
        spd = V if t >= T_WALK else 0
        hud.set_text(f't = {t:5.2f} s\nv = {spd:3.0f} mm/s\nx = {st["bx"]/1000:4.2f} m')
        bar_fg.set_width(min(t / T_END, 1.0))

        canvas.draw()
        buf = np.asarray(canvas.buffer_rgba())[:, :, :3]
        frames.append(buf.copy())
        if k % 50 == 0:
            print(f'  {k}/{nfr}', flush=True)

    plt.close(fig)
    h, w = frames[0].shape[:2]
    out = 'docs/尺蠖步态演示_v2.mp4'
    writer = imageio_ffmpeg.write_frames(out, (w, h), fps=fps, codec='libx264',
                                         pix_fmt_in='rgb24', pix_fmt_out='yuv420p',
                                         output_params=['-crf', '20', '-preset', 'medium'])
    writer.send(None)
    for f in frames:
        writer.send(f.tobytes())
    writer.close()
    print(f'写入 {out}  {w}x{h}  {len(frames)} 帧  {T_END:.2f}s')


if __name__ == '__main__':
    main()
