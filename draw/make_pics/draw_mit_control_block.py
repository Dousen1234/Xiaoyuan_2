#!/usr/bin/env python3
"""生成 MIT 闭环控制框图（P 关节，三段式横向版式）。

用法：
    python3 draw/make_pics/draw_mit_control_block.py

输出：
    draw/pics/mit_control_block_v2.png

说明：本脚本只画图，不参与任何控制逻辑，不打开串口 / CAN，不访问任何硬件。
      所有参数取自 tools/leg/p_joint_mit_test_P1.cpp 的 settings 命名空间。
"""

import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, FancyArrowPatch, FancyBboxPatch, Rectangle

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC"]
plt.rcParams["axes.unicode_minus"] = False

OUT_DIR = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "pics")
OUT_PNG = os.path.join(OUT_DIR, "mit_control_block_v2.png")

W, H = 380.0, 122.0
PT = 7.2  # 1 画布单位 = 0.1 inch = 7.2 pt

C_BG = "#ffffff"
C_FRAME = "#9a9a9a"
C_BOX = "#f4f4f4"
C_BOX_E = "#4a4a4a"
C_TXT = "#1a1a1a"
C_SUB = "#5a5a5a"
C_ARW = "#333333"
C_DASH = "#8a8a8a"

F_TITLE = 26.0
F_SUB = 11.0
F_LAYER = 12.0
F_BOX = 8.4
F_BOX_B = 9.0
F_TAG = 8.0
F_NOTE = 8.2


def u(pt):
    """把磅值换算成画布单位。"""
    return pt / PT


def box(ax, x0, y0, x1, y1, fc=C_BOX, ec=C_BOX_E, lw=1.2, r=1.2, z=2):
    ax.add_patch(FancyBboxPatch(
        (x0, y0), x1 - x0, y1 - y0,
        boxstyle=f"round,pad=0,rounding_size={r}",
        facecolor=fc, edgecolor=ec, linewidth=lw, zorder=z))


def arrow(ax, p0, p1, color=C_ARW, lw=1.35, ls="-", ms=11, style="-|>", z=3):
    ax.add_patch(FancyArrowPatch(
        p0, p1, arrowstyle=style, mutation_scale=ms, color=color,
        linewidth=lw, linestyle=ls, zorder=z,
        shrinkA=0, shrinkB=0))


def poly(ax, pts, color=C_ARW, lw=1.35, ls="-", z=1):
    xs = [p[0] for p in pts]
    ys = [p[1] for p in pts]
    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls,
            solid_capstyle="butt", solid_joinstyle="miter", zorder=z)


def mtext(ax, cx, cy, lines, fs=F_BOX, gap=None, color=C_TXT, z=5):
    """多行居中文字；lines 中元素为 (文本, 是否加粗)。"""
    if gap is None:
        gap = fs * 0.20
    total = (len(lines) - 1) * gap
    y0 = cy + total / 2.0
    for i, item in enumerate(lines):
        txt, bold = item if isinstance(item, tuple) else (item, False)
        ax.text(cx, y0 - i * gap, txt, ha="center", va="center",
                fontsize=fs, color=color, zorder=z,
                weight="bold" if bold else "normal")


def tag(ax, x, y, text, fs=F_TAG):
    ax.text(x, y, text, ha="center", va="center", fontsize=fs,
            color=C_TXT, zorder=8,
            bbox=dict(boxstyle="round,pad=0.25", facecolor="white",
                      edgecolor="#3a3a3a", linewidth=0.7))


# ================================================================ 画布
fig = plt.figure(figsize=(W / 10.0, H / 10.0), dpi=150)
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.axis("off")
ax.add_patch(Rectangle((0, 0), W, H, facecolor=C_BG, edgecolor="none", zorder=0))

# ================================================================ 标题
ax.text(W / 2, 116.5, "MIT 闭环控制框图 —— P 关节（P1 / P2）",
        ha="center", va="center", fontsize=F_TITLE, weight="bold", color=C_TXT)
ax.text(W / 2, 110.0,
        "钛虎 5060 电机  ·  MPT 外挂磁编码器  ·  MIT 帧内 kp/kd/pos/spd 全传 0，"
        "位置闭环 100% 在主机侧完成",
        ha="center", va="center", fontsize=F_SUB, color=C_SUB)

# ================================================================ 三个分层框
FY0, FY1 = 20.0, 106.0
L1X0, L1X1 = 3.0, 64.0
L2X0, L2X1 = 70.0, 278.0
L3X0, L3X1 = 284.0, 377.0

for x0, x1, name in ((L1X0, L1X1, "上位机 / 规划层"),
                     (L2X0, L2X1, "控制 / 驱动层"),
                     (L3X0, L3X1, "机电本体")):
    box(ax, x0, FY0, x1, FY1, fc="#ffffff", ec=C_FRAME, lw=1.1, r=1.6, z=1)
    ax.text((x0 + x1) / 2.0, 100.5, name, ha="center", va="center",
            fontsize=F_LAYER, weight="bold", color=C_TXT, zorder=4)

# ================================================================ 主链纵向基准
CY = 84.0          # 主链中心线
BY0, BY1 = 72.0, 96.0

# ---------------------------------------------------------------- 上位机层
box(ax, 6.0, 68.0, 61.0, 96.0)
mtext(ax, 33.5, 84.0, [("轨迹规划 CSV", True),
                       "q_d , dq_d",
                       "200 Hz",
                       "kp = 320   kd = 15"], gap=2.0)

box(ax, 6.0, 24.0, 61.0, 38.0)
mtext(ax, 33.5, 31.0, [("前馈力矩 τ_ff", True),
                       "= 0（A/B/C/Fc 全 0）"], gap=1.9)

# ---------------------------------------------------------------- 控制链
DX0, DX1 = 74.0, 116.0
SIGX, SIGR = 126.0, 5.0
EX0, EX1 = 137.0, 173.0
FX0, FX1 = 179.0, 209.0
GX0, GX1 = 215.0, 241.0
DIVX = 246.0
OX0, OX1 = 250.0, 272.0

box(ax, DX0, BY0, DX1, BY1)
mtext(ax, (DX0 + DX1) / 2.0, CY, [("虚拟弹簧 - 阻尼", True),
                                  "kp · (q_d - q)",
                                  "+ kd · (dq_d - dq)"], gap=2.0)

ax.add_patch(Circle((SIGX, CY), SIGR, facecolor="#efefef",
                    edgecolor=C_BOX_E, linewidth=1.2, zorder=4))
ax.text(SIGX, CY, "+", ha="center", va="center", fontsize=13.0,
        color=C_TXT, zorder=5)

box(ax, EX0, BY0, EX1, BY1)
mtext(ax, (EX0 + EX1) / 2.0, CY, [("力矩换算", True),
                                  "÷ 2.0（锥齿轮）",
                                  "× safety_scale 1.00"], gap=2.0)

box(ax, FX0, BY0, FX1, BY1)
mtext(ax, (FX0 + FX1) / 2.0, CY, [("力矩门禁", True),
                                  "|τ_M| ≤ 10.56 Nm",
                                  "越限 → 急停"], gap=2.0)

box(ax, GX0, BY0, GX1, BY1)
mtext(ax, (GX0 + GX1) / 2.0, CY, [("MIT 帧打包", True),
                                  "kp = kd = 0",
                                  "pos = spd = 0"], gap=2.0)

box(ax, OX0, BY0, OX1, BY1)
mtext(ax, (OX0 + OX1) / 2.0, CY, [("电流环", True), "(FOC)"], gap=2.0)

# 主机侧 / 驱动器内部 分界
poly(ax, [(DIVX, 68.0), (DIVX, 96.0)], color=C_DASH, lw=1.0, ls=(0, (4, 3)), z=1)
ax.text(DIVX, 99.0, "CAN 总线", ha="center", va="center",
        fontsize=7.6, color=C_SUB, zorder=4,
        bbox=dict(boxstyle="round,pad=0.18", facecolor="white",
                  edgecolor="none"))

# ---------------------------------------------------------------- 机电本体层
MX0, MX1 = 288.0, 314.0
RX0, RX1 = 318.0, 338.0
JX0, JX1 = 342.0, 373.0

box(ax, MX0, BY0, MX1, BY1)
mtext(ax, (MX0 + MX1) / 2.0, CY, [("钛虎 5060", True),
                                  "τ_e = Kt·iq"], gap=2.0)

box(ax, RX0, BY0, RX1, BY1)
mtext(ax, (RX0 + RX1) / 2.0, CY, [("锥齿轮", True), "1 : 2"], gap=2.0)

box(ax, JX0, BY0, JX1, BY1)
mtext(ax, (JX0 + JX1) / 2.0, CY, [("P 关节", True), "/ 负载"], gap=2.0)

# ---------------------------------------------------------------- 主链箭头
arrow(ax, (61.0, CY), (DX0, CY))
arrow(ax, (DX1, CY), (SIGX - SIGR, CY), ms=9)
arrow(ax, (SIGX + SIGR, CY), (EX0, CY), ms=9)
arrow(ax, (EX1, CY), (FX0, CY))
arrow(ax, (FX1, CY), (GX0, CY))
arrow(ax, (GX1, CY), (OX0, CY))
arrow(ax, (OX1, CY), (MX0, CY), ms=12)
arrow(ax, (MX1, CY), (RX0, CY), ms=10)
arrow(ax, (RX1, CY), (JX0, CY), ms=10)

# ================================================================ 前馈支路（τ_ff，虚线）
PY0 = 31.0
poly(ax, [(61.0, PY0), (SIGX, PY0), (SIGX, CY - SIGR)],
     color=C_DASH, lw=1.2, ls=(0, (5, 3)), z=1)
arrow(ax, (SIGX, CY - SIGR - 2.2), (SIGX, CY - SIGR),
      color=C_DASH, lw=1.2, ms=9)
tag(ax, 96.0, PY0, "τ_ff = 0（未启用，当前为纯 PD）")

# ================================================================ 反馈通道
PLY = 48.0   # 关节端位置
VLY = 36.0   # 关节端速度
ILY = 66.0   # 相电流

# 位置反馈：P 关节 -> 虚拟弹簧阻尼
poly(ax, [(JX0 + 15.0, BY0), (JX0 + 15.0, PLY), (104.0, PLY), (104.0, BY0)])
tag(ax, 200.0, PLY,
    "编码器 p  ·  MPT 24 bit · BUS 2.5 Mbps · 200 Hz · × encoder_direction")

# 速度反馈：由位置差分得到（分支点 220）
poly(ax, [(220.0, PLY), (220.0, VLY), (88.0, VLY), (88.0, BY0)])
tag(ax, 155.0, VLY, "差分 + 中值 + IIR 10 Hz  →  速度链滞后 ≈ 25.9 ms")

# 相电流反馈：电机 -> 电流环
poly(ax, [(MX0 + 13.0, BY0), (MX0 + 13.0, ILY), (OX0 + 11.0, ILY),
          (OX0 + 11.0, BY0)])
tag(ax, (OX0 + MX0) / 2.0 + 2.0, ILY, "相电流 i_q")

# ================================================================ 底部要点
NY = [13.6, 9.6, 5.6, 1.6]
notes = [
    "① 关节端速度不是编码器直读：位置差分 + 三点中值 + 10 Hz 一阶低通，"
    "差分 2.5 ms + 中值 5.0 ms + 滤波群延迟 15.9 ms + 采样平均 2.5 ms ≈ 25.9 ms（≈ 5.2 个 200 Hz 周期）。",
    "② 前馈系数 ff_A / ff_B / ff_C / ff_Fc / ff_b 全为 0，jointFeedforwardTorque() 恒输出 0，"
    "当前实际控制律 = 纯 PD（kp = 320 Nm/rad，kd = 15 Nm·s/rad）。",
    "③ 指令力矩在电机端被 10.56 Nm 硬门限截断（对应关节端 21.12 Nm）；"
    "越限即 sendStop。反馈侧另有 |I| ≤ 1.80 A、|τ_M| ≤ 10.56 Nm、|ω_M| ≤ 9.00 rad/s 三道门禁。",
    "④ MIT 帧内 kp / kd / pos / spd 全部传 0，驱动器只当力矩源使用；"
    "位置闭环 200 Hz 完全跑在主机侧 —— 编码器读数、差分滤波、PD 计算三者共用同一时钟。",
]
for y, txt in zip(NY, notes):
    ax.text(4.0, y, txt, ha="left", va="center", fontsize=F_NOTE, color=C_SUB)

# ================================================================ 保存
os.makedirs(OUT_DIR, exist_ok=True)
fig.savefig(OUT_PNG, facecolor=C_BG)
plt.close(fig)
print(f"saved: {OUT_PNG}")