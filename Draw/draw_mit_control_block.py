#!/usr/bin/env python3
"""生成 MIT 闭环控制程序框图（P1 / P2 关节）。

用法：
    python3 Draw/draw_mit_control_block.py

输出：
    Draw/pic/mit_control_block.png

说明：本脚本只画图，不参与任何控制逻辑，不打开串口 / CAN。
"""

import os

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import FancyArrowPatch, FancyBboxPatch, Rectangle

plt.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "Noto Sans CJK SC"]
plt.rcParams["axes.unicode_minus"] = False

OUT_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "pic")
OUT_PNG = os.path.join(OUT_DIR, "mit_control_block.png")

W, H = 300.0, 470.0

C_BG = "#ffffff"
C_IN = "#e8f1fb"
C_IN_E = "#2f6fb5"
C_CALC = "#eaf6ec"
C_CALC_E = "#2e8b57"
C_SEND = "#fff4e0"
C_SEND_E = "#d98200"
C_GATE = "#fdecec"
C_GATE_E = "#c0392b"
C_OUT = "#f2ecf7"
C_OUT_E = "#7d4fa8"
C_TXT = "#1a1a1a"
C_ARW = "#444444"
C_RED = "#c0392b"

F_ENC = 8.6
F_STEP_H = 11.0
F_STEP_B = 8.6
F_GATE_H = 11.5
F_GATE_B = 8.6
F_TBL = 9.0
F_TBL_H = 9.6


def box(ax, x0, y0, x1, y1, fc, ec, lw=1.4, r=0.9):
    ax.add_patch(FancyBboxPatch(
        (x0, y0), x1 - x0, y1 - y0,
        boxstyle=f"round,pad=0,rounding_size={r}",
        facecolor=fc, edgecolor=ec, linewidth=lw, zorder=2))


def arrow(ax, p0, p1, color=C_ARW, lw=1.6, rad=0.0, ls="-", ms=14, style="-|>"):
    ax.add_patch(FancyArrowPatch(
        p0, p1, arrowstyle=style, mutation_scale=ms, color=color,
        linewidth=lw, linestyle=ls, zorder=1,
        connectionstyle=f"arc3,rad={rad}", shrinkA=0, shrinkB=0))


# ---------------------------------------------------------------- 画布
fig = plt.figure(figsize=(20, 26))
ax = fig.add_axes([0, 0, 1, 1])
ax.set_xlim(0, W)
ax.set_ylim(0, H)
ax.axis("off")
ax.add_patch(Rectangle((0, 0), W, H, facecolor=C_BG, edgecolor="none", zorder=0))

# ---------------------------------------------------------------- 标题
ax.text(W / 2, 462, "MIT 闭环控制框图 —— P 关节（P1 / P2）", ha="center", va="center",
        fontsize=30, weight="bold", color=C_TXT)
ax.text(W / 2, 449, "钛虎 5060 电机 · MPT 外挂编码器 · MIT 帧内 kp/kd/pos/spd 全传 0，"
                    "位置闭环 100% 在编码器 + 本程序内完成",
        ha="center", va="center", fontsize=13, color="#555555")
ax.text(W / 2, 440, "tests/p_joint_mit_test_P1.cpp:1287-1474   /   "
                    "tests/p_joint_mit_test_P2.cpp（同构）",
        ha="center", va="center", fontsize=10.5, color="#888888")

LX0, LX1 = 2.0, 84.0
CX0, CX1 = 94.0, 206.0
RX0, RX1 = 214.0, 298.0

# ================================================================ 左列输入
ax.text(LX0, 431, "输 入", fontsize=12, weight="bold", color=C_IN_E, va="bottom")

tx0, tx1, ty0, ty1 = LX0, LX1, 400.0, 428.0
box(ax, tx0, ty0, tx1, ty1, C_IN, C_IN_E)
ax.text((tx0 + tx1) / 2, ty1 - 5.0, "【输入 1】轨迹 CSV", ha="center", va="center",
        fontsize=12, weight="bold", color=C_IN_E, zorder=4)
ax.text((tx0 + tx1) / 2, ty0 + 11.5,
        "Data_logger/trajectories/\np_joint_trajectory_P1.csv",
        ha="center", va="center", fontsize=F_ENC, color=C_TXT, zorder=4, linespacing=1.5)
ax.text(LX0 + 1.5, 393.5, "★ CSV 里 kp/kd 两列是装饰列，不生效",
        fontsize=8.6, color=C_RED, ha="left", va="center")

# ---- 编码器线程 ----
ey0, ey1 = 282.0, 386.0
box(ax, LX0, ey0, LX1, ey1, "#f7fbf7", C_CALC_E, lw=1.8)
ax.text((LX0 + LX1) / 2, ey1 - 6.0, "【输入 2】编码器线程（独立线程 200 Hz）",
        ha="center", va="center", fontsize=11.2, weight="bold", color=C_CALC_E, zorder=4)
enc_body = "\n".join([
    "sendReadRequest()",
    "  → 失败: consecutive_failures++",
    "receiveSample(timeout = 6 ms)",
    "  ├ sample.error → consecutive_errors++",
    "  │                 保留旧 angle / stamp",
    "  └ 正常 → q_raw = wrapRad(angle_deg·π/180)",
    "        ├ 解缠: Δ = wrapRad(q − q_prev)",
    "        │        q_unwrap += Δ",
    "        ├ q = encoder_direction · q_unwrap",
    "        │     ★ P1 = −1.0   P2 = +1.0",
    "        ├ dq_raw = (q[n] − q[n−1])",
    "        │          ÷ (t[n] − t[n−1])",
    "        │     相邻帧差分，BaselineFrames = 1",
    "        ├ median3( dq[n−2], dq[n−1], dq[n] )",
    "        ├ dq = dq_prev + α·(median − dq_prev)",
    "        │     α = lowPassAlpha(5 ms, 10 Hz)",
    "        │       = 0.2387",
    "        └ 写信箱（mutex）: valid / angle_rad /",
    "             velocity_rad_s / stamp / status /",
    "             consecutive_errors",
])
ax.text(LX0 + 2.0, ey1 - 12.0, enc_body, ha="left", va="top",
        fontsize=F_ENC, color=C_TXT, zorder=4, linespacing=1.45)
ax.text((LX0 + LX1) / 2, ey0 + 4.5,
        "★ 速度链路累计滞后 ≈ 25.9 ms\n（差分 2.5 + 中值 5.0 + IIR 15.9 + 信箱 2.5）",
        ha="center", va="center", fontsize=8.6, color=C_RED, weight="bold",
        zorder=4, linespacing=1.4)

# ---- CAN 反馈 ----
cy0, cy1 = 230.0, 266.0
box(ax, LX0, cy0, LX1, cy1, C_IN, C_IN_E)
ax.text((LX0 + LX1) / 2, cy1 - 5.5, "【输入 3】CAN 电机反馈", ha="center", va="center",
        fontsize=12, weight="bold", color=C_IN_E, zorder=4)
ax.text((LX0 + LX1) / 2, cy0 + 13.0,
        "MitFeedback{ error_code, position_rad,\n"
        "  speed_rad_s, current_a, torque_nm,\n"
        "  coil_temp_c, board_temp_c }",
        ha="center", va="center", fontsize=F_ENC - 0.4, color=C_TXT, zorder=4,
        linespacing=1.5)
ax.text((LX0 + LX1) / 2, cy0 + 4.0,
        "★ pos/vel 是电机端，torque 是减速箱输出端\n→ 供门禁 ③ 与日志 10~14 列",
        ha="center", va="center", fontsize=8.4, color=C_RED, weight="bold",
        zorder=4, linespacing=1.4)

# ================================================================ 中列控制环
ax.text(CX0, 431, "控 制 环（每 5 ms 一拍）", fontsize=12, weight="bold",
        color=C_CALC_E, va="bottom")

steps = [
    ("① 取时间基准与期望值",
     "elapsed = now − begin ;   t = min(elapsed, rows.back().t)\n"
     "(q_d, dq_d) = sample(rows, t)   ← 线性插值，t≤0 取首点，t≥末点取末点",
     C_CALC, C_CALC_E),
    ("② 读编码器信箱 + 算判据",
     "e = encoder_state（mutex 整结构体拷贝）\n"
     "age = e.valid ? (now − e.stamp) : 1e9 ;   err = |q_d − e.angle_rad|",
     C_CALC, C_CALC_E),
    ("③ 前馈 τ_ff（五项，逐拍实时算）",
     "latch = 到向锁存（死区 ±0.005 rad/s 内保持；|err|>0.5° 时按 err 符号重对齐）\n"
     "τ_ff = A·cos(q) + B·sin(q) + C + Fc·latch + b·vd + feedforward_joint_nm\n"
     "★ 当前 A=B=C=Fc=b=0  →  τ_ff ≡ 0，实际跑的是纯 PD",
     C_CALC, C_CALC_E),
    ("④ 外环 PD（全部在关节端）",
     "τ_JD = kp·(q_d − q) + kd·(dq_d − dq) + τ_ff\n"
     "★ P1: kp=320 Nm/rad, kd=15 Nm·s/rad    P2: kp=200, kd=8",
     C_CALC, C_CALC_E),
    ("⑤ 关节端 → 电机端（÷ 锥齿轮比）",
     "τ_MD = τ_JD / motor_output_per_joint = τ_JD / 2.0",
     C_CALC, C_CALC_E),
    ("⑥ 有限性检查 + ⑦ 放大",
     "isfinite(τ_MD)? 否 → 停止\n"
     "τ_M = τ_MD × safety_scale(=1.00) ;   τ_J = τ_M × 2.0（仅写日志用）",
     C_CALC, C_CALC_E),
    ("⑧ 打包并发送 MIT 帧（每拍 1 帧）",
     "packMitCommand(model, id, kp=0, kd=0, pos=0, spd=0, torque=τ_M)\n"
     "can.send(frame) ────→ 驱动器（纯力矩模式，驱动器侧无位置兜底）",
     C_SEND, C_SEND_E),
    ("⑨ 读电机反馈",
     "readMotorFeedback()  →  motor_feedback , motor_feedback_stamp\n"
     "age = now − stamp ;   if (age > 0.15 s) → 抱闸 + break",
     C_CALC, C_CALC_E),
    ("⑩ 写日志 15 列 + 统计",
     "joint_min / joint_max / tracking_err_max / peak τ / peak current\n"
     "未使能检测：|τ_M|>0.5 且 |I|<0.05 → unpowered_frames++",
     C_CALC, C_CALC_E),
    ("⑪ 轨迹结束判定 + ⑫ 节拍推进",
     "t ≥ rows.back().t ? 是 → break\n"
     "tick += 5 ms ;  if (tick < now) tick = now + 5 ms ;  sleep_until(tick)",
     C_OUT, C_OUT_E),
]

STEP_TOP, SH, SGAP = 428.0, 12.0, 2.8
centers = []
for i, (head, body, fc, ec) in enumerate(steps):
    y1 = STEP_TOP - i * (SH + SGAP)
    y0 = y1 - SH
    box(ax, CX0, y0, CX1, y1, fc, ec, lw=1.5)
    ax.text((CX0 + CX1) / 2, y1 - 3.4, head, ha="center", va="center",
            fontsize=F_STEP_H, weight="bold", color=ec, zorder=4)
    ax.text((CX0 + CX1) / 2, y1 - 8.4, body, ha="center", va="center",
            fontsize=F_STEP_B, color=C_TXT, zorder=4, linespacing=1.45)
    centers.append((y0, y1))

for i in range(len(steps) - 1):
    arrow(ax, ((CX0 + CX1) / 2, centers[i][0]),
          ((CX0 + CX1) / 2, centers[i + 1][1]), lw=1.7, ms=16)

# 轨迹 → ①
arrow(ax, ((tx0 + tx1) / 2, ty0), (CX0 + 24, centers[0][1]), lw=1.7, ms=16)
ax.text((tx0 + tx1) / 2 + 3, ty0 - 5.5, "q_d , dq_d", fontsize=9.5, color=C_IN_E,
        weight="bold", ha="left", va="center")
# 编码器 → ②
arrow(ax, (LX1, 332), (CX0, centers[1][1] - SH / 2), lw=1.7, ms=16)
ax.text(LX1 + 0.8, 336, "信箱\nq , dq", fontsize=9, color=C_CALC_E, weight="bold",
        ha="left", va="bottom", linespacing=1.25)
# 循环回边
arrow(ax, (CX0, centers[-1][0]), (CX0, centers[0][1]), lw=1.7, ms=16,
      rad=-0.32, color=C_OUT_E)
ax.text(CX0 - 2.4, (centers[0][0] + centers[-1][1]) / 2 - 30,
        "每 5 ms 重复（200 Hz）", fontsize=9.5, color=C_OUT_E, weight="bold",
        rotation=90, ha="center", va="center")

ax.text((CX0 + CX1) / 2, 273, "▲ ① ~ ⑫ 是同一拍内的执行顺序；回边为下一拍",
        ha="center", va="center", fontsize=9.5, color=C_OUT_E, weight="bold")

# ================================================================ 右列门禁
ax.text(RX0, 431, "保 护 门 禁（任一触发 → 抱闸停机）", fontsize=12, weight="bold",
        color=C_GATE_E, va="bottom")

gates = [
    (362, 390, "门禁 ①  编码器 / 轨迹 / 位置",
     "if ( !e.valid                       ← 从未收到样点\n"
     "   ‖ age > 0.05 s        (feedback_timeout_s)\n"
     "   ‖ consecutive_errors ≥ 10   → 实际 50 ms\n"
     "   ‖ err > 10°            (max_tracking_error_deg)\n"
     "   ‖ q ∉ [−130°, +130°]   (joint_position_min/max)\n"
     "   ) → sendStop() 抱闸 + 打印原因 + break",
     centers[1]),
    (330, 356, "门禁 ②  发送力矩钳位",
     "if ( |τ_M| > 10.56 Nm )        ← 13.2 × 80%\n"
     "   → sendStop() 抱闸 + break\n"
     "★ 硬停机，不是渐进饱和",
     centers[6]),
    (300, 326, "门禁 ③  电机反馈三条件（OR）",
     "|current_a|     > 1.80 A      (±9 A × 20%)\n"
     "|torque_nm|     > 10.56 Nm    (13.2 × 80%)\n"
     "|speed_rad_s|   > 9.00 rad/s  (±18 × 50%)\n"
     "任一成立 → sendStop() + break",
     centers[7]),
    (276, 294, "门禁 ④  未使能检测",
     "if (|τ_M|>0.5 && |I|<0.05) ++unpowered_frames\n"
     "if (unpowered_frames > 200×0.5 = 100 帧) → break",
     centers[9]),
]

for gy0, gy1, ghead, gbody, (cy0, cy1) in gates:
    box(ax, RX0, gy0, RX1, gy1, C_GATE, C_GATE_E, lw=1.7)
    ax.text((RX0 + RX1) / 2, gy1 - 4.2, ghead, ha="center", va="center",
            fontsize=F_GATE_H, weight="bold", color=C_GATE_E, zorder=4)
    ax.text(RX0 + 2.2, gy1 - 9.5, gbody, ha="left", va="top",
            fontsize=F_GATE_B, color=C_TXT, zorder=4, linespacing=1.45)
    arrow(ax, (CX1, (cy0 + cy1) / 2), (RX0, (gy0 + gy1) / 2),
          color=C_RED, lw=1.5, ls=(0, (5, 2.5)), ms=14)

box(ax, RX0, 258, RX1, 272, C_GATE_E, "#7b241c", lw=1.7)
ax.text((RX0 + RX1) / 2, 265, "sendStop() → 抱闸 + 打印原因 + break",
        ha="center", va="center", fontsize=10.5, weight="bold", color="#ffffff",
        zorder=4)
for gy0, *_ in gates:
    ax.add_patch(FancyArrowPatch(
        (RX1 - 13, gy0), (RX1 - 13, 272), arrowstyle="-", color=C_RED,
        linewidth=1.4, linestyle=(0, (2, 3)), zorder=1))

# ================================================================ 中部两张表
MID_TOP = 208.0

# ---- MIT 帧字段 ----
ltx0, ltx1 = 2.0, 146.0
ax.text(ltx0, MID_TOP + 6, "输出 A：CAN MIT 帧字段（mit_protocol.cpp:74-89）",
        fontsize=12.5, weight="bold", color=C_SEND_E, va="bottom")
mit_rows = [
    ("字段", "位宽", "编码范围", "本程序实际值"),
    ("kp", "12 bit", "0 ~ 1000", "0.0"),
    ("kd", "9 bit", "0 ~ 30", "0.0"),
    ("position", "16 bit", "±12.5 rad", "0.0"),
    ("speed", "12 bit", "±18 rad/s", "0.0"),
    ("torque", "12 bit", "±13.2 Nm（5060）", "τ_M   ← 唯一有效字段"),
]
colx = [ltx0 + 2, ltx0 + 28, ltx0 + 50, ltx0 + 100]
rh = 11.0
for r, row in enumerate(mit_rows):
    yy = MID_TOP - 4 - r * rh
    if r == 0:
        ax.add_patch(Rectangle((ltx0, yy - rh / 2 - 1), ltx1 - ltx0, rh,
                               facecolor="#f6e3c8", edgecolor=C_SEND_E,
                               linewidth=0.9, zorder=2))
        w, fs = "bold", F_TBL_H
    else:
        w, fs = ("bold" if r == 5 else "normal"), F_TBL
        if r % 2 == 0:
            ax.add_patch(Rectangle((ltx0, yy - rh / 2 - 1), ltx1 - ltx0, rh,
                                   facecolor="#fffaf2", edgecolor="none", zorder=2))
    for c, cell in enumerate(row):
        ax.text(colx[c], yy, cell, ha="left", va="center", fontsize=fs,
                color=C_RED if (r == 5 and c == 3) else C_TXT, weight=w, zorder=4)
ax.text(ltx0 + 1.5, MID_TOP - 4 - 5 * rh - 9.5,
        "★ mitFloatToUint 用 clamp 静默饱和、不报错；当前 kp/kd/pos/spd 全 0，只有 torque 有值。",
        fontsize=9.0, color=C_RED, ha="left", va="center")
ax.text(ltx0 + 1.5, MID_TOP - 4 - 5 * rh - 20,
        "★ 代码先做 10.56 Nm 钳位检查、再打包，所以双重保护：钳位先停，clamp 不会触发。",
        fontsize=9.0, color="#666666", ha="left", va="center")

# ---- 日志 15 列 ----
rtx0, rtx1 = 156.0, 298.0
ax.text(rtx0, MID_TOP + 6, "输出 B：日志 15 列（P1:984-988）",
        fontsize=12.5, weight="bold", color=C_OUT_E, va="bottom")
log_rows = [
    ("#", "列名", "含义"),
    ("1", "time_s", "拍时刻（相对 begin）"),
    ("2", "target_joint_pos_rad", "q_d 期望位置（关节端）"),
    ("3", "target_joint_vel_rad_s", "dq_d 期望速度（关节端）"),
    ("4", "encoder_joint_pos_rad", "q 实测位置（关节端）★"),
    ("5", "encoder_joint_vel_rad_s", "dq 实测速度（IIR 后）★"),
    ("6", "raw_joint_torque_cmd_nm", "τ_JD 未除 2（关节端）"),
    ("7", "safe_joint_torque_cmd_nm", "τ_J 做完安全系数（关节端）"),
    ("8", "raw_motor_torque_cmd_nm", "τ_MD ÷2 之后（电机端）"),
    ("9", "safe_motor_torque_cmd_nm", "τ_M 实际发送值 ★判门禁用"),
    ("10", "motor_pos_rad", "电机端，关节端需 ÷2 ★★"),
    ("11", "motor_vel_rad_s", "电机端，关节端需 ÷2 ★★"),
    ("12", "motor_current_a", "相电流"),
    ("13", "motor_torque_nm", "= I × 0.089 × 81（输出端）"),
    ("14", "encoder_status", "0 = 正常"),
    ("15", "feedforward_joint_cmd_nm", "五项前馈输出（当前恒 0）"),
]
lcolx = [rtx0 + 1.5, rtx0 + 8, rtx0 + 56]
lrh = 6.0
for r, row in enumerate(log_rows):
    yy = MID_TOP - 8 - r * lrh
    if r == 0:
        ax.add_patch(Rectangle((rtx0, yy - lrh / 2 - 0.8), rtx1 - rtx0, lrh,
                               facecolor="#e6dfef", edgecolor=C_OUT_E,
                               linewidth=0.9, zorder=2))
        w, fs = "bold", F_TBL_H
    else:
        w, fs = "normal", F_TBL - 0.6
        if r % 2 == 0:
            ax.add_patch(Rectangle((rtx0, yy - lrh / 2 - 0.8), rtx1 - rtx0, lrh,
                                   facecolor="#faf8fc", edgecolor="none", zorder=2))
    for c, cell in enumerate(row):
        ax.text(lcolx[c], yy, cell, ha="left", va="center", fontsize=fs,
                color=C_RED if (r in (4, 5, 10, 11) and c == 2) else C_TXT,
                weight=w, zorder=4)
ax.text(rtx0, 103.5, "文件：Data_logger/measurements/p_joint_mit_test_log_P1.csv",
        fontsize=9.0, color="#666666", ha="left", va="center")

# ================================================================ 参数总表
BT = 97.0
ax.text(2.0, BT + 5, "参数总表（P1 / P2 差异化）", fontsize=13, weight="bold",
        color=C_TXT, va="bottom")

params = [
    ("参数", "P1", "P2", "单位", "物理含义", "P1 行号"),
    ("motor_id", "2", "3", "—", "CAN 从站 ID", ":50"),
    ("encoder_direction", "−1.0", "+1.0", "—", "编码器角 → 关节角符号", ":58"),
    ("motor_output_per_joint", "2.0", "2.0", "—", "1:2 锥齿轮（总减速 81×2=162）", ":56"),
    ("kp_joint", "320", "200", "Nm/rad", "外环位置刚度", ":129"),
    ("kd_joint", "15", "8", "Nm·s/rad", "外环阻尼", ":130"),
    ("ff_A / ff_B / ff_C / ff_Fc / ff_b", "全 0", "全 0", "—",
     "五项前馈（文档有真值，源码未填）", ":157-161"),
    ("feedforward_joint_nm", "0.0", "0.0", "Nm", "经验偏置（附加常数）", ":189"),
    ("safety_scale", "1.00", "1.00", "—", "输出放大系数", ":195"),
    ("max_command_motor_torque_nm", "10.56", "10.56", "Nm", "发送力矩钳位（13.2×80%）", ":196"),
    ("max_feedback_current_a", "1.80", "1.80", "A", "反馈电流门限（±9×20%）", ":203"),
    ("max_feedback_motor_torque_nm", "10.56", "10.56", "Nm", "反馈力矩门限（13.2×80%）", ":208"),
    ("max_feedback_motor_speed_rad_s", "9.00", "9.00", "rad/s", "反馈速度门限（±18×50%）", ":209"),
    ("joint_position_min/max_deg", "−130 / +130", "−190 / +70", "°", "软限位（机械范围外 10°）", ":215-216"),
    ("control_hz / encoder_hz", "200 / 200", "200 / 200", "Hz", "控制环 / 编码器采样频率", ":217 / :230"),
    ("velocity_filter_cutoff_hz", "50", "50", "Hz", "速度 IIR 截止频率", ":262"),
    ("feedback_timeout_s", "0.05", "0.05", "s", "样点年龄门限", ":266"),
    ("max_consecutive_encoder_errors", "10", "10", "帧", "连续错误门限（≡ 50 ms）", ":270"),
    ("max_tracking_error_deg", "10.0", "10.0", "°", "跟踪误差停机门禁", ":284"),
    ("motor_feedback_timeout_s", "0.15", "0.15", "s", "电机反馈超时", ":286"),
    ("startup_align_tolerance_deg", "15.0", "15.0", "°", "起跑前实际角与轨迹首点偏差", ":66"),
]
pcolx = [2.0, 80.0, 104.0, 130.0, 156.0, 284.0]
prh = 3.75
for r, row in enumerate(params):
    yy = BT - 2 - r * prh
    if r == 0:
        ax.add_patch(Rectangle((1.0, yy - prh / 2 - 0.6), 298.0, prh,
                               facecolor="#dfe8f3", edgecolor=C_IN_E,
                               linewidth=0.9, zorder=2))
        w, fs = "bold", F_TBL_H
    else:
        w, fs = "normal", F_TBL - 0.6
        if r % 2 == 0:
            ax.add_patch(Rectangle((1.0, yy - prh / 2 - 0.6), 298.0, prh,
                                   facecolor="#f7f9fc", edgecolor="none", zorder=2))
    for c, cell in enumerate(row):
        ha = "right" if c == 5 else "left"
        xpos = pcolx[c] + (8.0 if c == 5 else 0.0)
        hot = r in (4, 5, 6)
        ax.text(xpos, yy, cell, ha=ha, va="center", fontsize=fs,
                color=C_RED if hot and c in (1, 2) else C_TXT, weight=w, zorder=4)

# ================================================================ 结论条
ax.text(W / 2, 14,
        "排查要点：① 前馈五项全 0 → 平轴重力矩全靠 kp·err 硬扛    ② dq 滞后 25.9 ms → kd 相位失真    "
        "③ MIT 帧 kp/kd 全送 0 → 驱动器无位置兜底    ④ 日志 10/11 列是电机端，关节端需 ÷2",
        ha="center", va="center", fontsize=11, color=C_RED, weight="bold")

os.makedirs(OUT_DIR, exist_ok=True)
fig.savefig(OUT_PNG, dpi=150, facecolor=C_BG)
print("saved:", OUT_PNG)
print("size:", os.path.getsize(OUT_PNG), "bytes")