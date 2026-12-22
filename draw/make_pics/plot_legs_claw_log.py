#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""腿 A 四关节 + 三指手爪协同测试日志绘图（legs_single_claw_main 产物）。

数据源（同一次运行写出的两份 CSV）：
    legs_single_claw_leg.csv     腿臂四关节，~10 Hz，17 列（写在启动时的 CWD，默认仓库根）
    legs_single_claw_claw.csv    手爪，逐帧混合写入，16 列

★ 两份日志的时钟同源、零点不同：手爪 t_s + offset = 腿臂 time_s。
  offset 默认自动估计（腿臂静态平台端点 × 手爪采样窗口端点，容差 80 ms），
  也可用 --offset 手动指定，或 --no-offset 关闭对齐。

★ 手爪 CSV 是「收到一种帧就写一行」的混合格式（见 claw_logger.cpp:60-106），
  必须先按帧类型拆分再画，否则角度曲线会在 0 与 99° 之间剧烈锯齿。

用法：
    python3 draw/make_pics/plot_legs_claw_log.py                  # 全自动
    python3 draw/make_pics/plot_legs_claw_log.py --offset -14.29  # 手动指定偏移
    python3 draw/make_pics/plot_legs_claw_log.py --offset auto --outdir draw/pics
"""

from __future__ import annotations

import argparse
import math
from pathlib import Path
from typing import Sequence

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# 同目录复用 plot_legs_log.py 的既有工具函数（该脚本 main() 受 __name__ 保护，导入无副作用）
import plot_legs_log as pl

SCRIPT_DIR = Path(__file__).resolve().parent      # draw/make_pics
DRAW_DIR = SCRIPT_DIR.parent                       # draw
REPO_ROOT = DRAW_DIR.parent                        # 仓库根

DEFAULT_PARAMS = REPO_ROOT / "params" / "joint" / "legs_joint_params.json"
DEFAULT_OUTDIR = DRAW_DIR / "pics"

# legs_single_claw_main 的 --log / --claw-log 默认值同样是相对 CWD 的文件名（不走 data_logger）。
LEG_LOG_FALLBACKS = [
    REPO_ROOT / "legs_single_claw_leg.csv",
    REPO_ROOT / "build" / "bin" / "legs_single_claw_leg.csv",
]
CLAW_LOG_FALLBACKS = [
    REPO_ROOT / "legs_single_claw_claw.csv",
    REPO_ROOT / "build" / "bin" / "legs_single_claw_claw.csv",
]

if Path.cwd() not in (REPO_ROOT, REPO_ROOT / "build" / "bin"):
    LEG_LOG_FALLBACKS.append(Path.cwd() / "legs_single_claw_leg.csv")
    CLAW_LOG_FALLBACKS.append(Path.cwd() / "legs_single_claw_claw.csv")

# 轨迹段名（与 legs_single_claw_main.cpp:1420-1443 的 plan[] 文案一致）
MOTION_LABELS = (
    "第一段 · 腿臂展开（P1 0→+90°，P2 0→−90°）",
    "第三段 · 髋部摆动（Y1 0→+90°，Y2 0→−90°）",
    "第四段 · 腿臂收回（P1 +90°→0，P2 −90°→0）",
    "第六段 · 髋部回中（Y1 +90°→0，Y2 −90°→0）",
)
QUIET_LABELS = (
    "第二段 · 静默 + 手爪闭合",
    "第五段 · 静默 + 手爪张开",
)

FINGER_NAMES = ("M1", "M2", "M3")
FINGER_COLORS = ("#0b7285", "#e8590c", "#5f3dc4")

STATE_TEXT = {0: "Idle", 1: "Moving", 2: "Hold", 3: "Fault"}

# 手爪帧类型判别阈值（实测：status 帧 state>=0；diagnostic 帧 hall>=0；position 帧两者皆 -1）
CLAW_GAP_S = 0.3          # 相邻手爪采样间隔超过此值即认为进入空档
PLOT_GAP_S = 0.5          # 绘图时超过此间隔即插入 NaN 断开
# 五次多项式的首末速度为 0，导致段首末几个采样的目标变化量极小（~1e-6 rad）。
# 阈值必须足够小，否则「段边界附近的小变化」会把运动段和静默平台都切碎，
# 进而让 offset 估计拿到一堆伪端点。1e-5 rad ≈ 0.00057°，实测能干净切出 4 段。
STEP_TOL_RAD = 1e-5       # 腿臂 target 相邻采样变化小于此值视为「静止」
MIN_PLATEAU_S = 0.4       # 静态平台最短时长
MIN_MOTION_S = 1.0        # 运动段最短时长
MATCH_TOL_S = 0.08        # 偏移估计的匹配容差


# =============================================================================
#  手爪日志：加载 + 按帧类型拆分
# =============================================================================
def load_claw_frames(path: Path) -> tuple[list[str], dict[str, dict[str, np.ndarray]]]:
    """读手爪 CSV，按帧类型拆成 position / diagnostic / status 三组。

    判别依据（claw_logger.cpp:60-106 每写一行就清零，因此非本类字段留默认 -1）：
        state >= 0                        -> status 帧
        state <  0 且 m1_hall >= 0        -> diagnostic 帧（含 hall / duty）
        其余                              -> position 帧（含三指角度）
    """
    headers, data = pl.load_csv_numeric(path, "手爪日志")
    col = {name: pl.column(headers, name, path) for name in headers}

    state = data[:, col["state"]]
    hall1 = data[:, col["m1_hall"]]

    is_status = state >= 0
    is_diag = (~is_status) & (hall1 >= 0)
    is_pos = (~is_status) & (~is_diag)

    frames: dict[str, dict[str, np.ndarray]] = {}
    for kind, mask in (("position", is_pos), ("diagnostic", is_diag), ("status", is_status)):
        group: dict[str, np.ndarray] = {}
        for name in headers:
            group[name] = data[mask, col[name]]
        frames[kind] = group
    return headers, frames


# =============================================================================
#  轨迹结构：从腿臂 target 列自动识别运动段与静态平台
# =============================================================================
def target_steps(targets: np.ndarray) -> np.ndarray:
    """每个采样点相对上一点的最大关节目标变化量（rad）。首点记为 0。"""
    n = targets.shape[0]
    step = np.zeros(n, dtype=float)
    if n > 1:
        step[1:] = np.max(np.abs(np.diff(targets, axis=0)), axis=1)
    return step


def bool_runs(mask: np.ndarray) -> list[tuple[int, int]]:
    """连续 True 区间的 [start, end] 索引（闭区间）。"""
    out: list[tuple[int, int]] = []
    start = None
    for i, value in enumerate(mask):
        if value and start is None:
            start = i
        elif not value and start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(mask) - 1))
    return out


def bool_runs_gapped(
    mask: np.ndarray, times: np.ndarray, gap_s: float = PLOT_GAP_S
) -> list[tuple[int, int]]:
    """同 bool_runs，但在采样间隔超过 gap_s 处强制断开。

    ★ 必须用它处理手爪状态量：手爪日志中间有 ~20 s 完全没采样，若只用 bool_runs，
      前后两次互不相关的 fault 会被判成「一段连续故障」，把整整 20 s 都涂红。
    """
    out: list[tuple[int, int]] = []
    start = None
    for i, value in enumerate(mask):
        if value and start is None:
            start = i
        elif not value and start is not None:
            out.append((start, i - 1))
            start = None
        elif value and start is not None and i > 0 and times[i] - times[i - 1] > gap_s:
            out.append((start, i - 1))
            start = i
    if start is not None:
        out.append((start, len(mask) - 1))
    return out


def split_motion_plateau(
    times: np.ndarray, targets: np.ndarray
) -> tuple[list[tuple[float, float]], list[tuple[float, float]]]:
    """返回 (运动段列表, 静态平台列表)，元素为 (t_start, t_end)。"""
    step = target_steps(targets)
    still = step <= STEP_TOL_RAD

    motions = [
        (float(times[a]), float(times[b]))
        for a, b in bool_runs(~still)
        if times[b] - times[a] >= MIN_MOTION_S
    ]
    plateaus = [
        (float(times[a]), float(times[b]))
        for a, b in bool_runs(still)
        if times[b] - times[a] >= MIN_PLATEAU_S
    ]
    return motions, plateaus


def split_claw_windows(times: np.ndarray, gap_s: float = CLAW_GAP_S) -> list[tuple[float, float]]:
    """按相邻采样间隔切分手爪连续写入窗口。"""
    if times.size == 0:
        return []
    breaks = np.nonzero(np.diff(times) > gap_s)[0]
    starts = np.concatenate(([0], breaks + 1))
    ends = np.concatenate((breaks, [times.size - 1]))
    return [(float(times[a]), float(times[b])) for a, b in zip(starts, ends)]


# =============================================================================
#  时间轴对齐：自动估计 offset
# =============================================================================
def estimate_offset(
    leg_times: np.ndarray,
    plateaus: list[tuple[float, float]],
    claw_windows: list[tuple[float, float]],
    tol_s: float = MATCH_TOL_S,
) -> tuple[float, list[tuple[float, float, float]]]:
    """用「平台端点 × 窗口端点」穷举打分估计 腿臂时间 = 手爪时间 + offset。

    返回 (offset, 匹配明细[(claw_t, leg_t, 残差ms), ...])。

    做法：候选 offset = 所有 (腿臂端点 − 手爪端点) 组合；对每个候选统计有多少个
    手爪端点能在容差内落到某个腿臂端点上，取命中数最多者（平局取 |offset| 最小）。
    仅用两端集合一一配对求平均会被跨段错配拉偏，切勿改回那种写法。
    """
    leg_bounds = [t for pair in plateaus for t in pair]
    claw_bounds = [t for pair in claw_windows for t in pair]
    if not leg_bounds or not claw_bounds:
        return 0.0, []

    candidates = sorted({round(l - c, 4) for l in leg_bounds for c in claw_bounds})

    best_delta = 0.0
    best_score = -1
    for delta in candidates:
        hits = 0
        for c in claw_bounds:
            shifted = c + delta
            if min(abs(shifted - l) for l in leg_bounds) < tol_s:
                hits += 1
        if hits > best_score or (hits == best_score and abs(delta) < abs(best_delta)):
            best_score = hits
            best_delta = delta

    matches: list[tuple[float, float, float]] = []
    for c in claw_bounds:
        shifted = c + best_delta
        nearest = min(leg_bounds, key=lambda l: abs(shifted - l))
        residual_ms = (shifted - nearest) * 1000.0
        if abs(residual_ms) < tol_s * 1000.0:
            matches.append((c, nearest, residual_ms))
    matches.sort()
    return best_delta, matches


def report_offset(
    delta: float, matches: list[tuple[float, float, float]], claw_windows, plateaus
) -> None:
    print("\n时间轴对齐（腿臂时间 = 手爪时间 + offset）：")
    print(f"  offset = {delta:+.4f} s")
    print(f"  腿臂静态平台端点：{[f'{t:.3f}' for p in plateaus for t in p]}")
    print(
        "  手爪采样窗口端点："
        f"{[f'{t:.3f}' for w in claw_windows for t in w]}（对齐后 "
        f"{[f'{t + delta:.3f}' for w in claw_windows for t in w]}）"
    )
    if not matches:
        print("  ★ 未找到任何匹配锚点：offset 可能估计错误，请用 --offset 手动指定")
        return
    print(f"  {'手爪 t_s':>12}{'腿臂 time_s':>14}{'残差(ms)':>12}")
    for c, l, res in matches:
        print(f"  {c:>12.3f}{l:>14.3f}{res:>12.1f}")
    residuals = np.array([m[2] for m in matches])
    print(
        f"  锚点 {len(matches)} 个，|残差| 中位 {np.median(np.abs(residuals)):.1f} ms，"
        f"最大 {np.abs(residuals).max():.1f} ms"
    )
    if len(matches) < 3 or np.median(np.abs(residuals)) > 50.0:
        print("  ★ 匹配质量不佳（锚点 < 3 或中位残差 > 50 ms），建议核对日志或手动 --offset")


# =============================================================================
#  NaN 断开
# =============================================================================
def nan_break(times: np.ndarray, series: list[np.ndarray], gap_s: float = PLOT_GAP_S):
    """在相邻采样间隔超过 gap_s 处插入 NaN，避免曲线跨空档连线。"""
    times = np.asarray(times, dtype=float)
    if times.size < 2:
        return times, series

    breaks = np.nonzero(np.diff(times) > gap_s)[0]
    if breaks.size == 0:
        return times, series

    out_t: list[np.ndarray] = []
    out_s: list[list[np.ndarray]] = [[] for _ in series]
    prev = 0
    for b in breaks:
        out_t.append(times[prev : b + 1])
        out_t.append(np.array([np.nan]))
        for k, y in enumerate(series):
            out_s[k].append(np.asarray(y)[prev : b + 1])
            out_s[k].append(np.array([np.nan]))
        prev = b + 1
    out_t.append(times[prev:])
    for k, y in enumerate(series):
        out_s[k].append(np.asarray(y)[prev:])

    merged = (np.concatenate(out_t), [np.concatenate(s) for s in out_s])
    return merged[0], merged[1]


# =============================================================================
#  段标注
# =============================================================================
def mark_segments(ax, motions, quiets, motions_labels=MOTION_LABELS, quiet_labels=QUIET_LABELS):
    """在坐标轴上标注运动段（淡蓝）与手爪动作段（淡橙）。"""
    for idx, (t0, t1) in enumerate(motions):
        ax.axvspan(t0, t1, color="#4c8fd6", alpha=0.08, zorder=0)
        label = motions_labels[idx] if idx < len(motions_labels) else f"运动段 {idx + 1}"
        ax.text(
            (t0 + t1) * 0.5,
            1.012,
            label.split("（")[0],
            transform=ax.get_xaxis_transform(),
            ha="center",
            va="bottom",
            fontsize=8,
            color="#1f4e79",
        )
    for idx, (t0, t1) in enumerate(quiets):
        ax.axvspan(t0, t1, color="#e8a33d", alpha=0.14, zorder=0)
        label = quiet_labels[idx] if idx < len(quiet_labels) else f"手爪段 {idx + 1}"
        ax.text(
            (t0 + t1) * 0.5,
            1.012,
            label.split(" · ")[-1],
            transform=ax.get_xaxis_transform(),
            ha="center",
            va="bottom",
            fontsize=8,
            color="#8a5a00",
        )


def mark_claw_windows(ax, windows, label_once=False):
    """把手爪实际有采样的窗口画成灰底（说明其余区间不是丢帧，而是没写日志）。"""
    for idx, (t0, t1) in enumerate(windows):
        ax.axvspan(t0, t1, color="#000000", alpha=0.06, zorder=0)
        if not label_once or idx == 0:
            ax.text(
                (t0 + t1) * 0.5,
                0.02,
                "手爪日志采样窗口",
                transform=ax.get_xaxis_transform(),
                ha="center",
                va="bottom",
                fontsize=7,
                color="#555555",
            )


# =============================================================================
#  手爪专项分析（控制台输出）
# =============================================================================
def report_claw(frames, delta: float, claw_windows_raw: list[tuple[float, float]]) -> None:
    pos = frames["position"]
    diag = frames["diagnostic"]
    stat = frames["status"]

    print("\n手爪帧统计（逐帧混合写入，已按类型拆分）：")
    for kind in ("position", "diagnostic", "status"):
        ts = frames[kind]["t_s"]
        print(f"  {kind:<12} {ts.size:>4} 行")

    print("\n手爪采样窗口（腿臂时间轴）：")
    for idx, (t0, t1) in enumerate(claw_windows_raw):
        print(f"  窗口 {idx + 1}: {t0 + delta:7.3f} → {t1 + delta:7.3f} s（{t1 - t0:5.3f} s）")
    total_span = pos["t_s"][-1] - pos["t_s"][0] if pos["t_s"].size else 0.0
    covered = sum(t1 - t0 for t0, t1 in claw_windows_raw)
    print(
        f"  首末跨度 {total_span:.3f} s，实际采样覆盖 {covered:.3f} s"
        f"（{(1 - covered / total_span) * 100 if total_span else 0:.0f}% 为空档，非丢帧）"
    )

    # 大幅占空比爆发（= Grip/Open 真正驱动电机的时段）
    if diag["t_s"].size:
        duty = diag["m1_duty"]
        hot = duty > 200
        if hot.any():
            print("\n手爪占空比爆发段（duty(M1) > 200‰，腿臂时间轴）：")
            for a, b in bool_runs_gapped(hot, diag["t_s"]):
                print(
                    f"  {diag['t_s'][a] + delta:7.3f} → {diag['t_s'][b] + delta:7.3f} s"
                    f"（{(diag['t_s'][b] - diag['t_s'][a]) * 1000:5.0f} ms）"
                    f" 峰值 duty={duty[a:b + 1].max():.0f}‰"
                )
        else:
            print("\n手爪占空比全程 < 200‰（本次运行没有真正驱动到电机？）")

        hall_moved = (
            (diag["m1_hall"][0], diag["m2_hall"][0], diag["m3_hall"][0]),
            (diag["m1_hall"][-1], diag["m2_hall"][-1], diag["m3_hall"][-1]),
        )
        print(f"  霍尔码首末：{hall_moved[0]} → {hall_moved[1]}（变化即证明手指真的动了）")

    if pos["t_s"].size:
        print("\n手爪角度节点（腿臂时间轴）：")
        print(f"  {'腿臂 time_s':>14}{'M1(°)':>10}{'M2(°)':>10}{'M3(°)':>10}")
        for idx in np.linspace(0, pos["t_s"].size - 1, min(8, pos["t_s"].size)).astype(int):
            print(
                f"  {pos['t_s'][idx] + delta:>14.3f}{pos['m1_deg'][idx]:>10.2f}"
                f"{pos['m2_deg'][idx]:>10.2f}{pos['m3_deg'][idx]:>10.2f}"
            )

    # fault 区间
    if stat["t_s"].size:
        bad = (stat["fault_mask"] > 0) | (stat["state"] == 3)
        if bad.any():
            print("\n手爪故障区间（state==Fault 或 fault_mask>0，腿臂时间轴）：")
            for a, b in bool_runs_gapped(bad, stat["t_s"]):
                mask = int(np.max(stat["fault_mask"][a : b + 1]))
                print(
                    f"  {stat['t_s'][a] + delta:7.3f} → {stat['t_s'][b] + delta:7.3f} s"
                    f"  fault_mask=0x{mask:02X}  state={STATE_TEXT.get(int(stat['state'][b]), '?')}"
                )
            print("  说明：fault_mask 含 M1/M2/M3 堵转位（0x01/0x02/0x04）时，"
                  "夹紧到限位属正常；含 0x40/0x80（同步/通信超时）才需处理。")


# =============================================================================
#  绘图
# =============================================================================
def plot_leg_position(times, actual, expected, tags, joints, motions, quiets, outdir, dpi):
    limits = []
    for joint in joints:
        low = joint.get("joint_position_min_deg")
        high = joint.get("joint_position_max_deg")
        limits.append((float(low), float(high)) if low is not None and high is not None else None)

    fig, axes = plt.subplots(figsize=(14, 6.6))
    pl.draw_panel(
        axes,
        times,
        [v * pl.RAD2DEG for v in actual],
        [v * pl.RAD2DEG for v in expected],
        tags,
        "关节位置（°）",
        "A 腿四关节位置：实际反馈 vs 目标轨迹（含手爪协同轨迹）",
        "实际",
        "目标",
        limits=limits,
    )
    mark_segments(axes, motions, quiets)
    pl.save_figure(fig, outdir / "leg_position.png", dpi)


def plot_leg_velocity(times, actual, expected, tags, motions, quiets, outdir, dpi):
    fig, axes = plt.subplots(figsize=(14, 6.6))
    pl.draw_panel(
        axes,
        times,
        [v * pl.RAD2DEG for v in actual],
        [v * pl.RAD2DEG for v in expected],
        tags,
        "关节速度（°/s）",
        "A 腿四关节速度：实际反馈 vs 目标速度（日志目标位置中心差分）",
        "实际",
        "目标",
    )
    mark_segments(axes, motions, quiets)
    pl.save_figure(fig, outdir / "leg_velocity.png", dpi)


def plot_leg_torque(times, actual, expected, tags, ylabel, note, motions, quiets, outdir, dpi):
    fig, axes = plt.subplots(figsize=(14, 6.6))
    pl.draw_panel(
        axes,
        times,
        actual,
        expected,
        tags,
        ylabel,
        f"A 腿四关节力矩：实际下发 vs 理论指令（{note}）",
        "实际",
        "理论指令",
    )
    mark_segments(axes, motions, quiets)
    pl.save_figure(fig, outdir / "leg_torque.png", dpi)


def plot_leg_tracking(times, error_deg, tags, tolerances, motions, quiets, outdir, dpi):
    fig, axes = plt.subplots(figsize=(14, 6.6))
    pl.draw_panel(
        axes,
        times,
        error_deg,
        [np.zeros_like(times) for _ in range(4)],
        tags,
        "跟踪误差（°）",
        "A 腿四关节跟踪误差（实际 − 目标），点线为各自保护阈值",
        "实际",
        "理想零",
        tolerances=tolerances,
    )
    mark_segments(axes, motions, quiets)
    pl.save_figure(fig, outdir / "leg_tracking_error.png", dpi)


def plot_claw_position(times, series, windows, outdir, dpi, xlim):
    fig, axes = plt.subplots(figsize=(14, 5.6))
    for name, color, y in zip(FINGER_NAMES, FINGER_COLORS, series):
        axes.plot(times, y, "-", color=color, linewidth=1.5, label=f"手爪 {name}")
    axes.axhline(0.0, color="#888888", linestyle=":", linewidth=0.9)
    axes.text(
        xlim[0] + 0.4,
        0.6,
        "0° = 标零点（全闭位）",
        fontsize=8,
        color="#666666",
        va="bottom",
    )
    mark_claw_windows(axes, windows)
    axes.set_xlim(*xlim)
    axes.set_xlabel("时间（s，腿臂时钟）", fontsize=11)
    axes.set_ylabel("手指角度（°）", fontsize=11)
    axes.set_title("三指手爪角度（灰底 = 有采样窗口；空白 = 固件/驱动未写日志，非丢帧）",
                   fontsize=13, fontweight="bold")
    axes.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    axes.legend(loc="upper right", fontsize=9, ncol=3, framealpha=0.9)
    pl.save_figure(fig, outdir / "claw_position.png", dpi)


def plot_claw_duty_hall(times, duty, hall, windows, outdir, dpi, xlim):
    fig, (ax_duty, ax_hall) = plt.subplots(
        2, 1, figsize=(14, 7.2), sharex=True, gridspec_kw={"height_ratios": [3, 2]}
    )
    for name, color, y in zip(FINGER_NAMES, FINGER_COLORS, duty):
        ax_duty.plot(times, y, "-", color=color, linewidth=1.4, label=f"{name} duty")
    mark_claw_windows(ax_duty, windows, label_once=True)
    ax_duty.set_ylabel("占空比（‰）", fontsize=11)
    ax_duty.set_title("手爪诊断帧：驱动占空比与霍尔码（fault_mask 出现堵转位时占空比会归零）",
                      fontsize=13, fontweight="bold")
    ax_duty.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    ax_duty.legend(loc="upper right", fontsize=9, ncol=3, framealpha=0.9)

    for name, color, y in zip(FINGER_NAMES, FINGER_COLORS, hall):
        ax_hall.step(times, y, "-", where="post", color=color, linewidth=1.2, label=f"{name} hall")
    mark_claw_windows(ax_hall, windows)
    ax_hall.set_xlim(*xlim)
    ax_hall.set_xlabel("时间（s，腿臂时钟）", fontsize=11)
    ax_hall.set_ylabel("霍尔码", fontsize=11)
    ax_hall.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    ax_hall.legend(loc="upper right", fontsize=9, ncol=3, framealpha=0.9)
    pl.save_figure(fig, outdir / "claw_duty_hall.png", dpi)


def plot_claw_state(times, state, fault, sync, reached, windows, outdir, dpi, xlim):
    fig, (ax_state, ax_fault, ax_sync) = plt.subplots(
        3, 1, figsize=(14, 8.4), sharex=True, gridspec_kw={"height_ratios": [3, 2, 2]}
    )

    fault_ivs = bool_runs_gapped((fault > 0) | (state == 3), times)
    for a, b in fault_ivs:
        for ax in (ax_state, ax_fault, ax_sync):
            ax.axvspan(times[a], times[b], color="#d62728", alpha=0.15, zorder=0)

    ax_state.step(times, state, "-", where="post", color="#1f77b4", linewidth=1.6)
    ax_state.scatter(times, state, s=14, color="#1f77b4", zorder=3)
    ax_state.set_yticks(list(STATE_TEXT.keys()))
    ax_state.set_yticklabels([STATE_TEXT[k] for k in STATE_TEXT])
    ax_state.set_ylim(-0.4, 3.6)
    mark_claw_windows(ax_state, windows, label_once=True)
    ax_state.set_ylabel("固件状态", fontsize=11)
    ax_state.set_title("手爪状态帧：state / fault_mask / 同步偏差（红底 = 故障区间）",
                       fontsize=13, fontweight="bold")
    ax_state.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)

    ax_fault.step(times, fault, "-", where="post", color="#d62728", linewidth=1.6)
    ax_fault.set_ylabel("fault_mask", fontsize=11)
    ax_fault.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    for a, b in fault_ivs:
        mask = int(np.max(fault[a : b + 1]))
        ax_fault.text(
            times[a],
            mask + 0.15,
            f"0x{mask:02X}",
            fontsize=8,
            color="#a01010",
            va="bottom",
        )

    ax_sync.plot(times, sync, "-", color="#2ca02c", linewidth=1.4)
    ax_sync.set_ylabel("sync_deg（°）", fontsize=11)
    ax_sync.set_xlabel("时间（s，腿臂时钟）", fontsize=11)
    ax_sync.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)

    ax_reached = ax_state.twinx()
    ax_reached.step(times, reached, ":", where="post", color="#ff7f0e", linewidth=1.2, alpha=0.85)
    ax_reached.set_ylabel("target_reached", fontsize=9, color="#ff7f0e")
    ax_reached.set_ylim(-0.4, 1.6)
    ax_reached.tick_params(axis="y", labelsize=8, colors="#ff7f0e")

    for ax in (ax_fault, ax_sync):
        mark_claw_windows(ax, windows)

    # 统一 x 轴范围
    ax_fault.set_xlim(*xlim)
    pl.save_figure(fig, outdir / "claw_state.png", dpi)


def plot_overview(times, actual, expected, tags, claw_t, claw_pos, motions, quiets, windows,
                  outdir, dpi):
    fig, (ax_leg, ax_claw) = plt.subplots(
        2, 1, figsize=(14, 8.4), sharex=True, gridspec_kw={"height_ratios": [3, 2]}
    )

    for slot, (tag, color) in enumerate(zip(tags, pl.JOINT_COLORS)):
        ax_leg.plot(
            times,
            actual[slot] * pl.RAD2DEG,
            "-",
            color=color,
            linewidth=1.4,
            label=f"{tag}（{pl.SLOT_ROLE[slot]}）",
        )
        ax_leg.plot(
            times,
            expected[slot] * pl.RAD2DEG,
            "--",
            color=color,
            linewidth=1.2,
            alpha=0.85,
        )
    mark_segments(ax_leg, motions, quiets)
    ax_leg.set_ylabel("关节位置（°）", fontsize=11)
    ax_leg.set_title("腿 A + 手爪协同总览：上 = 四关节位置（实线实际 / 虚线目标），下 = 三指角度",
                     fontsize=13, fontweight="bold")
    ax_leg.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    ax_leg.legend(loc="upper left", fontsize=8, ncol=2, framealpha=0.9)

    for name, color, y in zip(FINGER_NAMES, FINGER_COLORS, claw_pos):
        ax_claw.plot(claw_t, y, "-", color=color, linewidth=1.5, label=f"手爪 {name}")
    mark_claw_windows(ax_claw, windows)
    ax_claw.set_ylabel("手指角度（°）", fontsize=11)
    ax_claw.set_xlabel("时间（s，腿臂时钟）", fontsize=11)
    ax_claw.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    ax_claw.legend(loc="upper left", fontsize=9, ncol=3, framealpha=0.9)

    pl.save_figure(fig, outdir / "overview.png", dpi)


# =============================================================================
#  主流程
# =============================================================================
def resolve_path(explicit: str | None, defaults: Sequence[Path], what: str) -> Path:
    if explicit:
        path = Path(explicit).expanduser()
        if not path.is_file():
            raise SystemExit(f"指定的{what}不存在：{path}")
        return path
    for candidate in defaults:
        if candidate.is_file():
            return candidate
    raise SystemExit(f"找不到{what}，请用命令行指定：{[str(p) for p in defaults]}")


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description="腿 A 四关节 + 三指手爪协同测试日志绘图",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--leg-log", default=None, help="腿臂日志 CSV；缺省自动搜索")
    parser.add_argument("--claw-log", default=None, help="手爪日志 CSV；缺省自动搜索")
    parser.add_argument("--params", default=str(DEFAULT_PARAMS), help="关节参数 JSON")
    parser.add_argument("--outdir", default=str(DEFAULT_OUTDIR), help="图片输出目录")
    parser.add_argument("--dpi", type=int, default=160, help="输出分辨率")
    parser.add_argument(
        "--torque-side",
        choices=("motor", "joint"),
        default="motor",
        help="力矩图画电机端（日志原始值）还是折回关节端",
    )
    parser.add_argument(
        "--offset",
        default="auto",
        help="手爪→腿臂时间偏移（s）；auto = 自动估计，也可给具体数值",
    )
    options = parser.parse_args(argv)

    plt.rcParams["font.sans-serif"] = [pl.pick_chinese_font(), "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    leg_path = resolve_path(options.leg_log, LEG_LOG_FALLBACKS, "腿臂日志")
    claw_path = resolve_path(options.claw_log, CLAW_LOG_FALLBACKS, "手爪日志")
    params_path = Path(options.params).expanduser()
    if not params_path.is_file():
        raise SystemExit(f"参数文件不存在：{params_path}")
    outdir = Path(options.outdir).expanduser()
    outdir.mkdir(parents=True, exist_ok=True)

    print(f"腿臂日志：{leg_path}")
    print(f"手爪日志：{claw_path}")
    print(f"参数文件：{params_path}")
    print(f"输出目录：{outdir}")

    # ── 腿臂数据 ────────────────────────────────────────────────────────────
    leg_headers, leg_data = pl.load_csv_numeric(leg_path, "腿臂日志")
    leg_t = leg_data[:, pl.column(leg_headers, "time_s", leg_path)]

    joints = pl.load_leg_a_params(params_path)
    tags = [f"A{joint['motor_id']}" for joint in joints]

    actual_pos = [
        leg_data[:, pl.column(leg_headers, f"{t}_actual_joint_pos_rad", leg_path)] for t in tags
    ]
    target_pos = [
        leg_data[:, pl.column(leg_headers, f"{t}_target_joint_pos_rad", leg_path)] for t in tags
    ]
    actual_vel = [
        leg_data[:, pl.column(leg_headers, f"{t}_actual_joint_vel_rad_s", leg_path)] for t in tags
    ]
    actual_torque = [
        leg_data[:, pl.column(leg_headers, f"{t}_safe_motor_torque_nm", leg_path)] for t in tags
    ]

    targets_matrix = np.column_stack(target_pos)
    motions, plateaus = split_motion_plateau(leg_t, targets_matrix)

    print(f"\n腿臂日志：{leg_t.size} 行，{leg_t[0]:.3f} → {leg_t[-1]:.3f} s")
    print("运动段（由 target 变化自动识别）：")
    for idx, (t0, t1) in enumerate(motions):
        label = MOTION_LABELS[idx] if idx < len(MOTION_LABELS) else f"运动段 {idx + 1}"
        print(f"  {t0:7.3f} → {t1:7.3f} s（{t1 - t0:5.2f} s）  {label}")
    print("静态平台段（target 四关节全不变）：")
    for t0, t1 in plateaus:
        print(f"  {t0:7.3f} → {t1:7.3f} s（{t1 - t0:5.2f} s）")

    # 手爪动作段 = 相邻运动段之间、且中间夹着一段「长」空档
    gaps = [
        (motions[i][1], motions[i + 1][0])
        for i in range(len(motions) - 1)
        if motions[i + 1][0] - motions[i][1] > 2.0
    ]
    if len(gaps) > 2:
        gaps = [max(gaps, key=lambda g: g[1] - g[0])] + []
    quiets = gaps

    # ── 手爪数据 ────────────────────────────────────────────────────────────
    claw_headers, frames = load_claw_frames(claw_path)
    claw_all_t = np.concatenate([frames[k]["t_s"] for k in ("position", "diagnostic", "status")])
    claw_all_t.sort()
    claw_windows_raw = split_claw_windows(claw_all_t)

    if options.offset == "auto":
        delta, matches = estimate_offset(leg_t, plateaus, claw_windows_raw)
        report_offset(delta, matches, claw_windows_raw, plateaus)
    else:
        delta = float(options.offset)
        print(f"\n时间轴对齐：手动指定 offset = {delta:+.4f} s")

    claw_windows = [(t0 + delta, t1 + delta) for t0, t1 in claw_windows_raw]
    report_claw(frames, delta, claw_windows_raw)

    # ── 腿臂速度/力矩的「预期」 ─────────────────────────────────────────────
    target_vel = [pl.analytic_velocity(leg_t, q) for q in target_pos]

    control_hz = max(float(j.get("control_hz", 200.0)) for j in joints)
    grid_step = 1.0 / control_hz
    grid_t = np.arange(leg_t[0], leg_t[-1] + grid_step * 0.5, grid_step)

    torque_expected_motor = []
    for slot in range(4):
        q_grid = np.interp(grid_t, leg_t, target_pos[slot])
        v_grid = np.interp(grid_t, leg_t, target_vel[slot])
        qa_grid = np.interp(grid_t, leg_t, actual_pos[slot])
        va_grid = np.interp(grid_t, leg_t, actual_vel[slot])
        torque_expected_motor.append(
            pl.reconstruct_torque(joints[slot], grid_t, q_grid, v_grid, qa_grid, va_grid)
        )
    pick = np.clip(np.searchsorted(grid_t, leg_t, side="right") - 1, 0, grid_t.size - 1)
    torque_expected = [arr[pick] for arr in torque_expected_motor]
    torque_actual = actual_torque
    torque_ylabel = "力矩（电机端，Nm）"
    torque_note = "日志原始下发力矩"
    if options.torque_side == "joint":
        ratios = [float(j["motor_output_per_joint"]) for j in joints]
        torque_actual = [actual_torque[s] * ratios[s] for s in range(4)]
        torque_expected = [
            torque_expected[s] * ratios[s] / float(joints[s].get("safety_scale", 1.0))
            for s in range(4)
        ]
        torque_ylabel = "力矩（关节端，Nm）"
        torque_note = "电机端 × 减速比"

    # ── 跟踪误差 ────────────────────────────────────────────────────────────
    error_deg = [(actual_pos[s] - target_pos[s]) * pl.RAD2DEG for s in range(4)]
    tolerances = [float(j.get("max_tracking_error_deg", 10.0)) for j in joints]
    print(f"\n跟踪误差统计（实际 − 目标，单位 °）：")
    print(f"  {'关节':<10}{'最大':>10}{'RMS':>10}{'末值':>10}{'限值':>10}")
    for slot, tag in enumerate(tags):
        err = error_deg[slot]
        print(
            f"  {tag:<10}{err.max():>10.4f}{np.sqrt(np.mean(err ** 2)):>10.4f}"
            f"{err[-1]:>10.4f}{tolerances[slot]:>10.1f}"
        )

    # ── 出图 ────────────────────────────────────────────────────────────────
    print()
    xlim = (float(leg_t[0]), float(leg_t[-1]))

    plot_leg_position(leg_t, actual_pos, target_pos, tags, joints, motions, quiets,
                      outdir, options.dpi)
    plot_leg_velocity(leg_t, actual_vel, target_vel, tags, motions, quiets, outdir, options.dpi)
    plot_leg_torque(leg_t, torque_actual, torque_expected, tags, torque_ylabel, torque_note,
                    motions, quiets, outdir, options.dpi)
    plot_leg_tracking(leg_t, error_deg, tags, tolerances, motions, quiets, outdir, options.dpi)

    pos = frames["position"]
    claw_t = pos["t_s"] + delta
    claw_series = [pos[f"m{i}_deg"] for i in (1, 2, 3)]
    claw_t_plot, claw_series_plot = nan_break(claw_t, claw_series)
    plot_claw_position(claw_t_plot, claw_series_plot, claw_windows, outdir, options.dpi, xlim)

    diag = frames["diagnostic"]
    diag_t = diag["t_s"] + delta
    duty_series = [diag[f"m{i}_duty"] for i in (1, 2, 3)]
    hall_series = [diag[f"m{i}_hall"] for i in (1, 2, 3)]
    duty_t, duty_plot = nan_break(diag_t, duty_series)
    hall_t, hall_plot = nan_break(diag_t, hall_series)
    # duty 与 hall 共用一条时间轴（同一批 diagnostic 帧，索引天然一致）
    plot_claw_duty_hall(duty_t, duty_plot, hall_plot, claw_windows, outdir, options.dpi, xlim)
    del hall_t  # 与 duty_t 相同，仅作显式说明

    stat = frames["status"]
    stat_t = stat["t_s"] + delta
    plot_claw_state(stat_t, stat["state"], stat["fault_mask"], stat["sync_deg"],
                    stat["reached"], claw_windows, outdir, options.dpi, xlim)

    plot_overview(leg_t, actual_pos, target_pos, tags, claw_t_plot, claw_series_plot,
                  motions, quiets, claw_windows, outdir, options.dpi)

    print(f"\n全部完成，图片目录：{outdir}")
    return 0


if __name__ == "__main__":
    import sys

    sys.exit(main(sys.argv[1:]))