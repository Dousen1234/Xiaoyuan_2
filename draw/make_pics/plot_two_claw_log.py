#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""双腿 + 双手爪 xlsx 轨迹日志绘图（legs_two_claw_readxlsx 产物）。

与 plot_legs_claw_log.py 的区别：
    * A / B 两条腿都画（原脚本 tags 写死 A 腿）
    * 位置图三条线：目标 / 关节端实测 / 电机端实测折算，而不是两条
    * 手爪日志为空（轨迹里 HA/HB 恒 0、没有手爪事件）时不再 SystemExit，
      只提示一句然后跳过手爪图

数据源：
    legs_two_claw_leg.csv       腿臂 8 关节合并表，41 列 = time_s + 8×5
    legs_two_claw_claw_a.csv    爪 A，16 列混合帧（可选）
    legs_two_claw_claw_b.csv    爪 B，同上（可选）

电机端折算公式（实测验证：Y 关节残差 0.000°，P 关节只剩编码器零点/回差）：
    关节端 ≈ joint_to_motor_sign × motor_position_rad / motor_output_per_joint

用法：
    python3 draw/make_pics/plot_two_claw_log.py
    python3 draw/make_pics/plot_two_claw_log.py --leg-log legs_two_claw_leg.csv
    python3 draw/make_pics/plot_two_claw_log.py --segments 4,10,6 --outdir /tmp/pics
"""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path
from typing import Sequence

import numpy as np
import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt

# 复用同目录既有工具函数（两个脚本的 main() 都受 __name__ 保护，导入无副作用）
import plot_legs_log as pl
import plot_legs_claw_log as plc

SCRIPT_DIR = Path(__file__).resolve().parent      # draw/make_pics
DRAW_DIR = SCRIPT_DIR.parent                       # draw
REPO_ROOT = DRAW_DIR.parent                        # 仓库根

DEFAULT_PARAMS = REPO_ROOT / "params" / "joint" / "legs_joint_params.json"
DEFAULT_OUTDIR = DRAW_DIR / "pics"

# 关节日志按腿分开（每条腿一个 DataLogger）。
# 旧版把 8 个关节拼成一张 legs_two_claw_leg.csv，这里仍作为最后兜底接受，
# 但优先按腿读各自的 *_leg_a.csv / *_leg_b.csv。
LEG_LOG_FALLBACKS = {
    "A": [
        REPO_ROOT / "legs_two_claw_leg_a.csv",
        REPO_ROOT / "build" / "bin" / "legs_two_claw_leg_a.csv",
        REPO_ROOT / "legs_two_claw_leg.csv",
        REPO_ROOT / "build" / "bin" / "legs_two_claw_leg.csv",
    ],
    "B": [
        REPO_ROOT / "legs_two_claw_leg_b.csv",
        REPO_ROOT / "build" / "bin" / "legs_two_claw_leg_b.csv",
        REPO_ROOT / "legs_two_claw_leg.csv",
        REPO_ROOT / "build" / "bin" / "legs_two_claw_leg.csv",
    ],
}
CLAW_LOG_FALLBACKS = {
    "A": [
        REPO_ROOT / "legs_two_claw_claw_a.csv",
        REPO_ROOT / "build" / "bin" / "legs_two_claw_claw_a.csv",
    ],
    "B": [
        REPO_ROOT / "legs_two_claw_claw_b.csv",
        REPO_ROOT / "build" / "bin" / "legs_two_claw_claw_b.csv",
    ],
}

LEGS = ("A", "B")

# legs_two_claw_readxlsx 的关节角色：每条腿都是 Y / P / P / Y
SLOT_ROLE = ("Y1", "P1", "P2", "Y2")
JOINT_COLORS = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd")

# 轨迹段默认时长（trajectory/trajec_test1_1130.xlsx：4 + 10 + 6 = 20 s）
DEFAULT_SEGMENTS = (4.0, 10.0, 6.0)
SEGMENT_LABELS = (
    "段1 · A2/B2 0→−30°，A3/B3 0→+30°",
    "段2 · A2/B2 −30→+90°，A3/B3 +30→−90°",
    "段3 · A2/B2 +90→0°，A3/B3 −90→0°",
)

LINE_TARGET = dict(linestyle="--", linewidth=1.3, alpha=0.95)
LINE_JOINT = dict(linestyle="-", linewidth=1.5)
LINE_MOTOR = dict(linestyle=":", linewidth=1.6)


# =============================================================================
#  读取
# =============================================================================
def resolve_path(explicit: str | None, defaults: Sequence[Path], what: str) -> Path:
    if explicit:
        path = Path(explicit).expanduser()
        if not path.is_file():
            raise SystemExit(f"{what}不存在：{path}")
        return path
    for candidate in defaults:
        if candidate.is_file():
            return candidate
    searched = "\n  ".join(str(c) for c in defaults)
    raise SystemExit(f"找不到{what}，已尝试：\n  {searched}\n请用命令行参数指定。")


def load_leg_params(path: Path, leg: str) -> list[dict]:
    """取指定腿的四个关节参数，按 motor_id 1..4 排序。"""
    cfg = json.loads(pl.strip_json_comments(path.read_text(encoding="utf-8")))
    for item in cfg.get("legs", []):
        if str(item.get("name", "")).upper() != leg.upper():
            continue
        joints = sorted(item.get("joints", []), key=lambda j: int(j["motor_id"]))
        if len(joints) != 4:
            raise SystemExit(f"{path}：{leg} 腿关节数 {len(joints)}，期望 4")
        return joints
    raise SystemExit(f'{path}：找不到 name == "{leg}" 的腿')


def read_claw_csv(path: Path) -> int:
    """返回手爪 CSV 的数据行数（不含表头）。文件缺失或只有表头都返回 0。"""
    if not path.is_file():
        return 0
    rows = 0
    with path.open("r", encoding="utf-8-sig") as handle:
        for raw in handle:
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            if rows == 0:
                rows = -1          # 见到表头，之后才开始计数
                continue
            rows += 1
    return max(rows, 0)


# =============================================================================
#  周期与轨迹分段
# =============================================================================
def split_cycles(times: np.ndarray) -> list[tuple[int, int]]:
    """按时间戳回绕切分周期。--loop N 跑多圈时日志时间会重置，必须分开。"""
    wraps = [0] + [i for i in range(1, times.size) if times[i] < times[i - 1]] + [times.size]
    return [(wraps[i], wraps[i + 1]) for i in range(len(wraps) - 1)]


def detect_segments(times: np.ndarray, data: np.ndarray, headers: list[str],
                    motion_tags: Sequence[str]) -> list[float] | None:
    """在单周期内用 target 速度的静点找段边界。找不到恰好 2 个内点就返回 None。

    关节表按腿分开后，传进来的 motion_tags 可能跨腿（A2/A3 在 A 表、B2/B3 在 B 表）。
    这里跳过本表没有的 tag —— 两腿严格同拍同步，只用本表 tag 得到的段边界等效。
    """
    speed = np.zeros_like(times)
    used = 0
    for tag in motion_tags:
        key = f"{tag}_target_joint_pos_rad"
        if key not in headers:
            continue
        speed += np.abs(pl.analytic_velocity(times, data[:, pl.column(headers, key, Path("log"))]))
        used += 1
    if used == 0:
        return None
    if speed.max() <= 0.0:
        return None
    quiet = speed < speed.max() * 0.05

    groups: list[list[int]] = []
    current: list[int] = []
    for index in np.flatnonzero(quiet):
        if current and index - current[-1] > 3:
            groups.append(current)
            current = []
        current.append(int(index))
    if current:
        groups.append(current)

    span = float(times[-1] - times[0])
    middles: list[float] = []
    for group in groups:
        center = float(times[group].mean())
        if center - times[0] < span * 0.05 or times[-1] - center < span * 0.05:
            continue
        if middles and abs(center - middles[-1]) < span * 0.10:
            continue
        middles.append(center)
    if len(middles) != 2:
        return None
    return [float(times[0]), middles[0], middles[1], float(times[-1])]


def shade_segments(axes, edges: Sequence[float], annotate: bool) -> None:
    tones = ("#eef4fb", "#fdf2e6", "#eef7ee")
    for index in range(len(edges) - 1):
        axes.axvspan(edges[index], edges[index + 1], color=tones[index % len(tones)], zorder=0)
        axes.axvline(edges[index], color="#999999", linewidth=0.8, alpha=0.55, zorder=1)
        if not annotate:
            continue
        label = SEGMENT_LABELS[index] if index < len(SEGMENT_LABELS) else f"段{index + 1}"
        axes.text(edges[index] + (edges[index + 1] - edges[index]) * 0.5, 1.012, label,
                  transform=axes.get_xaxis_transform(), ha="center", va="bottom", fontsize=8.5)


# =============================================================================
#  绘图
# =============================================================================
def draw_three_line_panel(path: Path, times: np.ndarray, series: dict[str, tuple[dict, list[np.ndarray]]],
                          tags: Sequence[str], ylabel: str, title: str,
                          edges: Sequence[float] | None, dpi: int,
                          limits: Sequence[tuple[float, float] | None] | None = None,
                          hlines: Sequence[Sequence[float] | None] | None = None) -> None:
    """2×2 子图，每关节一张，同图叠加多条曲线（靠线型区分，共用关节配色）。"""
    fig, axes_grid = plt.subplots(2, 2, figsize=(15, 8.4), sharex=True)
    axes_list = axes_grid.ravel()

    for slot, color in enumerate(JOINT_COLORS):
        axes = axes_list[slot]
        for name, (style, dataset) in series.items():
            axes.plot(times, dataset[slot], color=color, label=name, **style)
        if limits is not None and limits[slot] is not None:
            low, high = limits[slot]
            axes.axhline(low, color=color, linewidth=0.7, linestyle=":", alpha=0.45)
            axes.axhline(high, color=color, linewidth=0.7, linestyle=":", alpha=0.45)
        if hlines is not None and hlines[slot] is not None:
            for bound in hlines[slot]:
                axes.axhline(bound, color=color, linewidth=0.7, linestyle=":", alpha=0.45)
        if edges is not None:
            shade_segments(axes, edges, annotate=True)
        axes.set_title(f"{tags[slot]}（{SLOT_ROLE[slot]}）", fontsize=11, fontweight="bold")
        axes.set_ylabel(ylabel, fontsize=10)
        axes.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
        axes.legend(loc="upper left", fontsize=7.5, framealpha=0.85)

    for axes in axes_list[2:]:
        axes.set_xlabel("时间 t（s）", fontsize=10)
    fig.suptitle(title, fontsize=13.5, fontweight="bold")
    pl.save_figure(fig, path, dpi)


def draw_overview(path: Path, times: np.ndarray, actual: list[np.ndarray],
                  target: list[np.ndarray], tags: Sequence[str],
                  edges: Sequence[float] | None, dpi: int) -> None:
    """8 关节同图：实际 vs 目标，一眼看双腿是否同步。"""
    fig, axes = plt.subplots(figsize=(14, 7.0))
    for slot, tag in enumerate(tags):
        color = JOINT_COLORS[slot % 4]
        leg = tag[0]
        axes.plot(times, target[slot], linestyle="--", linewidth=1.0, color=color, alpha=0.6,
                  label=f"{tag} 目标")
        axes.plot(times, actual[slot], linestyle="-", linewidth=1.5, color=color,
                  alpha=1.0 if leg == "A" else 0.75, label=f"{tag} 实际")
    if edges is not None:
        shade_segments(axes, edges, annotate=True)
    axes.set_title("双腿 8 关节位置总览：实际反馈 vs 目标轨迹", fontsize=13, fontweight="bold")
    axes.set_xlabel("时间 t（s）", fontsize=11)
    axes.set_ylabel("关节位置（°）", fontsize=11)
    axes.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    axes.legend(loc="upper left", fontsize=7, ncol=4, framealpha=0.85)
    pl.save_figure(fig, path, dpi)


def draw_error_panel(path: Path, times: np.ndarray, errors: list[np.ndarray], tags: Sequence[str],
                     tolerances: Sequence[float], title: str, edges: Sequence[float] | None,
                     dpi: int) -> None:
    """2×2 子图，每关节跟踪误差单独一张，带 ±阈值线。"""
    fig, axes_grid = plt.subplots(2, 2, figsize=(15, 8.4), sharex=True)
    axes_list = axes_grid.ravel()
    for slot, color in enumerate(JOINT_COLORS):
        axes = axes_list[slot]
        axes.plot(times, errors[slot], color=color, linewidth=1.4, label="跟踪误差")
        axes.axhline(0.0, color="#555555", linewidth=0.8, linestyle="-", alpha=0.6)
        for bound in (tolerances[slot], -tolerances[slot]):
            axes.axhline(bound, color="#d62728", linewidth=0.9, linestyle=":", alpha=0.75)
        axes.text(0.985, 0.94, f"阈值 ±{tolerances[slot]:.1f}°", transform=axes.transAxes,
                  ha="right", va="top", fontsize=8, color="#d62728")
        if edges is not None:
            shade_segments(axes, edges, annotate=True)
        axes.set_title(f"{tags[slot]}（{SLOT_ROLE[slot]}）", fontsize=11, fontweight="bold")
        axes.set_ylabel("跟踪误差（°）", fontsize=10)
        axes.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
        axes.legend(loc="lower left", fontsize=7.5, framealpha=0.85)
    for axes in axes_list[2:]:
        axes.set_xlabel("时间 t（s）", fontsize=10)
    fig.suptitle(title, fontsize=13.5, fontweight="bold")
    pl.save_figure(fig, path, dpi)


def draw_cycle_panel(path: Path, cycle_t: Sequence[np.ndarray],
                     values: Sequence[list[np.ndarray]], tags: Sequence[str], ylabel: str,
                     title: str, edges: Sequence[float] | None, dpi: int) -> None:
    """2×2 子图，每关节一张，把每个周期叠在同一相对时间轴上比较重复性。"""
    fig, axes_grid = plt.subplots(2, 2, figsize=(15, 8.4), sharex=True)
    axes_list = axes_grid.ravel()
    tones = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd", "#ff7f0e", "#8c564b")
    for slot in range(4):
        axes = axes_list[slot]
        base = None
        for index in range(len(cycle_t)):
            series = values[index][slot]
            if base is None:
                base = series
            axes.plot(cycle_t[index], series - base, linewidth=1.3, color=tones[index % len(tones)],
                      label=f"第{index + 1}圈（相对第1圈）")
        if edges is not None:
            shade_segments(axes, edges, annotate=True)
        axes.set_title(f"{tags[slot]}（{SLOT_ROLE[slot]}）", fontsize=11, fontweight="bold")
        axes.set_ylabel(ylabel, fontsize=10)
        axes.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
        axes.legend(loc="upper left", fontsize=7.5, framealpha=0.85)
    for axes in axes_list[2:]:
        axes.set_xlabel("周期相对时间（s）", fontsize=10)
    fig.suptitle(title, fontsize=13.5, fontweight="bold")
    pl.save_figure(fig, path, dpi)


# =============================================================================
#  主流程
# =============================================================================
def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description="双腿 + 双手爪 xlsx 轨迹日志绘图（legs_two_claw_readxlsx 产物）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--leg-log", default=None,
                        help="（兼容旧用法）两腿共用同一张关节日志 CSV；指定后 A/B 都读它")
    parser.add_argument("--leg-log-a", default=None, help="腿 A 关节日志 CSV；缺省自动搜索")
    parser.add_argument("--leg-log-b", default=None, help="腿 B 关节日志 CSV；缺省自动搜索")
    parser.add_argument("--claw-log-a", default=None, help="爪 A 日志 CSV；缺省自动搜索")
    parser.add_argument("--claw-log-b", default=None, help="爪 B 日志 CSV；缺省自动搜索")
    parser.add_argument("--params", default=str(DEFAULT_PARAMS), help="关节参数 JSON")
    parser.add_argument("--outdir", default=str(DEFAULT_OUTDIR), help="图片输出目录")
    parser.add_argument("--dpi", type=int, default=160, help="输出分辨率")
    parser.add_argument("--segments", default=None,
                        help="单周期内各段时长（逗号分隔，如 4,10,6）；缺省自动识别，失败回退 4,10,6")
    parser.add_argument("--torque-side", choices=("motor", "joint"), default="motor",
                        help="力矩图画电机端（日志原始值）还是折回关节端")
    options = parser.parse_args(argv)

    plt.rcParams["font.sans-serif"] = [pl.pick_chinese_font(), "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    params_path = Path(options.params).expanduser()
    if not params_path.is_file():
        raise SystemExit(f"参数文件不存在：{params_path}")
    outdir = Path(options.outdir).expanduser()
    outdir.mkdir(parents=True, exist_ok=True)

    # ── 每腿一张关节表（--leg-log 指定时两腿共用同一张）──────────────────
    leg_paths: dict[str, Path] = {}
    for leg in LEGS:
        explicit = options.leg_log or (options.leg_log_a if leg == "A" else options.leg_log_b)
        leg_paths[leg] = resolve_path(explicit, LEG_LOG_FALLBACKS[leg], f"腿 {leg} 关节日志")

    print("参数文件：" + str(params_path))
    print("输出目录：" + str(outdir))

    # ── 每腿的关节参数、列名与时间轴 ────────────────────────────────────────
    per_leg: dict[str, dict] = {}
    for leg in LEGS:
        log_path = leg_paths[leg]
        print(f"腿 {leg} 关节日志：{log_path}")
        headers, data = pl.load_csv_numeric(log_path, f"腿 {leg} 关节日志")
        times = data[:, pl.column(headers, "time_s", log_path)]

        joints = load_leg_params(params_path, leg)
        tags = [f"{leg}{int(j['motor_id'])}" for j in joints]
        missing = [t for t in tags if f"{t}_actual_motor_pos_rad" not in headers]
        if missing:
            raise SystemExit(
                f"{log_path} 缺列：{missing}。这份日志早于「电机端位置列」的改动，"
                "请用新版 legs_two_claw_readxlsx 重新跑一次。")
        pick = lambda suffix, tt: data[:, pl.column(headers, f"{tt}_{suffix}", log_path)]
        per_leg[leg] = {
            "path": log_path,
            "times": times,
            "headers": headers,
            "data": data,
            "joints": joints,
            "tags": tags,
            "target": [pick("target_joint_pos_rad", t) for t in tags],
            "joint": [pick("actual_joint_pos_rad", t) for t in tags],
            "motor": [pick("actual_motor_pos_rad", t) for t in tags],
            "vel": [pick("actual_joint_vel_rad_s", t) for t in tags],
            "torque": [pick("safe_motor_torque_nm", t) for t in tags],
        }

    # 时间轴以腿 A 为基准（两腿严格同拍，行数理论上相同）。
    # 实际行数若不同（某腿慢一拍落盘），按较短者截断，保证列对齐。
    raw_times = per_leg["A"]["times"]
    for leg in LEGS[1:]:
        other = per_leg[leg]["times"]
        if other.size != raw_times.size:
            common = min(other.size, raw_times.size)
            print(f"⚠ 腿 {leg} 日志 {other.size} 行、腿 A {raw_times.size} 行，"
                  f"按前 {common} 行对齐绘图。")
            raw_times = raw_times[:common]
            for info in per_leg.values():
                info["times"] = info["times"][:common]
                for key in ("target", "joint", "motor", "vel", "torque"):
                    info[key] = [arr[:common] for arr in info[key]]
            break

    cycles = split_cycles(raw_times)
    print(f"\n关节日志：{raw_times.size} 行，{len(cycles)} 个周期")
    for index, (start, stop) in enumerate(cycles):
        span = float(raw_times[stop - 1] - raw_times[start])
        print(f"  第{index + 1}圈：行 {start}–{stop - 1}，{raw_times[start]:.3f} → "
              f"{raw_times[stop - 1]:.3f} s（{span:.2f} s）")

    # ── 段边界：先按整段日志识别（单周期时有效），否则用默认时长 ────────────
    motion_tags = ("A2", "A3", "B2", "B3")
    edges = None
    if len(cycles) == 1:
        info_a = per_leg["A"]
        edges = detect_segments(info_a["times"], info_a["data"], info_a["headers"],
                                motion_tags)
        if edges is not None:
            print("\n轨迹分段（由 target 速度静点自动识别）：")
    if edges is None and len(cycles) == 1:
        segments = ([float(x) for x in options.segments.split(",") if x.strip()]
                    if options.segments else list(DEFAULT_SEGMENTS))
        start = float(raw_times[0])
        edges = [start]
        for duration in segments:
            edges.append(edges[-1] + duration)
        edges[-1] = float(raw_times[-1])
        print("\n轨迹分段（默认时长）：")
    if edges is not None:
        for index in range(len(edges) - 1):
            label = SEGMENT_LABELS[index] if index < len(SEGMENT_LABELS) else ""
            print(f"  {edges[index]:7.3f} → {edges[index + 1]:7.3f} s"
                  f"（{edges[index + 1] - edges[index]:5.2f} s）  {label}")
    else:
        print(f"\n多周期日志（{len(cycles)} 圈），位置图按整条时间轴绘制并标注周期回绕。")

    # 多周期时用周期边界做分段着色，并去掉末圈不完整的尾巴
    if edges is None:
        shade_edges = [float(raw_times[s]) for s, _ in cycles] + [float(raw_times[-1])]
    else:
        shade_edges = edges

    # ── 逐腿出图 ────────────────────────────────────────────────────────────
    for leg in LEGS:
        info = per_leg[leg]
        tags = info["tags"]
        joints = info["joints"]

        folded = []           # 电机端按 sign/ratio 折算回关节端刻度
        for slot, joint in enumerate(joints):
            sign = float(joint["joint_to_motor_sign"])
            ratio = float(joint["motor_output_per_joint"])
            folded.append(sign * info["motor"][slot] / ratio)

        print(f"\n=== 腿 {leg} ===")
        print("  电机端折算校核（关节端 − 折算电机端，单位 °）：")
        for slot, tag in enumerate(tags):
            diff = (info["joint"][slot] - folded[slot]) * pl.RAD2DEG
            note = "（Y 关节：同轴直连，应≈0）" if SLOT_ROLE[slot].startswith("Y") \
                else "（P 关节：含 MPT 编码器零点偏置）"
            print(f"    {tag:<4} 偏置 {diff.mean():+7.3f}  峰峰 {diff.max() - diff.min():7.3f}  {note}")

        limits = [(float(j["joint_position_min_deg"]), float(j["joint_position_max_deg"]))
                  for j in joints]

        draw_three_line_panel(
            outdir / f"two_claw_leg_{leg}_position.png", raw_times,
            {
                "目标轨迹": (LINE_TARGET, [v * pl.RAD2DEG for v in info["target"]]),
                "关节端实测": (LINE_JOINT, [v * pl.RAD2DEG for v in info["joint"]]),
                "电机端折算": (LINE_MOTOR, [v * pl.RAD2DEG for v in folded]),
            },
            tags, "关节位置（°）",
            f"腿 {leg} 四关节位置：目标 / 关节端实测 / 电机端实测折算",
            shade_edges, options.dpi, limits=limits)

        target_vel = [pl.analytic_velocity(raw_times, q) for q in info["target"]]
        draw_three_line_panel(
            outdir / f"two_claw_leg_{leg}_velocity.png", raw_times,
            {
                "目标速度": (LINE_TARGET, [v * pl.RAD2DEG for v in target_vel]),
                "关节端实测": (LINE_JOINT, [v * pl.RAD2DEG for v in info["vel"]]),
            },
            tags, "关节速度（°/s）",
            f"腿 {leg} 四关节速度：实测 vs 目标解析速度",
            shade_edges, options.dpi)

        control_hz = max(float(j.get("control_hz", 200.0)) for j in joints)
        grid_step = 1.0 / control_hz
        grid_t = np.arange(raw_times[0], raw_times[-1] + grid_step * 0.5, grid_step)
        recon = []
        for slot, joint in enumerate(joints):
            recon.append(pl.reconstruct_torque(
                joint, grid_t,
                np.interp(grid_t, raw_times, info["target"][slot]),
                np.interp(grid_t, raw_times, target_vel[slot]),
                np.interp(grid_t, raw_times, info["joint"][slot]),
                np.interp(grid_t, raw_times, info["vel"][slot])))
        pick = np.clip(np.searchsorted(grid_t, raw_times, side="right") - 1, 0, grid_t.size - 1)
        torque_recon = [arr[pick] for arr in recon]
        torque_actual = info["torque"]
        torque_ylabel = "力矩（电机端，Nm）"
        torque_note = "日志原始下发力矩"
        if options.torque_side == "joint":
            torque_actual = [torque_actual[s] * float(joints[s]["motor_output_per_joint"])
                             for s in range(4)]
            torque_recon = [torque_recon[s] * float(joints[s]["motor_output_per_joint"])
                            / max(float(joints[s].get("safety_scale", 1.0)), 1e-9)
                            for s in range(4)]
            torque_ylabel = "力矩（关节端，Nm）"
            torque_note = "电机端 × 减速比"

        print("  力矩重建一致性（|日志 − 重建|）：")
        for slot, tag in enumerate(tags):
            diff = np.abs(torque_actual[slot] - torque_recon[slot])
            print(f"    {tag:<4} max {diff.max():7.4f}  mean {diff.mean():7.4f} Nm")

        draw_three_line_panel(
            outdir / f"two_claw_leg_{leg}_torque.png", raw_times,
            {"理论指令": (LINE_TARGET, torque_recon),
             "实际下发": (LINE_JOINT, torque_actual)},
            tags, torque_ylabel,
            f"腿 {leg} 四关节力矩：实际下发 vs 理论指令（{torque_note}）",
            shade_edges, options.dpi)

        error_deg = [(info["joint"][s] - info["target"][s]) * pl.RAD2DEG for s in range(4)]
        tolerances = [float(j.get("max_tracking_error_deg", 10.0)) for j in joints]
        print("  跟踪误差（实际 − 目标，单位 °）：")
        print(f"    {'关节':<6}{'最大':>10}{'最小':>10}{'RMS':>10}{'末值':>10}{'限值':>10}")
        for slot, tag in enumerate(tags):
            err = error_deg[slot]
            print(f"    {tag:<6}{err.max():>10.4f}{err.min():>10.4f}"
                  f"{np.sqrt(np.mean(err ** 2)):>10.4f}{err[-1]:>10.4f}{tolerances[slot]:>10.1f}")

        draw_error_panel(
            outdir / f"two_claw_leg_{leg}_tracking_error.png", raw_times, error_deg, tags,
            tolerances,
            f"腿 {leg} 四关节跟踪误差（实际 − 目标），红线为保护阈值",
            shade_edges, options.dpi)

    # ── 双腿总览 ────────────────────────────────────────────────────────────
    all_tags = per_leg["A"]["tags"] + per_leg["B"]["tags"]
    all_actual = [v * pl.RAD2DEG for v in per_leg["A"]["joint"] + per_leg["B"]["joint"]]
    all_target = [v * pl.RAD2DEG for v in per_leg["A"]["target"] + per_leg["B"]["target"]]
    draw_overview(outdir / "two_claw_overview.png", raw_times, all_actual, all_target,
                  all_tags, shade_edges, options.dpi)

    # ── 周期重复性（多圈才有意义）───────────────────────────────────────────
    if len(cycles) > 1:
        cycle_t, cycle_actual, cycle_target = [], [], []
        for start, stop in cycles:
            t = raw_times[start:stop] - raw_times[start]
            cycle_t.append(t)
            cycle_actual.append([v[start:stop] for v in all_actual])
            cycle_target.append([v[start:stop] for v in all_target])
        common = min(arr.size for arr in cycle_t)
        cycle_t = [arr[:common] for arr in cycle_t]
        cycle_actual = [[v[:common] for v in frame] for frame in cycle_actual]
        cycle_target = [[v[:common] for v in frame] for frame in cycle_target]
        # 段边界换到「周期相对时间」轴上，只保留落在单圈内的
        cycle_edges = [float(e) - float(raw_times[0]) for e in shade_edges]
        cycle_edges = [e for e in cycle_edges if 0.0 <= e <= float(cycle_t[0][-1])]
        cycle_edges = cycle_edges if len(cycle_edges) >= 2 else None
        draw_cycle_panel(outdir / "two_claw_cycle_repeat_actual.png", cycle_t,
                         cycle_actual, all_tags, "位置偏差（°，相对第1圈）",
                         "多圈重复性：各圈关节端实测相对第1圈的偏差",
                         cycle_edges, options.dpi)
        draw_cycle_panel(outdir / "two_claw_cycle_repeat_target.png", cycle_t,
                         cycle_target, all_tags, "位置偏差（°，相对第1圈）",
                         "多圈一致性：各圈目标轨迹相对第1圈的偏差（应≈0）",
                         cycle_edges, options.dpi)
        print("\n多圈重复性偏差（相对第1圈，单位 °）：")
        for slot, tag in enumerate(all_tags):
            base = cycle_actual[0][slot]
            worst = max(np.abs(cycle_actual[i][slot] - base).max()
                        for i in range(1, len(cycles)))
            print(f"  {tag:<4} 最坏 {worst:6.3f}")

    # ── 手爪（有数据才画）──────────────────────────────────────────────────
    for leg in LEGS:
        claw_path = resolve_path(options.claw_log_a if leg == "A" else options.claw_log_b,
                                 CLAW_LOG_FALLBACKS[leg], f"爪 {leg} 日志")
        rows = read_claw_csv(claw_path)
        if rows == 0:
            print(f"\n爪 {leg}：{claw_path.name} 只有表头 → 本次轨迹 HA/HB 恒 0，"
                  "没有手爪动作事件，跳过手爪图（正常现象）。")
            continue
        print(f"\n爪 {leg}：{claw_path}（{rows} 行数据）")
        frames = plc.load_claw_frames(claw_path)
        pos = frames["position"]
        if pos["t_s"].size:
            series = [pos[f"m{i}_deg"] for i in (1, 2, 3)]
            t_plot, series_plot = plc.nan_break(pos["t_s"], series)
            plc.plot_claw_position(t_plot, series_plot, [], outdir, options.dpi,
                                   (float(pos["t_s"][0]), float(pos["t_s"][-1])))
        diag = frames["diagnostic"]
        if diag["t_s"].size:
            duty_t, duty_plot = plc.nan_break(diag["t_s"], [diag[f"m{i}_duty"] for i in (1, 2, 3)])
            _, hall_plot = plc.nan_break(diag["t_s"], [diag[f"m{i}_hall"] for i in (1, 2, 3)])
            plc.plot_claw_duty_hall(duty_t, duty_plot, hall_plot, [], outdir, options.dpi,
                                    (float(diag["t_s"][0]), float(diag["t_s"][-1])))
        stat = frames["status"]
        if stat["t_s"].size:
            plc.plot_claw_state(stat["t_s"], stat["state"], stat["fault_mask"], stat["sync_deg"],
                                stat["reached"], [], outdir, options.dpi,
                                (float(stat["t_s"][0]), float(stat["t_s"][-1])))

    print(f"\n全部完成，图片目录：{outdir}")
    return 0


if __name__ == "__main__":
    import sys

    sys.exit(main(sys.argv[1:]))
