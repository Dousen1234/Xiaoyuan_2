#!/usr/bin/env python3
"""把 legs_single_main 的 CSV 日志与预期轨迹对照绘图。

日志由 joint_logger.cpp 写出，每个关节 4 列：
    <J>_target_joint_pos_rad / <J>_actual_joint_pos_rad
    <J>_actual_joint_vel_rad_s / <J>_safe_motor_torque_nm
日志里没有「目标速度」「目标力矩」，本脚本用轨迹文件 + JSON 参数把它们重建出来：

  * 目标速度：轨迹由五次多项式在 50 Hz 采样生成，对其做中心差分得到解析导数
    （误差 O(h^2) ≈ 6e-6 rad/s，可忽略）。
  * 理论指令力矩：完全复现 joint_controller.cpp:812-829 的算式
        ff   = A·cos(q) + B·sin(q) + C + Fc·latch + b·v_target      (关节端)
        raw  = kp·e + kd·(v_target − v_actual) + ff                 (关节端)
        raw_motor  = joint_to_motor_sign · raw / motor_output_per_joint
        safe_motor = raw_motor · safety_scale
    latch 是摩擦前馈的符号锁存（joint_controller.cpp:73-84），在 200 Hz 网格上
    按控制器同样的优先级（速度优先、误差兜底）递推，初值 +1.0。

用法（任意 CWD 均可）：
    python3 plot_legs_log.py                        # 用默认路径
    python3 plot_legs_log.py --log /path/to.csv
    python3 plot_legs_log.py --torque-side joint
"""

from __future__ import annotations

import argparse
import json
import math
import re
import sys
from pathlib import Path

import numpy as np

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

SCRIPT_DIR = Path(__file__).resolve().parent      # draw/make_pics
DRAW_DIR = SCRIPT_DIR.parent                       # draw
REPO_ROOT = DRAW_DIR.parent                        # 仓库根

DEFAULT_TRAJECTORY = REPO_ROOT / "trajectory" / "trajec" / "leg" / "legs_test_trajectory.csv"
DEFAULT_PARAMS = REPO_ROOT / "params" / "joint" / "legs_joint_params.json"
DEFAULT_OUTDIR = DRAW_DIR / "pics"

# legs_single_main 的 --log 默认值是相对 CWD 的 legs_single_log.csv（不走 data_logger），
# 所以按「仓库根 → 当前目录 → build/bin」顺序找。
DEFAULT_LOG_CANDIDATES = [
    REPO_ROOT / "legs_single_log.csv",
    REPO_ROOT / "build" / "bin" / "legs_single_log.csv",
]

if Path.cwd() not in (REPO_ROOT, REPO_ROOT / "build" / "bin"):
    DEFAULT_LOG_CANDIDATES.append(Path.cwd() / "legs_single_log.csv")

# 腿内槽位 1..4 固定 Y1 / P1 / P2 / Y2（mit_protocol.cpp 的 mitLegJointConfig）。
SLOT_ROLE = ("Y1", "P1", "P2", "Y2")
JOINT_COLORS = ("#1f77b4", "#d62728", "#2ca02c", "#9467bd")

RAD2DEG = 180.0 / math.pi

CN_FONT_CANDIDATES = (
    "Noto Sans CJK SC",
    "Noto Sans CJK JP",
    "Source Han Sans SC",
    "WenQuanYi Zen Hei",
    "WenQuanYi Micro Hei",
    "AR PL UMing CN",
    "Microsoft YaHei",
    "SimHei",
    "DejaVu Sans",
)


# ── 载入 ────────────────────────────────────────────────────────────────────


def pick_chinese_font() -> str:
    """挑一个系统里真实存在的中文字体，避免每行标签都变成方框。"""
    available = {f.name for f in font_manager.fontManager.ttflist}
    for name in CN_FONT_CANDIDATES:
        if name in available:
            return name
    return "DejaVu Sans"


def strip_json_comments(text: str) -> str:
    """legs_joint_params.json 允许行注释与末尾多余逗号，标准 json 读不了。"""
    text = re.sub(r"^\s*//.*$", "", text, flags=re.M)
    text = re.sub(r"/\*.*?\*/", "", text, flags=re.S)
    return re.sub(r",(\s*[}\]])", r"\1", text)


def load_leg_a_params(path: Path) -> list[dict]:
    """取 A 腿四个关节参数，按槽位 1..4 排序。"""
    cfg = json.loads(strip_json_comments(path.read_text(encoding="utf-8")))
    for leg in cfg.get("legs", []):
        if str(leg.get("name", "")).upper() != "A":
            continue
        joints = sorted(leg.get("joints", []), key=lambda j: int(j["motor_id"]))
        if len(joints) != 4:
            raise SystemExit(f"{path}：A 腿关节数 {len(joints)}，期望 4")
        return joints
    raise SystemExit(f'{path}：找不到 name == "A" 的腿')


def load_csv_numeric(path: Path, label: str) -> tuple[list[str], np.ndarray]:
    """读带 `#` 注释表头行的数值 CSV，返回 (列名, 二维数组)。"""
    header: list[str] | None = None
    rows: list[list[float]] = []
    with path.open("r", encoding="utf-8-sig") as handle:
        for lineno, raw in enumerate(handle, 1):
            line = raw.strip()
            if not line or line.startswith("#"):
                continue
            cells = [c.strip() for c in line.split(",")]
            if header is None:
                header = cells
                continue
            try:
                rows.append([float(c) for c in cells])
            except ValueError as exc:
                raise SystemExit(f"{path}:{lineno} 不是数值行（{exc}）") from exc
    if header is None or not rows:
        raise SystemExit(f"{path}：{label}文件为空或只有注释")
    width = len(header)
    for index, row in enumerate(rows, 1):
        if len(row) != width:
            raise SystemExit(f"{path}：第 {index} 个数据行列数 {len(row)}，表头 {width}")
    return header, np.asarray(rows, dtype=float)


def column(headers: list[str], name: str, where: Path) -> int:
    try:
        return headers.index(name)
    except ValueError:
        raise SystemExit(
            f"{where}：缺少列 {name}\n  现有列：{', '.join(headers)}"
        ) from None


# ── 轨迹采样（复现 CsvTrajectorySource::sample）────────────────────────────


def trajectory_reference(
    traj_t: np.ndarray, traj_q: np.ndarray, query_t: np.ndarray
) -> tuple[np.ndarray, np.ndarray]:
    """返回 (位置, 控制器实际用的目标速度)。

    位置：区间线性插值。
    速度：所在区间的一次差分 (p1-p0)/dt —— 与 trajectory_source.cpp:212-215 一致，
          是零阶保持的阶梯值，也就是 200 Hz 控制环真正吃到的目标速度。
    超出首末点：位置保持端点、速度 0（trajectory_source.cpp:182-197）。
    """
    index = np.searchsorted(traj_t, query_t, side="right") - 1
    index = np.clip(index, 0, traj_t.size - 2)

    dt = traj_t[index + 1] - traj_t[index]
    ratio = (query_t - traj_t[index]) / dt
    pos = traj_q[index] + (traj_q[index + 1] - traj_q[index]) * ratio
    vel = np.diff(traj_q)[index] / dt

    before = query_t <= traj_t[0]
    after = query_t >= traj_t[-1]
    pos[before] = traj_q[0]
    vel[before] = 0.0
    pos[after] = traj_q[-1]
    vel[after] = 0.0
    return pos, vel


def analytic_velocity(traj_t: np.ndarray, traj_q: np.ndarray) -> np.ndarray:
    """对 50 Hz 轨迹做中心差分，恢复五次多项式的解析速度（误差 ~6e-6 rad/s）。"""
    return np.gradient(traj_q, traj_t)


# ── 理论指令力矩重建 ────────────────────────────────────────────────────────


def reconstruct_torque(
    params: dict,
    grid_t: np.ndarray,
    q_target: np.ndarray,
    v_target: np.ndarray,
    q_actual: np.ndarray,
    v_actual: np.ndarray,
) -> np.ndarray:
    """在给定网格上复现 joint_controller.cpp 的外环指令力矩（电机端）。"""
    kp = float(params["kp_joint"])
    kd = float(params["kd_joint"])
    sign = float(params["joint_to_motor_sign"])
    ratio = float(params["motor_output_per_joint"])
    scale = float(params.get("safety_scale", 1.0))

    ff_a = float(params.get("ff_A", 0.0))
    ff_b = float(params.get("ff_B", 0.0))
    ff_c = float(params.get("ff_C", 0.0))
    ff_fc = float(params.get("ff_Fc", 0.0))
    ff_viscous = float(params.get("ff_b", 0.0))
    ff_offset = float(params.get("feedforward_joint_nm", 0.0))
    deadband = float(params.get("ff_velocity_deadband", 0.005))
    realign = float(params.get("ff_latch_realign_deg", 0.5)) / RAD2DEG

    # latch 初值 +1.0（joint_controller.h:296），之后按控制器的优先级递推：
    # 速度超过死区就跟随速度符号；速度落进死区才由误差符号兜底。
    latch = np.empty_like(grid_t)
    state = 1.0
    for i in range(grid_t.size):
        v = v_target[i]
        err = q_target[i] - q_actual[i]
        if v >= deadband:
            state = 1.0
        elif v <= -deadband:
            state = -1.0
        elif abs(err) > realign:
            state = 1.0 if err > 0.0 else -1.0
        latch[i] = state

    ff = (
        ff_a * np.cos(q_target)
        + ff_b * np.sin(q_target)
        + ff_c
        + ff_fc * latch
        + ff_viscous * v_target
        + ff_offset
    )
    raw_joint = kp * (q_target - q_actual) + kd * (v_target - v_actual) + ff
    return sign * raw_joint / ratio * scale


# ── 绘图 ────────────────────────────────────────────────────────────────────


def draw_panel(
    axes,
    times: np.ndarray,
    actual: list[np.ndarray],
    expected: list[np.ndarray],
    names: list[str],
    ylabel: str,
    title: str,
    actual_label: str,
    expected_label: str,
    limits: list[tuple[float, float] | None] | None = None,
    tolerances: list[float] | None = None,
    degree_scale: bool = True,
) -> None:
    for slot, color in enumerate(JOINT_COLORS):
        label = f"{names[slot]}（{SLOT_ROLE[slot]}）"
        axes.plot(
            times,
            expected[slot],
            linestyle="--",
            linewidth=1.3,
            color=color,
            alpha=0.85,
            label=f"{label} {expected_label}",
        )
        axes.plot(
            times,
            actual[slot],
            linestyle="-",
            linewidth=1.4,
            color=color,
            label=f"{label} {actual_label}",
        )
        if limits and limits[slot] is not None:
            low, high = limits[slot]
            factor = RAD2DEG if degree_scale else 1.0
            axes.axhline(low * factor, color=color, linewidth=0.7, linestyle=":", alpha=0.45)
            axes.axhline(high * factor, color=color, linewidth=0.7, linestyle=":", alpha=0.45)
        if tolerances and tolerances[slot] is not None:
            for bound in (tolerances[slot], -tolerances[slot]):
                axes.axhline(bound, color=color, linewidth=0.7, linestyle=":", alpha=0.45)

    axes.set_title(title, fontsize=13, fontweight="bold")
    axes.set_xlabel("时间 t（s）", fontsize=11)
    axes.set_ylabel(ylabel, fontsize=11)
    axes.grid(True, linestyle="--", linewidth=0.5, alpha=0.4)
    axes.legend(loc="upper left", fontsize=8, ncol=2, framealpha=0.85)


def save_figure(fig, path: Path, dpi: int) -> None:
    fig.tight_layout()
    fig.savefig(path, dpi=dpi, bbox_inches="tight")
    plt.close(fig)
    print(f"  已保存 {path}")


# ── 主流程 ──────────────────────────────────────────────────────────────────


def resolve_log(explicit: str | None) -> Path:
    if explicit:
        path = Path(explicit).expanduser()
        if not path.is_file():
            raise SystemExit(f"日志文件不存在：{path}")
        return path
    for candidate in DEFAULT_LOG_CANDIDATES:
        if candidate.is_file():
            return candidate
    searched = "\n  ".join(str(c) for c in DEFAULT_LOG_CANDIDATES)
    raise SystemExit(f"找不到日志文件，已尝试：\n  {searched}\n请用 --log 指定。")


def main(argv: list[str]) -> int:
    parser = argparse.ArgumentParser(
        description="把 legs_single 日志与预期轨迹对照绘图（四关节同图）",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--log", default=None, help="日志 CSV；缺省自动搜索")
    parser.add_argument("--trajectory", default=str(DEFAULT_TRAJECTORY), help="轨迹 CSV")
    parser.add_argument("--params", default=str(DEFAULT_PARAMS), help="关节参数 JSON")
    parser.add_argument("--outdir", default=str(DEFAULT_OUTDIR), help="图片输出目录")
    parser.add_argument("--dpi", type=int, default=160, help="输出分辨率")
    parser.add_argument(
        "--torque-side",
        choices=("motor", "joint"),
        default="motor",
        help="力矩图画电机端（日志原始值）还是折回关节端",
    )
    options = parser.parse_args(argv)

    plt.rcParams["font.sans-serif"] = [pick_chinese_font(), "DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"] = False

    log_path = resolve_log(options.log)
    traj_path = Path(options.trajectory).expanduser()
    params_path = Path(options.params).expanduser()
    outdir = Path(options.outdir).expanduser()
    if not traj_path.is_file():
        raise SystemExit(f"轨迹文件不存在：{traj_path}")
    if not params_path.is_file():
        raise SystemExit(f"参数文件不存在：{params_path}")
    outdir.mkdir(parents=True, exist_ok=True)

    print(f"日志：{log_path}")
    print(f"轨迹：{traj_path}")
    print(f"参数：{params_path}")
    print(f"输出：{outdir}")

    log_headers, log_data = load_csv_numeric(log_path, "日志")
    log_t = log_data[:, column(log_headers, "time_s", log_path)]

    traj_headers, traj_data = load_csv_numeric(traj_path, "轨迹")
    traj_t = traj_data[:, column(traj_headers, "time_s", traj_path)]

    joints = load_leg_a_params(params_path)
    # 日志列前缀用 JointParams::name（A1..A4），不是 JSON 里的 log_name。
    tags = [f"A{joint['motor_id']}" for joint in joints]

    # 每关节：日志里的实际位置 / 实际速度 / 已下发力矩（电机端）
    log_pos = [log_data[:, column(log_headers, f"{t}_actual_joint_pos_rad", log_path)] for t in tags]
    log_vel = [
        log_data[:, column(log_headers, f"{t}_actual_joint_vel_rad_s", log_path)] for t in tags
    ]
    log_torque = [
        log_data[:, column(log_headers, f"{t}_safe_motor_torque_nm", log_path)] for t in tags
    ]

    # 轨迹列名是腿字母 + motor_id（A1..A4），不是 Y1/P1/P2/Y2
    traj_cols = [f"A{joint['motor_id']}" for joint in joints]
    traj_q = [traj_data[:, column(traj_headers, c, traj_path)] for c in traj_cols]
    traj_v = [analytic_velocity(traj_t, q) for q in traj_q]

    # 200 Hz 重建网格：控制器跑 200 Hz，力矩里的 latch 与微分项都依赖这个节拍。
    control_hz = max(float(j.get("control_hz", 200.0)) for j in joints)
    grid_step = 1.0 / control_hz
    grid_t = np.arange(log_t[0], log_t[-1] + grid_step * 0.5, grid_step)

    q_target = []
    v_target = []
    for slot in range(4):
        pos, vel = trajectory_reference(traj_t, traj_q[slot], grid_t)
        q_target.append(pos)
        v_target.append(vel)

    q_actual_grid = [np.interp(grid_t, log_t, log_pos[s]) for s in range(4)]
    v_actual_grid = [np.interp(grid_t, log_t, log_vel[s]) for s in range(4)]

    torque_expected_motor = [
        reconstruct_torque(
            joints[s], grid_t, q_target[s], v_target[s], q_actual_grid[s], v_actual_grid[s]
        )
        for s in range(4)
    ]

    # 网格量对齐到日志时间戳（取该时刻之前最近的一拍）
    pick = np.clip(np.searchsorted(grid_t, log_t, side="right") - 1, 0, grid_t.size - 1)
    target_pos_log = [q_target[s][pick] for s in range(4)]
    torque_expected_log = [torque_expected_motor[s][pick] for s in range(4)]
    # 目标速度用轨迹的解析导数（50 Hz 中心差分，误差 ~6e-6 rad/s），比零阶保持的阶梯值更适合看图
    target_vel_log = [np.interp(log_t, traj_t, traj_v[s]) for s in range(4)]

    torque_actual = log_torque
    torque_expected = torque_expected_log
    torque_ylabel = "力矩（电机端，Nm）"
    torque_note = "日志原始下发力矩"
    if options.torque_side == "joint":
        ratios = [float(j["motor_output_per_joint"]) for j in joints]
        torque_actual = [log_torque[s] * ratios[s] for s in range(4)]
        torque_expected = [
            torque_expected_log[s] * ratios[s] / float(joints[s].get("safety_scale", 1.0))
            for s in range(4)
        ]
        torque_ylabel = "力矩（关节端，Nm）"
        torque_note = "电机端 × 减速比"

    # ── 一致性自检：轨迹重建的目标位置 vs 日志记录的目标位置 ──────────────
    # 日志由 10 Hz 线程写，快照的是最近一拍 200 Hz 控制器的目标值，天生最多滞后
    # 一个控制周期。滞后本身不可怕，只要偏差不超过「峰值速度 × 一个控制周期」，
    # 就说明轨迹与日志确实是同一次运行、同一条轨迹。
    print("\n一致性检查（轨迹重建目标位置 vs 日志目标位置）：")
    print("  说明：日志 10 Hz 快照最近一拍 200 Hz 目标，允许 ≤ 1 个控制周期的滞后")
    for slot, tag in enumerate(tags):
        logged = log_data[:, column(log_headers, f"{tag}_target_joint_pos_rad", log_path)]
        diff = np.abs(logged - target_pos_log[slot]) * RAD2DEG
        lag_bound = float(np.max(np.abs(target_vel_log[slot])) * grid_step * RAD2DEG)
        ok = diff.max() <= lag_bound + 1e-6
        verdict = "一致" if ok else "超出一个控制周期的滞后，请核对是否同一次运行"
        print(
            f"  {tag:<12} 最大偏差 {diff.max():7.4f}°  "
            f"滞后上界 {lag_bound:7.4f}°  （{verdict}）"
        )

    # ── 跟踪误差统计 ───────────────────────────────────────────────────────
    error_deg = [(log_pos[s] - target_pos_log[s]) * RAD2DEG for s in range(4)]
    print("\n跟踪误差统计（实际 − 目标，单位 °）：")
    print(f"  {'关节':<12}{'最大':>10}{'RMS':>10}{'末值':>10}{'限值':>10}")
    for slot, tag in enumerate(tags):
        err = error_deg[slot]
        limit = float(joints[slot].get("max_tracking_error_deg", 10.0))
        print(
            f"  {tag:<12}{err.max():>10.4f}{np.sqrt(np.mean(err ** 2)):>10.4f}"
            f"{err[-1]:>10.4f}{limit:>10.1f}"
        )

    # ── 图 1：位置 ──────────────────────────────────────────────────────────
    limits = []
    for joint in joints:
        low = joint.get("joint_position_min_deg")
        high = joint.get("joint_position_max_deg")
        limits.append(
            (float(low) / RAD2DEG, float(high) / RAD2DEG)
            if low is not None and high is not None
            else None
        )

    fig, axes = plt.subplots(figsize=(13, 6.4))
    draw_panel(
        axes,
        log_t,
        [p * RAD2DEG for p in log_pos],
        [p * RAD2DEG for p in target_pos_log],
        tags,
        "关节位置（°）",
        "A 腿四关节位置：实际反馈 vs 目标轨迹",
        "实际",
        "目标",
        limits=limits,
    )
    save_figure(fig, outdir / "position.png", options.dpi)

    # ── 图 2：速度 ──────────────────────────────────────────────────────────
    fig, axes = plt.subplots(figsize=(13, 6.4))
    draw_panel(
        axes,
        log_t,
        [v * RAD2DEG for v in log_vel],
        [v * RAD2DEG for v in target_vel_log],
        tags,
        "关节速度（°/s）",
        "A 腿四关节速度：实际反馈 vs 目标速度（轨迹解析导数）",
        "实际",
        "目标",
    )
    save_figure(fig, outdir / "velocity.png", options.dpi)

    # ── 图 3：力矩 ──────────────────────────────────────────────────────────
    fig, axes = plt.subplots(figsize=(13, 6.4))
    draw_panel(
        axes,
        log_t,
        torque_actual,
        torque_expected,
        tags,
        torque_ylabel,
        f"A 腿四关节力矩：实际下发 vs 理论指令（{torque_note}）",
        "实际",
        "理论指令",
    )
    save_figure(fig, outdir / "torque.png", options.dpi)

    # ── 图 4：跟踪误差 ──────────────────────────────────────────────────────
    tolerances = [float(j.get("max_tracking_error_deg", 10.0)) for j in joints]
    fig, axes = plt.subplots(figsize=(13, 6.4))
    draw_panel(
        axes,
        log_t,
        error_deg,
        [np.zeros_like(log_t) for _ in range(4)],
        tags,
        "跟踪误差（°）",
        "A 腿四关节跟踪误差（实际 − 目标），点线为各自保护阈值",
        "实际",
        "理想零",
        tolerances=tolerances,
    )
    save_figure(fig, outdir / "tracking_error.png", options.dpi)

    print(f"\n完成：4 张图已写入 {outdir}")
    print("  position.png / velocity.png / torque.png / tracking_error.png")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))