"""
@file plot_motor_log.py
@brief 将 data_logger 下的 CSV 数据绘制成曲线图。

两种模式（用 --kind 选择，默认 auto）：

1) foot（默认，原单腿/xCAN 步态日志 motor_log*.csv）
   - 每个物理量（位置/速度/电流/错误）各生成一张图；
   - 不同 CAN ID 的电机用不同颜色区分；
   - 所有图的横轴均为时间（秒）。
   - 位置图：叠加各电机的目标位置曲线（与实测同色的虚线）做对照，目标轨迹支持两种步态模型：
       singleleg：6 阶段单腿步态（每阶段 10 s）；
       xcan     ：一步 3 阶段步态（零位保持 / ID2,3 0→+180° / ID2,3 +180°→0）；
   - 步态模型默认自动识别：文件名含 "_can"（如 motor_log_can0.csv）用 xcan，否则用 singleleg；
   - 电流图：额外绘制四个电机瞬时电流之和的曲线。

2) mit（原 compare_mit_data 功能，MIT 单电机测量日志）
   - 叠加比较多组 mit_motor_control 产生的测量日志（含 .meta.txt 自动读取标签）；
   - 输出 target vs actual 的位置 / 速度 / 力矩 / 电流四张对比图；
   - 支持 --trajectory 叠加参考轨迹、--labels 手工指定曲线名；
   - 日志识别按表头（time_s + target_pos_rad + actual_pos_rad）；
   - 不带输入文件时直接读固定路径：
       data_logger/measurements/mit_log.csv（真机）
       data_logger/simulation/sim_log.csv  （--simulate）
     并自动叠加 data_logger/trajectories/trajectory.csv；
   - 空日志（只有表头、0 数据行，常见于打开 CAN 失败等早期错误）自动跳过并告警，
     不影响其余组出图。

用法:
  python3 draw/make_pics/plot_motor_log.py [输入CSV] [-o 输出目录] [--kind {auto,foot,mit}]
                                 [--gait {auto,singleleg,xcan}]
                                 [--phase-sec 秒] [--num-steps N] [--total-sec 秒]
                                 [--trajectory TRAJ] [--labels A,B,C]

示例:
  # 单总线单腿步态日志（自动识别为 singleleg）
  python3 draw/make_pics/plot_motor_log.py
  # xCAN 多总线日志（自动识别为 xcan，默认 N=1）；运行时走了 3 步则指定 --num-steps 3
  python3 draw/make_pics/plot_motor_log.py data_logger/logs/motor/motor_log_can0.csv --num-steps 3
  # MIT 单电机测量日志对比（多组叠加，日志名固定、每次运行覆盖）
  python3 draw/make_pics/plot_motor_log.py --kind mit
  python3 draw/make_pics/plot_motor_log.py data_logger/measurements/mit_log.csv \
      data_logger/simulation/sim_log.csv --labels kp=300,kp=500

默认:
  foot 模式无输入文件时取 data_logger/logs/motor/motor_log.csv；
  MIT 模式无输入文件时取 data_logger/measurements/mit_log.csv 与 simulation/sim_log.csv。
  输出图片到 draw/pics/ 目录。

依赖: python3 + matplotlib
"""

import argparse
import csv
import math
import os
import sys

import matplotlib
matplotlib.use("Agg")  # 无界面后端
import matplotlib.pyplot as plt

# foot 模式每个物理量：名称、单位、在 vals（[pos, vel, cur, vol, err]）中的索引
FOOT_FIELDS = [
    ("position", "rad",   0),   # 位置
    ("velocity", "rad/s", 1),   # 速度
    ("current",  "mA",    2),   # 电流
    ("error",    "",      4),   # 错误状态位
]

# 不同电机 ID 的曲线颜色（循环使用）
COLORS = ["#1f77b4", "#ff7f0e", "#2ca02c", "#d62728", "#9467bd", "#8c564b"]

# —— 目标轨迹参数 ——
DEG_TO_RAD = math.pi / 180.0

# 模型 1：singleleg（复现自已删除的单腿步态 demo，用于对拍历史日志）
# 6 个阶段 × 10 s；每个阶段的关键帧序列（度，ID1/2/3/4）：单段阶段 2 个关键帧，往复阶段 4 个关键帧
SINGLELEG_PHASE_SEC = 10.0                      # 每个阶段时长 (s)，须与 cpp 中 kStepSec 一致
SINGLELEG_PHASES = [
    [(0.0, 0.0, 0.0, 0.0),                      # 阶段 0：回零保持
     (0.0, 0.0, 0.0, 0.0)],
    [(0.0,    0.0,   0.0,   0.0),               # 阶段 1：ID2 -180°，ID3 +360°
     (0.0, -180.0, 360.0,   0.0)],
    [(0.0, -180.0, 360.0, 0.0),                 # 阶段 2：ID1 往复 0→60→-60→0
     (60.0, -180.0, 360.0, 0.0),
     (-60.0, -180.0, 360.0, 0.0),
     (0.0, -180.0, 360.0, 0.0)],
    [(0.0, -180.0, 360.0, 0.0),                 # 阶段 3：ID2/3 反向回零
     (0.0,    0.0,   0.0, 0.0)],
    [(0.0, 0.0, 0.0,   0.0),                    # 阶段 4：ID4 往复 0→90→-90→0
     (0.0, 0.0, 0.0,  90.0),
     (0.0, 0.0, 0.0, -90.0),
     (0.0, 0.0, 0.0,   0.0)],
    [(0.0, 0.0, 0.0, 0.0),                      # 阶段 5：回零保持
     (0.0, 0.0, 0.0, 0.0)],
]

# 模型 2：xcan（复现自 tools/leg/taihu_singleleg_step_xCAN.cpp）
# 一步 = 3 个等长阶段：零位保持 / ID2,3 0→+180° / ID2,3 +180°→0；多步循环复用，重复 N 次
XCAN_PHASE_SEC = 1.0                            # 每个阶段时长 (s)，须与 cpp 中 kPhaseSec 一致
                                                # 注意：cpp 默认「到位即切换」模式下实际阶段时长
                                                # = max(kPhaseSec, 到位所需时间)，必要时用
                                                # --phase-sec 或 --total-sec 按实际运行覆盖
XCAN_STEP_PHASES = [
    [(0.0,   0.0,   0.0, 0.0),                  # 阶段 0：四电机零位保持不动
     (0.0,   0.0,   0.0, 0.0)],
    [(0.0,   0.0,   0.0, 0.0),                  # 阶段 1：ID1/4 不动，ID2/3 0°→+180°
     (0.0, 180.0, 180.0, 0.0)],
    [(0.0, 180.0, 180.0, 0.0),                  # 阶段 2：ID1/4 不动，ID2/3 +180°→0°
     (0.0,   0.0,   0.0, 0.0)],
]
XCAN_PHASES_PER_STEP = len(XCAN_STEP_PHASES)    # 每步阶段数（3）


def quintic_smoothstep(t):
    """五次多项式平滑：s(0)=0、s(1)=1，且一阶、二阶导数在两端为 0。"""
    return 6.0 * t ** 5 - 15.0 * t ** 4 + 10.0 * t ** 3


def interp_phases(phase_list, phase_sec, total_sec, t_rel):
    """通用关键帧插值：复现两个 cpp 的 computeTarget 逻辑，返回 4 元组目标角度（度）。

    phase_list: 阶段列表，每个阶段是关键帧列表（4 元组，度）；
    phase_sec : 每个阶段时长 (s)；total_sec: 总时长 (s)。
    """
    if t_rel < 0.0:
        return phase_list[0][0]
    if t_rel >= total_sec:
        return phase_list[-1][-1]
    phase = min(int(t_rel / phase_sec), len(phase_list) - 1)
    kf = phase_list[phase]
    n_seg = len(kf) - 1
    seg_sec = phase_sec / n_seg
    t_phase = min(t_rel - phase * phase_sec, phase_sec - 1e-9)
    seg = min(int(t_phase / seg_sec), n_seg - 1)
    frac = (t_phase - seg * seg_sec) / seg_sec
    s = quintic_smoothstep(frac)
    a, b = kf[seg], kf[seg + 1]
    return tuple(a[i] + (b[i] - a[i]) * s for i in range(4))


def resolve_gait(gait, phase_sec_arg, num_steps, total_sec_arg):
    """按步态模型构造目标轨迹函数，返回 (target_fn, phase_sec, total_sec)。

    target_fn: t_rel -> 4 元组目标角度（度）。
    phase_sec_arg / total_sec_arg 为 None 时使用模型默认值。
    """
    num_steps = max(1, num_steps)
    if gait == "singleleg":
        phase_sec = SINGLELEG_PHASE_SEC if phase_sec_arg is None else phase_sec_arg
        phase_list = SINGLELEG_PHASES
    else:  # xcan：一步的 3 个阶段重复 num_steps 次（首尾姿态重合，衔接连续）
        phase_sec = XCAN_PHASE_SEC if phase_sec_arg is None else phase_sec_arg
        phase_list = XCAN_STEP_PHASES * num_steps
    total_sec = phase_sec * len(phase_list)
    if total_sec_arg is not None:
        total_sec = total_sec_arg
    return (lambda t: interp_phases(phase_list, phase_sec, total_sec, t)), phase_sec, total_sec


# ═══════════════════════════════════════════════════════════════════════════
#  MIT 测量日志对比（原 compare_mit_data.cpp 功能）
# ═══════════════════════════════════════════════════════════════════════════

# 列名 -> (图标题, 纵轴标签, 倍率)
MIT_FIELDS = [
    ("position", "Position (rad)", 1.0),
    ("velocity", "Velocity (rad/s)", 1.0),
    ("torque", "Torque (Nm)", 1.0),
    ("current", "Current (A)", 1.0),
]


def read_meta_label(csv_path):
    """尝试读取同名 .meta.txt 里的 mode/kp/kd 作为曲线标签。"""
    meta = csv_path + ".meta.txt"
    if not os.path.isfile(meta):
        return None
    info = {}
    try:
        with open(meta, encoding="utf-8") as f:
            for line in f:
                if "=" in line:
                    k, v = line.rstrip("\n").split("=", 1)
                    info[k.strip()] = v.strip()
    except OSError:
        return None
    mode = info.get("mode", "")
    kp = info.get("kp", "")
    kd = info.get("kd", "")
    parts = [x for x in (
        mode,
        f"kp={kp}" if kp else "",
        f"kd={kd}" if kd else "",
    ) if x]
    return " ".join(parts) if parts else None


def load_mit_log(path):
    """读取 mit_motor_control 生成的测量 CSV，返回 dict 的列向量。"""
    with open(path, newline="", encoding="utf-8") as f:
        reader = csv.DictReader(f)
        if reader.fieldnames is None:
            raise ValueError(f"{path}: 空文件")
        rows = list(reader)
    if not rows:
        raise ValueError(f"{path}: 没有数据行")
    out = {}
    for key in reader.fieldnames:
        values = []
        for row in rows:
            cell = (row.get(key) or "").strip()
            if cell == "":
                values.append(float("nan"))
                continue
            try:
                values.append(float(cell))
            except ValueError:
                values.append(float("nan"))
        out[key] = values
    return out


def load_trajectory(path):
    """读取参考轨迹 CSV（time_s, target_pos_rad, ...）。"""
    data = load_mit_log(path)
    t = [v for v in data.get("time_s", [])]
    if not t:
        raise ValueError(f"{path}: 缺少 time_s 列")
    return data


def plot_mit(logs, labels, output_dir, trajectory=None):
    """叠加多组 MIT 测量日志，输出四张对比图。

    单组日志读取失败（空文件、只有表头、编码损坏）只跳过该组并打印警告，
    不影响其余组出图——失败的控制实验常留下 0 数据行的日志，
    不能让它把整批对比全部拖垮。
    """
    loaded = []
    for path, label in zip(logs, labels):
        try:
            data = load_mit_log(path)
        except (ValueError, OSError) as exc:
            print(f"[警告] 跳过 {os.path.basename(path)}: {exc}", file=sys.stderr)
            continue
        loaded.append((os.path.basename(path), label, data))

    if not loaded:
        print("[错误] 没有可绘制的 MIT 数据（全部日志为空或不可读）",
              file=sys.stderr)
        return 1
    print(f"[信息] 实际绘制 {len(loaded)} 组")

    os.makedirs(output_dir, exist_ok=True)

    for name, ylabel, _scale in MIT_FIELDS:
        fig, ax = plt.subplots(figsize=(11, 5))
        for k, (fname, label, data) in enumerate(loaded):
            color = COLORS[k % len(COLORS)]
            t = data.get("time_s", [])
            if name == "position":
                cmd_key, act_key = "command_pos_rad", "actual_pos_rad"
            elif name == "velocity":
                cmd_key, act_key = "command_vel_rad_s", "actual_vel_rad_s"
            elif name == "torque":
                cmd_key, act_key = "command_torque_nm", "actual_torque_nm"
            else:
                cmd_key, act_key = "target_current_a", "actual_current_a"
            if act_key in data:
                ax.plot(t, data[act_key], color=color, linewidth=1.2,
                        label=f"{label} actual")
            if cmd_key in data:
                ax.plot(t, data[cmd_key], color=color, linewidth=1.0,
                        linestyle="--", label=f"{label} cmd")
        if trajectory is not None:
            traj = load_mit_log(trajectory)
            key = {
                "position": "target_pos_rad",
                "velocity": "target_vel_rad_s",
                "torque": "target_torque_nm",
                "current": "target_current_a",
            }[name]
            if key in traj:
                ax.plot(traj["time_s"], traj[key], color="black",
                        linewidth=1.6, linestyle=":", label="trajectory")
        ax.set_xlabel("Time (s)")
        ax.set_ylabel(ylabel)
        ax.set_title(f"MIT {name.capitalize()} comparison")
        ax.grid(True, linestyle="--", alpha=0.5)
        ax.legend(fontsize=8)
        fig.tight_layout()
        out = os.path.join(output_dir, f"mit_{name}.png")
        fig.savefig(out, dpi=150)
        plt.close(fig)
        print(f"[信息] 已生成 {out}")
    return 0


def run_foot_mode(args, inputs):
    """原 motor_log.csv 绘图模式。"""
    src = inputs[0]
    if not os.path.isfile(src):
        print(f"[错误] 找不到文件 {src}", file=sys.stderr)
        return 1

    os.makedirs(args.output_dir, exist_ok=True)

    gait = args.gait
    if gait == "auto":
        gait = "xcan" if "_can" in os.path.basename(src) else "singleleg"
    compute_target, phase_sec, total_sec = resolve_gait(
        gait, args.phase_sec, args.num_steps, args.total_sec)
    print(f"[信息] 步态模型: {gait}，阶段时长 {phase_sec:g} s，总时长 {total_sec:g} s")

    series = {}
    with open(src, newline="") as f:
        reader = csv.reader(f)
        next(reader, None)
        for row in reader:
            if not row or row[0] == "":
                continue
            t = float(row[0])
            n = (len(row) - 1) // 6
            for i in range(n):
                base = 1 + i * 6
                mid = int(row[base])
                vals = [float(row[base + j]) for j in range(1, 6)]
                series.setdefault(mid, []).append((t, vals))

    motor_ids = sorted(series.keys())
    if not motor_ids:
        print("[错误] CSV 中没有解析到任何电机数据", file=sys.stderr)
        return 1
    print(f"[信息] 解析到电机 ID: {motor_ids}")

    ts = [p[0] for p in series[motor_ids[0]]]

    for name, unit, idx in FOOT_FIELDS:
        fig, ax = plt.subplots(figsize=(10, 5))

        if name == "position":
            for k, mid in enumerate(motor_ids):
                color = COLORS[k % len(COLORS)]
                ys = [p[1][idx] for p in series[mid]]
                ax.plot(ts, ys, color=color, label=f"ID {mid}", linewidth=1.2)
                ti = mid - 1
                tgt = [compute_target(t)[ti] * DEG_TO_RAD for t in ts]
                ax.plot(ts, tgt, color=color, linestyle="--",
                        linewidth=1.0, label=f"ID {mid} target")
        elif name == "current":
            for k, mid in enumerate(motor_ids):
                ys = [p[1][idx] for p in series[mid]]
                ax.plot(ts, ys, color=COLORS[k % len(COLORS)],
                        label=f"ID {mid}", linewidth=1.2)
            total = [sum(series[mid][i][1][idx] for mid in motor_ids)
                     for i in range(len(ts))]
            ax.plot(ts, total, color="black", linewidth=2.0, label="Total")
        else:
            for k, mid in enumerate(motor_ids):
                ys = [p[1][idx] for p in series[mid]]
                ax.plot(ts, ys, color=COLORS[k % len(COLORS)],
                        label=f"ID {mid}", linewidth=1.2)

        ax.set_xlabel("Time (s)")
        ylabel = f"{name.capitalize()} ({unit})" if unit else name.capitalize()
        ax.set_ylabel(ylabel)
        ax.set_title(f"{name.capitalize()} vs Time")
        ax.grid(True, linestyle="--", alpha=0.5)
        ax.legend()
        fig.tight_layout()

        out = os.path.join(args.output_dir, f"{name}.png")
        fig.savefig(out, dpi=150)
        plt.close(fig)
        print(f"[信息] 已生成 {out}")

    print("[信息] 绘图完成")
    return 0


MIT_LOG_COLUMNS = ("time_s", "target_pos_rad", "actual_pos_rad")


def is_mit_log(path):
    """按表头判定是否为 mit_motor_control 产出的测量日志。

    用表头而非文件名，--log-prefix 自定义前缀（如 sim_mit_hold_1.csv）也能识别；
    轨迹快照 *.trajectory.csv 与 encoder_log.csv 因缺少 actual_pos_rad 被自动排除。
    表头之后必须还有至少一行数据：控制实验在打开 CAN 失败等早期错误时会留下
    只有表头的空日志（meta.txt 里 result=failed），这类文件不参与绘图。
    """
    try:
        with open(path, newline="", encoding="utf-8") as f:
            header = f.readline()
            first_row = f.readline()
    except (OSError, UnicodeDecodeError):
        return False
    columns = {x.strip() for x in header.strip().split(",")}
    if not all(c in columns for c in MIT_LOG_COLUMNS):
        return False
    return bool(first_row.strip())


def find_measurements(day_dir):
    """收集当日目录及其子目录下全部 MIT 测量日志（foot 模式的旧目录扫描保留）。

    MIT 实验已改为固定路径覆盖写，绘图默认走 fixed_mit_logs()；
    本函数仅在显式传入目录时使用。
    """
    found = []
    for root, _dirs, files in os.walk(day_dir):
        for name in files:
            if not name.endswith(".csv") or name.startswith("."):
                continue
            path = os.path.join(root, name)
            if is_mit_log(path):
                found.append(path)
    return sorted(found)


# MIT 实验的固定文件布局（与 include/taihu/log_paths.h 保持一致）
MIT_MEASUREMENT_LOG = os.path.join("measurements", "mit_log.csv")
MIT_SIMULATION_LOG = os.path.join("simulation", "sim_log.csv")
MIT_TRAJECTORY = os.path.join("trajectories", "trajectory.csv")


def fixed_mit_logs(data_root):
    """返回固定命名的 MIT 测量日志（真机 + 仿真），每次运行被覆盖写。

    固定路径意味着不会出现同日多组日志，因此不再需要目录扫描；
    目录里没有对应文件就跳过，真机与仿真可单独出图。
    """
    found = []
    for rel in (MIT_MEASUREMENT_LOG, MIT_SIMULATION_LOG):
        path = os.path.join(data_root, rel)
        if os.path.isfile(path) and is_mit_log(path):
            found.append(path)
    return found


def guess_kind(inputs):
    """auto 判定：表头含 MIT 测量列视为 MIT 日志，否则 foot 步态日志。"""
    for path in inputs:
        if is_mit_log(path):
            return "mit"
    return "foot"


def main() -> int:
    parser = argparse.ArgumentParser(
        description="将 data_logger 下的 CSV 绘制成曲线图（foot 步态 / mit 测量对比）")
    parser.add_argument("inputs", nargs="*",
                        help="CSV 文件路径；foot 模式不带参数时取 data_logger/logs/motor/motor_log.csv，"
                             "mit 模式不带参数时取固定 measurements/mit_log.csv 与 simulation/sim_log.csv")
    parser.add_argument("-o", "--output-dir", default=None,
                        help="输出图片目录（默认 draw/pics）")
    parser.add_argument("--kind", choices=["auto", "foot", "mit"], default="auto",
                        help="绘图模式（默认 auto：按表头自动识别 MIT 测量日志，其余用 foot）")
    parser.add_argument("--gait", choices=["auto", "singleleg", "xcan"], default="auto",
                        help="foot 模式的目标轨迹步态模型（默认 auto）")
    parser.add_argument("--phase-sec", type=float, default=None,
                        help="每个阶段时长 (s)；singleleg=10.0、xcan=1.0")
    parser.add_argument("--num-steps", type=int, default=1,
                        help="xcan 步态的步数 N（默认 1）")
    parser.add_argument("--total-sec", type=float, default=None,
                        help="显式指定总时长 (s)，优先于阶段时长×阶段数")
    parser.add_argument("--trajectory", default=None,
                        help="mit 模式：叠加参考轨迹 CSV")
    parser.add_argument("--labels", default=None,
                        help="mit 模式：逗号分隔的曲线标签，缺省从 .meta.txt 读取")
    args = parser.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    data_root = os.path.join(os.path.dirname(os.path.dirname(here)), "data_logger")
    if args.output_dir is None:
        args.output_dir = os.path.join(os.path.dirname(here), "pics")

    inputs = list(args.inputs)
    kind = args.kind
    if kind == "auto":
        if inputs:
            kind = guess_kind(inputs)
        else:
            # 无参数时优先画 MIT 固定日志；没有才回退到 foot 步态日志。
            kind = "mit" if fixed_mit_logs(data_root) else "foot"

    if kind == "mit":
        if not inputs:
            inputs = fixed_mit_logs(data_root)
            if not inputs:
                print(f"[错误] {data_root} 下没有 MIT 测量日志"
                      f"（应位于 {MIT_MEASUREMENT_LOG} 或 {MIT_SIMULATION_LOG}）",
                      file=sys.stderr)
                return 1
        for path in inputs:
            if not os.path.isfile(path):
                print(f"[错误] 找不到文件 {path}", file=sys.stderr)
                return 1
        if args.trajectory is None and not args.inputs:
            traj = os.path.join(data_root, MIT_TRAJECTORY)
            if os.path.isfile(traj):
                args.trajectory = traj
        if args.labels:
            labels = [x.strip() for x in args.labels.split(",")]
            if len(labels) < len(inputs):
                labels += [os.path.basename(p) for p in inputs[len(labels):]]
        else:
            labels = []
            for path in inputs:
                labels.append(read_meta_label(path) or os.path.basename(path))
        print(f"[信息] MIT 对比 {len(inputs)} 组 -> {args.output_dir}")
        return plot_mit(inputs, labels, args.output_dir, args.trajectory)

    if not inputs:
        default_log = os.path.join(data_root, "logs", "motor", "motor_log.csv")
        if os.path.isfile(default_log):
            inputs = [default_log]
        else:
            # 多总线步态程序按总线分文件，自动挑出 logs/motor/ 下的日志
            log_dir = os.path.join(data_root, "logs", "motor")
            if os.path.isdir(log_dir):
                inputs = sorted(os.path.join(log_dir, f) for f in os.listdir(log_dir)
                                if f.startswith("motor_log") and f.endswith(".csv"))
            if not inputs:
                print(f"[错误] 找不到步态日志：{default_log} 不存在，"
                      f"{log_dir} 下也没有 motor_log*.csv。\n"
                      f"       请显式传入 CSV 路径，例如：\n"
                      f"       python3 draw/make_pics/plot_motor_log.py "
                      f"data_logger/logs/motor/motor_log_can0.csv",
                      file=sys.stderr)
                return 1
    return run_foot_mode(args, inputs)


if __name__ == "__main__":
    sys.exit(main())
