"""
@file plot_p_joint_test.py
@brief 绘制 tools/leg/p_joint_mit_test_P1.cpp / _P2.cpp 产生的联调日志。

与 plot_motor_log.py 的区别：
两个 P 关节程序（_P1 / _P2）共用同一套日志表头，共独立的 14 列
（关节端目标/编码器实际 + 电机端反馈），列名与 mit_motor_control 的日志完全不同，
因此无法复用 --kind mit。本脚本直接按该程序的表头取值，不需要任何格式转换。

日志路径按关节区分，缺省取 P1：
    data_logger/measurements/p_joint_mit_test_log_P1.csv
    data_logger/measurements/p_joint_mit_test_log_P2.csv
每次运行覆盖同名文件，要保留请自行改名归档。

日志列：
    time_s
    target_joint_pos_rad          关节端目标位置（外环输入）
    target_joint_vel_rad_s        关节端目标速度
    encoder_joint_pos_rad         关节端编码器实际位置（已按 1:2 锥齿轮换算）
    encoder_joint_vel_rad_s       关节端编码器实际速度
    raw_joint_torque_cmd_nm       外环 PD 算出的关节端力矩（未缩放）
    safe_joint_torque_cmd_nm      乘以 safety_scale 后的关节端力矩
    raw_motor_torque_cmd_nm       换算到电机输出端的力矩（未缩放）
    safe_motor_torque_cmd_nm      实际发送给驱动器的 MIT 力矩字段
    motor_pos_rad                 电机自身 MIT 反馈位置（减速箱输出端）
    motor_vel_rad_s               电机自身 MIT 反馈速度
    motor_current_a               电机反馈电流
    motor_torque_nm               电机反馈力矩（输出端）
    encoder_status                编码器状态字节
    feedforward_joint_cmd_nm      该拍实际加入的前馈力矩（模型 + 手动偏置）

单位约定（务必注意）：
    位置/速度/力矩的「关节端」列是关节端单位（rad、rad/s、Nm）。
    motor_pos_rad 是 MIT 反馈解包值，属减速箱**输出端**尺度（不乘 81）；
    它与关节端只差外部 1:2 锥齿轮副，即关节端 = motor_pos_rad / 2。
    motor_vel_rad_s 则是电机端尺度（0.01 Hz 单位换算），与关节端相差 81×2。
    因此本脚本把 motor_pos_rad ÷ 2 后画在同一坐标上作交叉核对。
    注意 P 关节是 -1:2 锥齿轮副，电机端与关节端天然反号；而两个关节程序的
    encoder_direction 取值不同（P1=-1、P2=+1），编码器列在图上的正负号也随之
    不同。所以绿线的符号不硬编码，按它与编码器列的相关性自动对齐，保证 P1 / P2
    都能与编码器曲线叠合。

输出（默认 draw/pics/）：
    p_joint_position.png   关节端位置：目标 vs 编码器实际 + 跟踪误差
    p_joint_velocity.png   关节端速度：目标 vs 编码器实际
    p_joint_torque.png     关节端力矩：raw vs safe
    p_joint_motor.png      电机端：MIT 力矩指令 vs 反馈力矩 / 反馈电流
    p_joint_status.png     编码器状态 + 电机端速度

用法:
  python3 draw/make_pics/plot_p_joint_test.py                     # 读缺省日志（P1）
  python3 draw/make_pics/plot_p_joint_test.py <日志.csv>
  python3 draw/make_pics/plot_p_joint_test.py data_logger/measurements/p_joint_mit_test_log_P2.csv
  python3 draw/make_pics/plot_p_joint_test.py <日志.csv> -o draw/pics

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

LOG_PATH = os.path.join("data_logger", "measurements", "p_joint_mit_test_log_P1.csv")

# 关节端列
C_TIME = "time_s"
C_TGT_POS = "target_joint_pos_rad"
C_TGT_VEL = "target_joint_vel_rad_s"
C_ENC_POS = "encoder_joint_pos_rad"
C_ENC_VEL = "encoder_joint_vel_rad_s"
C_RAW_JOINT_TAU = "raw_joint_torque_cmd_nm"
C_SAFE_JOINT_TAU = "safe_joint_torque_cmd_nm"
C_RAW_MOTOR_TAU = "raw_motor_torque_cmd_nm"
C_SAFE_MOTOR_TAU = "safe_motor_torque_cmd_nm"
# 电机端列
C_MOTOR_POS = "motor_pos_rad"
C_MOTOR_VEL = "motor_vel_rad_s"
C_MOTOR_CUR = "motor_current_a"
C_MOTOR_TAU = "motor_torque_nm"
C_ENC_STATUS = "encoder_status"
C_FF_TAU = "feedforward_joint_cmd_nm"

REQUIRED = (C_TIME, C_TGT_POS, C_ENC_POS)

DEG_PER_RAD = 180.0 / math.pi
# P 关节：电机减速箱输出端 / 关节端 = 2（外部 1:2 锥齿轮副）。
# 日志里的 motor_pos_rad 是 MIT 反馈解包值，属于减速箱输出端尺度（不乘 81），
# 折算回关节端只需除以 2；乘 81（减速比）会把它换算到电机转子端，是错误的。
MOTOR_OUTPUT_PER_JOINT = 2.0

COLOR_CMD = "#1f77b4"
COLOR_ACT = "#d62728"
COLOR_EXTRA = "#2ca02c"
COLOR_RAW = "#ff7f0e"


def load_log(path):
    """读取日志，返回 {列名: [值...]}；缺列记为空列表。"""
    with open(path, newline="") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"{path} 没有表头行")
        missing = [c for c in REQUIRED if c not in reader.fieldnames]
        if missing:
            raise ValueError(
                f"{path} 不是 P 关节联调日志（_P1/_P2），缺少列：{', '.join(missing)}\n"
                f"  实际表头：{', '.join(reader.fieldnames)}")

        data = {name: [] for name in reader.fieldnames}
        for row in reader:
            for name in reader.fieldnames:
                raw = row.get(name)
                if raw is None or raw == "":
                    continue
                data[name].append(float(raw))
    return data


def series(data, name):
    """取一列；缺列时返回 None，画图时跳过而不是报错。"""
    values = data.get(name) or []
    if not values:
        return None
    # 所有列等长（同一行写入），截断到最短以防个别行缺值
    return values[: len(data[C_TIME])]


def empty_guard(data, path):
    if not data[C_TIME]:
        print(f"[警告] {path} 只有表头、没有数据行"
              f"（常见于 CAN 打开失败或自检未通过），不绘图。", file=sys.stderr)
        return True
    return False


def add_axes_note(ax, text):
    ax.text(0.99, 0.02, text, transform=ax.transAxes, ha="right", va="bottom",
            fontsize=7, color="0.35")


def plot_position(data, out_dir):
    t = data[C_TIME]
    fig, (ax, ax_err) = plt.subplots(
        2, 1, figsize=(11, 6.5), sharex=True, gridspec_kw={"height_ratios": [3, 1]})

    tgt = series(data, C_TGT_POS)
    act = series(data, C_ENC_POS)
    if tgt:
        ax.plot(t, [v * DEG_PER_RAD for v in tgt], color=COLOR_CMD, lw=1.6,
                label="target joint pos (deg)")
    if act:
        ax.plot(t, [v * DEG_PER_RAD for v in act], color=COLOR_ACT, lw=1.2,
                label="encoder joint pos (deg)")

    # 电机输出端位置折算回关节端，用于交叉核对编码器换算是否正确。
    # P 关节是 -1:2 锥齿轮副，电机端与关节端天然反号；但两关节程序的
    # encoder_direction 取值不同（P1=-1、P2=+1），编码器列在图上的正负号
    # 也随之不同。因此符号不能硬编码，按与编码器列的相关性自动判定，
    # 保证 P1 / P2 都能正确叠合。
    motor_pos = series(data, C_MOTOR_POS)
    if motor_pos:
        scaled = [v / MOTOR_OUTPUT_PER_JOINT * DEG_PER_RAD for v in motor_pos]
        ref = act if act else tgt
        if ref and len(ref) == len(scaled):
            dot = sum(a * b for a, b in zip(scaled, ref))
            sign = -1.0 if dot < 0.0 else 1.0
            scaled = [v * sign for v in scaled]
            tag = "sign-aligned" if sign < 0.0 else "same sign"
        else:
            tag = "sign unknown"
        ax.plot(t, scaled, color=COLOR_EXTRA, lw=1.0, ls="--", alpha=0.8,
                label=f"motor output pos / {MOTOR_OUTPUT_PER_JOINT:.0f} "
                      f"(deg, cross-check, {tag})")

    if tgt and act:
        err = [(a - b) * DEG_PER_RAD for a, b in zip(tgt, act)]
        ax_err.plot(t, err, color=COLOR_EXTRA, lw=1.0, label="tracking error (deg)")
        ax_err.axhline(0.0, color="0.6", lw=0.8)
        peak = max(abs(v) for v in err)
        ax_err.axhline(peak, color=COLOR_ACT, lw=0.7, ls=":", alpha=0.7)
        ax_err.axhline(-peak, color=COLOR_ACT, lw=0.7, ls=":", alpha=0.7)
        add_axes_note(ax_err, f"peak |err| = {peak:.3f} deg")
        # 0 位保持时目标恒定，误差图直接反映静差
        if peak < 1e-6:
            ax_err.set_ylim(-0.1, 0.1)
    else:
        ax_err.text(0.5, 0.5, "no target/actual data", transform=ax_err.transAxes,
                    ha="center", va="center", color="0.5")

    ax.set_ylabel("joint position (deg)")
    ax.set_title("P joint position: target vs encoder actual")
    ax.grid(True, alpha=0.3)
    ax_err.set_ylabel("error (deg)")
    ax_err.set_xlabel("time (s)")
    ax_err.grid(True, alpha=0.3)
    for a in (ax, ax_err):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p_joint_position.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_velocity(data, out_dir):
    t = data[C_TIME]
    fig, ax = plt.subplots(figsize=(11, 4.5))
    tgt = series(data, C_TGT_VEL)
    act = series(data, C_ENC_VEL)
    if tgt:
        ax.plot(t, tgt, color=COLOR_CMD, lw=1.6, label="target joint vel (rad/s)")
    if act:
        ax.plot(t, act, color=COLOR_ACT, lw=1.2, label="encoder joint vel (rad/s)")
    if not tgt and not act:
        ax.text(0.5, 0.5, "no velocity data", transform=ax.transAxes,
                ha="center", va="center", color="0.5")
    ax.set_xlabel("time (s)")
    ax.set_ylabel("joint velocity (rad/s)")
    ax.set_title("P joint velocity: target vs encoder actual")
    ax.grid(True, alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p_joint_velocity.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_torque(data, out_dir):
    t = data[C_TIME]
    fig, ax = plt.subplots(figsize=(11, 4.5))
    raw = series(data, C_RAW_JOINT_TAU)
    safe = series(data, C_SAFE_JOINT_TAU)
    ff = series(data, C_FF_TAU)
    if raw:
        ax.plot(t, raw, color=COLOR_RAW, lw=1.0, alpha=0.9,
                label="raw joint torque cmd = PD + FF (Nm)")
    if ff:
        ax.plot(t, ff, color=COLOR_EXTRA, lw=1.2, ls="--",
                label="feedforward term (Nm, model + offset)")
        ax.axhline(0.0, color="0.6", lw=0.8)
    if safe:
        ax.plot(t, safe, color=COLOR_CMD, lw=1.5,
                label="safe joint torque cmd (Nm, actually sent)")
    if not raw and not safe:
        ax.text(0.5, 0.5, "no torque data", transform=ax.transAxes,
                ha="center", va="center", color="0.5")
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("joint torque (Nm)")
    ax.set_title("P joint torque command: PD + feedforward vs safe (scaled)")
    ax.grid(True, alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p_joint_torque.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_motor(data, out_dir):
    t = data[C_TIME]
    fig, (ax_tau, ax_cur) = plt.subplots(2, 1, figsize=(11, 6.5), sharex=True)

    motor_tau_cmd = series(data, C_SAFE_MOTOR_TAU)
    motor_tau_fb = series(data, C_MOTOR_TAU)
    if motor_tau_cmd:
        ax_tau.plot(t, motor_tau_cmd, color=COLOR_CMD, lw=1.5,
                    label="MIT torque field sent (Nm, motor output)")
    if motor_tau_fb:
        ax_tau.plot(t, motor_tau_fb, color=COLOR_ACT, lw=1.2,
                    label="motor torque feedback (Nm)")
    if not motor_tau_cmd and not motor_tau_fb:
        ax_tau.text(0.5, 0.5, "no motor torque data", transform=ax_tau.transAxes,
                    ha="center", va="center", color="0.5")
    ax_tau.axhline(0.0, color="0.6", lw=0.8)
    ax_tau.set_ylabel("motor torque (Nm)")
    ax_tau.set_title("Motor side: MIT torque command vs feedback")
    ax_tau.grid(True, alpha=0.3)

    current = series(data, C_MOTOR_CUR)
    if current:
        ax_cur.plot(t, current, color=COLOR_EXTRA, lw=1.2, label="motor current (A)")
        peak = max(abs(v) for v in current)
        add_axes_note(ax_cur, f"peak |I| = {peak:.3f} A")
    else:
        ax_cur.text(0.5, 0.5, "no motor current data", transform=ax_cur.transAxes,
                    ha="center", va="center", color="0.5")
    ax_cur.axhline(0.0, color="0.6", lw=0.8)
    ax_cur.set_xlabel("time (s)")
    ax_cur.set_ylabel("motor current (A)")
    ax_cur.grid(True, alpha=0.3)

    for a in (ax_tau, ax_cur):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p_joint_motor.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_status(data, out_dir):
    t = data[C_TIME]
    fig, (ax_st, ax_vel) = plt.subplots(2, 1, figsize=(11, 5.5), sharex=True)

    status = series(data, C_ENC_STATUS)
    if status:
        ax_st.plot(t, status, color=COLOR_RAW, lw=1.0, label="encoder status byte")
        # 状态非 0 的区间用红点标出，便于定位通讯异常时刻
        bad_t = [tt for tt, s in zip(t, status) if s != 0]
        bad_s = [s for s in status if s != 0]
        if bad_t:
            ax_st.plot(bad_t, bad_s, "o", ms=2, color=COLOR_ACT,
                       label=f"status != 0 ({len(bad_t)} samples)")
    else:
        ax_st.text(0.5, 0.5, "no status data", transform=ax_st.transAxes,
                   ha="center", va="center", color="0.5")
    ax_st.set_ylabel("encoder status")
    ax_st.set_title("Encoder status and motor-side velocity")
    ax_st.grid(True, alpha=0.3)

    motor_vel = series(data, C_MOTOR_VEL)
    if motor_vel:
        ax_vel.plot(t, motor_vel, color=COLOR_CMD, lw=1.0,
                    label="motor velocity (rad/s, motor shaft)")
    else:
        ax_vel.text(0.5, 0.5, "no motor velocity data", transform=ax_vel.transAxes,
                    ha="center", va="center", color="0.5")
    ax_vel.axhline(0.0, color="0.6", lw=0.8)
    ax_vel.set_xlabel("time (s)")
    ax_vel.set_ylabel("motor velocity (rad/s)")
    ax_vel.grid(True, alpha=0.3)

    for a in (ax_st, ax_vel):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p_joint_status.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def summarize(data):
    t = data[C_TIME]
    lines = [f"样本数 {len(t)}，时长 {t[-1] - t[0]:.3f} s"]
    tgt = series(data, C_TGT_POS)
    act = series(data, C_ENC_POS)
    if tgt and act:
        err = [a - b for a, b in zip(tgt, act)]
        peak = max(abs(v) for v in err)
        mean = sum(err) / len(err)
        lines.append(f"跟踪误差：peak {peak * DEG_PER_RAD:.3f} deg，"
                     f"mean {mean * DEG_PER_RAD:.3f} deg")
    if act:
        deg = [v * DEG_PER_RAD for v in act]
        lines.append(f"编码器位置范围：{min(deg):.3f}°~{max(deg):.3f}°"
                     f"（位移 {max(deg) - min(deg):.3f}°）")
    current = series(data, C_MOTOR_CUR)
    if current:
        lines.append(f"电机峰值电流：{max(abs(v) for v in current):.3f} A")
    tau = series(data, C_MOTOR_TAU)
    if tau:
        lines.append(f"电机峰值反馈力矩：{max(abs(v) for v in tau):.3f} Nm")
    status = series(data, C_ENC_STATUS)
    if status:
        bad = sum(1 for s in status if s != 0)
        lines.append(f"编码器状态非 0 的样本：{bad}")
    ff = series(data, C_FF_TAU)
    if ff:
        lines.append(f"前馈力矩：范围 {min(ff):+.3f}~{max(ff):+.3f} Nm，"
                     f"峰值 {max(abs(v) for v in ff):.3f} Nm")
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(
        description="绘制 P 关节联调日志（_P1/_P2，关节端目标 vs 编码器实际）")
    parser.add_argument("log", nargs="?", default=None,
                        help=f"日志路径；缺省取 {LOG_PATH}")
    parser.add_argument("-o", "--output-dir", default=None,
                        help="输出图片目录（默认 draw/pics）")
    args = parser.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.dirname(os.path.dirname(here))
    path = args.log or os.path.join(repo_root, LOG_PATH)

    if not os.path.isfile(path):
        print(f"[错误] 找不到日志 {path}\n"
              f"       请先运行 build/bin/p_joint_mit_test_P1（或 _P2）--execute 生成日志。",
              file=sys.stderr)
        return 1

    out_dir = args.output_dir or os.path.join(os.path.dirname(here), "pics")
    os.makedirs(out_dir, exist_ok=True)

    try:
        data = load_log(path)
    except ValueError as exc:
        print(f"[错误] {exc}", file=sys.stderr)
        return 1

    if empty_guard(data, path):
        return 1

    outputs = [
        plot_position(data, out_dir),
        plot_velocity(data, out_dir),
        plot_torque(data, out_dir),
        plot_motor(data, out_dir),
        plot_status(data, out_dir),
    ]

    print(f"[信息] {path}")
    for line in summarize(data):
        print(f"       {line}")
    print(f"[信息] 已输出 {len(outputs)} 张图到 {out_dir}")
    for item in outputs:
        print(f"       {item}")
    return 0


if __name__ == "__main__":
    sys.exit(main())