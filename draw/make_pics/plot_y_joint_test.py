"""
@file plot_y_joint_test.py
@brief 绘制 tools/leg/y_joint_mit_test_Y1.cpp / _Y2.cpp 产生的联调日志。

与 plot_p_joint_test.py 的区别：
两个 Y 关节程序（_Y1 / _Y2）共用同一套日志表头，共独立的 14 列
（关节端目标/电机反馈换算 + 电机端反馈），列名与 mit_motor_control 的日志完全不同，
因此无法复用 --kind mit。本脚本直接按该程序的表头取值，不需要任何格式转换。
与 P 版相比少了 encoder_status 列（Y 关节是直驱，不接外挂 MPT 编码器）。

日志路径按关节区分，缺省取 Y1：
    data_logger/measurements/y_joint_mit_test_log_Y1.csv
    data_logger/measurements/y_joint_mit_test_log_Y2.csv
每次运行覆盖同名文件，要保留请自行改名归档。

日志列（14 列，无 encoder_status —— Y 关节不用外挂编码器）：
    time_s
    target_joint_pos_rad          关节端目标位置（外环输入）
    target_joint_vel_rad_s        关节端目标速度
    encoder_joint_pos_rad         ★ 列名沿用 P 版，值 = joint_to_motor_sign × 电机 MIT 位置
    encoder_joint_vel_rad_s       ★ 同上，值 = sign × 电机 MIT 速度经 10 Hz IIR 滤波
    raw_joint_torque_cmd_nm       外环 PD + 前馈算出的关节端力矩（未缩放）
    safe_joint_torque_cmd_nm      乘以 safety_scale 后的关节端力矩（实际发送）
    raw_motor_torque_cmd_nm       换算到电机输出端的力矩（未缩放）
    safe_motor_torque_cmd_nm      实际发送给驱动器的 MIT 力矩字段
    motor_pos_rad                 电机自身 MIT 反馈位置（关节端原生尺度）
    motor_vel_rad_s               电机自身 MIT 反馈速度（未滤波原值）
    motor_current_a               电机反馈电流
    motor_torque_nm               电机反馈力矩
    feedforward_joint_cmd_nm      该拍实际加入的前馈力矩（模型 + 手动偏置）

单位约定（务必注意）：
    Y 关节是**直驱**：motor_output_per_joint = 1，减速箱输出轴就是关节轴，
    所以电机端与关节端是同一尺度，力矩、速度都不需要除任何减速比。
    唯一的换算是方向：joint_to_motor_sign = -1（发正指令机械往负走），
    即 关节角 = -1 × motor_pos_rad，电机力矩 = -1 × 关节力矩。
    本脚本把 motor_pos_rad × (-1) ÷ 1 画在同一坐标上作交叉核对：这条绿虚线
    若与红色实测线逐点重合（脚本会在图例里打印最大偏差），说明符号链、
    直驱换算与日志写入三者自洽；若整体镜像，说明 sign 只改了读回没改下发，
    是正反馈飞车的前兆，必须停机排查。

输出（默认 draw/pics/）：
    y_joint_position.png   关节端位置：目标 vs 电机反馈 + 跟踪误差
    y_joint_velocity.png   关节端速度：目标 vs 反馈（滤波后 / 原始）
    y_joint_torque.png     关节端力矩：raw vs safe
    y_joint_motor.png      电机端：MIT 力矩指令 vs 反馈力矩 / 反馈电流
    y_joint_status.png     钳位占用率 + 电机端速度

用法:
  python3 draw/make_pics/plot_y_joint_test.py                     # 读缺省日志（Y1）
  python3 draw/make_pics/plot_y_joint_test.py <日志.csv>
  python3 draw/make_pics/plot_y_joint_test.py data_logger/measurements/y_joint_mit_test_log_Y2.csv
  python3 draw/make_pics/plot_y_joint_test.py <日志.csv> -o draw/pics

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

LOG_PATH = os.path.join("data_logger", "measurements", "y_joint_mit_test_log_Y1.csv")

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
C_FF_TAU = "feedforward_joint_cmd_nm"

REQUIRED = (C_TIME, C_TGT_POS, C_ENC_POS)

DEG_PER_RAD = 180.0 / math.pi
# Y 关节：直驱，减速箱输出端与关节端是同一根轴，motor_output_per_joint = 1。
# 但程序里 joint_to_motor_sign = -1（发正指令机械往负方向走），
# 所以电机位置折算到关节端要乘 -1，否则电机端虚线会与关节端反相。
MOTOR_OUTPUT_PER_JOINT = 1.0
JOINT_TO_MOTOR_SIGN = -1.0
# 与 tools/leg/y_joint_mit_test_Y*.cpp 的 settings 保持一致（3040：额定 ±3.3 Nm / ±2.0 A，
# 钳位取 80% = 2.64 Nm，电流门限取额定电流 1.36 A）。改 C++ 侧时必须同步改这里，
# 否则图上门限线位置会误导判读。
TORQUE_CLAMP_NM = 2.64
CURRENT_LIMIT_A = 1.36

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
                f"{path} 不是 Y 关节联调日志（_Y1/_Y2），缺少列：{', '.join(missing)}\n"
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
                label="joint pos from motor feedback (deg)")

    # 电机位置 × sign ÷ motor_output_per_joint 应精确等于 encoder_joint_pos_rad，
    # 这一条虚线如果和红实线完全重合，说明符号链、直驱换算、日志写入全部自洽。
    # 不自动判符号：Y 关节的 sign 是编译期常量，就是要让它显形。
    motor_pos = series(data, C_MOTOR_POS)
    if motor_pos:
        scaled = [JOINT_TO_MOTOR_SIGN * v / MOTOR_OUTPUT_PER_JOINT * DEG_PER_RAD
                  for v in motor_pos]
        if act and len(act) == len(scaled):
            dev = max(abs(a - b) for a, b in zip(scaled, act))
            tag = "sign x -1, direct drive, dev %.2e deg" % dev
        else:
            tag = "sign x -1, direct drive"
        ax.plot(t, scaled, color=COLOR_EXTRA, lw=1.0, ls="--", alpha=0.8,
                label=f"motor pos x sign / {MOTOR_OUTPUT_PER_JOINT:.0f} "
                      f"(deg, cross-check; {tag})")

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
    ax.set_title("Y joint position: target vs motor-feedback actual (direct drive)")
    ax.grid(True, alpha=0.3)
    ax_err.set_ylabel("error (deg)")
    ax_err.set_xlabel("time (s)")
    ax_err.grid(True, alpha=0.3)
    for a in (ax, ax_err):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "y_joint_position.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_velocity(data, out_dir):
    t = data[C_TIME]
    fig, (ax, ax_raw) = plt.subplots(
        2, 1, figsize=(11, 6.0), sharex=True, gridspec_kw={"height_ratios": [3, 1]})

    tgt = series(data, C_TGT_VEL)
    act = series(data, C_ENC_VEL)
    if tgt:
        ax.plot(t, tgt, color=COLOR_CMD, lw=1.6, label="target joint vel (rad/s)")
    if act:
        ax.plot(t, act, color=COLOR_ACT, lw=1.2,
                label="joint vel from motor feedback, filtered (rad/s)")
    if not tgt and not act:
        ax.text(0.5, 0.5, "no velocity data", transform=ax.transAxes,
                ha="center", va="center", color="0.5")
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_ylabel("joint velocity (rad/s)")
    ax.set_title("Y joint velocity: target vs motor-feedback actual "
                 "(direct drive, IIR filtered)")
    ax.grid(True, alpha=0.3)

    # 未滤波的原始速度（sign × motor_vel_rad_s）：用于判断 10 Hz 截止频率是否够。
    # 若原始曲线噪声远大于滤波后且滤波后仍能跟住目标，说明方案 A 可用；
    # 若原始噪声淹没了信号峰值，需要继续下调 velocity_filter_cutoff_hz。
    motor_vel = series(data, C_MOTOR_VEL)
    if motor_vel:
        raw = [JOINT_TO_MOTOR_SIGN * v for v in motor_vel]
        ax_raw.plot(t, raw, color=COLOR_RAW, lw=0.8, alpha=0.8,
                    label="raw joint vel = sign x motor_vel_rad_s")
        if act:
            res = [a - b for a, b in zip(raw, act)]
            ax_raw.plot(t, res, color=COLOR_EXTRA, lw=0.9,
                        label="filter residual (raw - filtered)")
            add_axes_note(ax_raw, "peak |raw| = %.4f, peak |res| = %.4f rad/s"
                          % (max(abs(v) for v in raw), max(abs(v) for v in res)))
        ax_raw.axhline(0.0, color="0.6", lw=0.8)
    else:
        ax_raw.text(0.5, 0.5, "no raw motor velocity data", transform=ax_raw.transAxes,
                    ha="center", va="center", color="0.5")
    ax_raw.set_xlabel("time (s)")
    ax_raw.set_ylabel("rad/s")
    ax_raw.grid(True, alpha=0.3)

    for a in (ax, ax_raw):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "y_joint_velocity.png")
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
    # Y 关节电机端钳位 ±max_command_motor_torque_nm；关节端是同尺度（直驱），
    # 所以直接画在关节端力矩图上，一眼能看出离钳位还有多少余量。
    if safe:
        peak = max(abs(v) for v in safe)
        ax.axhline(TORQUE_CLAMP_NM, color=COLOR_ACT, lw=0.9, ls=":", alpha=0.8)
        ax.axhline(-TORQUE_CLAMP_NM, color=COLOR_ACT, lw=0.9, ls=":", alpha=0.8)
        add_axes_note(ax, "clamp +-%.2f Nm, peak %.3f Nm (%.1f%% of clamp)"
                      % (TORQUE_CLAMP_NM, peak, 100.0 * peak / TORQUE_CLAMP_NM))
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("joint torque (Nm)")
    ax.set_title("Y joint torque command: PD + feedforward vs safe (scaled)")
    ax.grid(True, alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "y_joint_torque.png")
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
    ax_tau.set_title("Motor side: MIT torque command vs feedback (3040, +-3.3 Nm)")
    ax_tau.grid(True, alpha=0.3)

    current = series(data, C_MOTOR_CUR)
    if current:
        ax_cur.plot(t, current, color=COLOR_EXTRA, lw=1.2, label="motor current (A)")
        peak = max(abs(v) for v in current)
        ax_cur.axhline(CURRENT_LIMIT_A, color=COLOR_ACT, lw=0.9, ls=":", alpha=0.8)
        ax_cur.axhline(-CURRENT_LIMIT_A, color=COLOR_ACT, lw=0.9, ls=":", alpha=0.8)
        add_axes_note(ax_cur, "peak |I| = %.3f A, limit +-%.2f A" % (peak, CURRENT_LIMIT_A))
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
    path = os.path.join(out_dir, "y_joint_motor.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_status(data, out_dir):
    """Y 关节没有外挂编码器，所以没有 encoder_status 列。

    改成画两张对辨识/调参最有用的曲线：
      1) 力矩钳位占用率 —— 判断「PD 太软」是增益不足还是被钳位削顶；
      2) 电机端速度 —— 直驱时它与关节端速度同尺度，用来核对 101 减速比是否被重复相乘。
    """
    t = data[C_TIME]
    fig, (ax_clamp, ax_vel) = plt.subplots(2, 1, figsize=(11, 5.5), sharex=True)

    raw_m = series(data, C_RAW_MOTOR_TAU)
    safe_m = series(data, C_SAFE_MOTOR_TAU)
    if raw_m:
        util = [100.0 * abs(v) / TORQUE_CLAMP_NM for v in raw_m]
        ax_clamp.plot(t, util, color=COLOR_RAW, lw=0.9, alpha=0.9,
                      label="clamp utilization = |raw motor torque| / clamp")
        ax_clamp.axhline(100.0, color=COLOR_ACT, lw=1.0, ls=":",
                         label="clamp (%.2f Nm)" % TORQUE_CLAMP_NM)
        hit = sum(1 for u in util if u >= 99.0)
        add_axes_note(ax_clamp, "peak %.1f%% of clamp, %d samples at clamp "
                                "(%.2f%% of run)"
                      % (max(util), hit, 100.0 * hit / len(util)))
        if raw_m and safe_m:
            cut = [abs(a) - abs(b) for a, b in zip(raw_m, safe_m)]
            if max(abs(v) for v in cut) > 1e-9:
                ax_clamp.fill_between(t, 0, [100.0 * abs(v) / TORQUE_CLAMP_NM
                                             for v in cut],
                                      color=COLOR_ACT, alpha=0.3,
                                      label="torque removed by clamp")
    else:
        ax_clamp.text(0.5, 0.5, "no motor torque cmd data", transform=ax_clamp.transAxes,
                      ha="center", va="center", color="0.5")
    ax_clamp.set_ylabel("clamp utilization (%)")
    ax_clamp.set_title("Y joint torque clamp utilization and motor-side velocity")
    ax_clamp.grid(True, alpha=0.3)

    motor_vel = series(data, C_MOTOR_VEL)
    if motor_vel:
        ax_vel.plot(t, motor_vel, color=COLOR_CMD, lw=1.0,
                    label="motor velocity (rad/s, direct drive = joint scale)")
        ax_vel.axhline(9.0, color=COLOR_ACT, lw=0.9, ls=":", alpha=0.8)
        ax_vel.axhline(-9.0, color=COLOR_ACT, lw=0.9, ls=":", alpha=0.8)
        add_axes_note(ax_vel, "peak |v| = %.4f rad/s, gate +-9.0 rad/s"
                      % max(abs(v) for v in motor_vel))
    else:
        ax_vel.text(0.5, 0.5, "no motor velocity data", transform=ax_vel.transAxes,
                    ha="center", va="center", color="0.5")
    ax_vel.axhline(0.0, color="0.6", lw=0.8)
    ax_vel.set_xlabel("time (s)")
    ax_vel.set_ylabel("motor velocity (rad/s)")
    ax_vel.grid(True, alpha=0.3)

    for a in (ax_clamp, ax_vel):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "y_joint_status.png")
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
        lines.append(f"关节位置范围（电机反馈）：{min(deg):.3f}°~{max(deg):.3f}°"
                     f"（位移 {max(deg) - min(deg):.3f}°）")
    current = series(data, C_MOTOR_CUR)
    if current:
        lines.append(f"电机峰值电流：{max(abs(v) for v in current):.3f} A")
    tau = series(data, C_MOTOR_TAU)
    if tau:
        lines.append(f"电机峰值反馈力矩：{max(abs(v) for v in tau):.3f} Nm")
    raw_m = series(data, C_RAW_MOTOR_TAU)
    safe_m = series(data, C_SAFE_MOTOR_TAU)
    if raw_m:
        util = max(abs(v) for v in raw_m)
        lines.append(f"力矩钳位占用：峰值 {util:.3f} Nm "
                     f"= 钳位 {TORQUE_CLAMP_NM:.2f} Nm 的 "
                     f"{100.0 * util / TORQUE_CLAMP_NM:.1f}%")
        if safe_m:
            hit = sum(1 for a, b in zip(raw_m, safe_m) if abs(a) - abs(b) > 1e-9)
            lines.append(f"被钳位削顶的样本：{hit} / {len(raw_m)}"
                         f"（{100.0 * hit / len(raw_m):.2f}%）")
    motor_vel = series(data, C_MOTOR_VEL)
    if motor_vel:
        lines.append(f"电机端峰值速度：{max(abs(v) for v in motor_vel):.4f} rad/s"
                     f"（门限 9.0 rad/s）")
    ff = series(data, C_FF_TAU)
    if ff:
        lines.append(f"前馈力矩：范围 {min(ff):+.3f}~{max(ff):+.3f} Nm，"
                     f"峰值 {max(abs(v) for v in ff):.3f} Nm")
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(
        description="绘制 Y 关节联调日志（_Y1/_Y2，关节端目标 vs 电机反馈实际）")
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
              f"       请先运行 build/bin/y_joint_mit_test_Y1（或 _Y2）--execute 生成日志。",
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