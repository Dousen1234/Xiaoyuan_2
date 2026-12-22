"""
@file plot_mpt2mit_read.py
@brief 绘制 tools/mpt/mpt2mit_read_test.cpp 产生的编码器读数自检日志。

用途：单独检查「MPT 编码器 -> 关节端闭环」这条读数链路。
该程序不发任何 CAN 帧、不使能电机，只按 200 Hz 轮询编码器、按 200 Hz 记录。

日志路径（固定文件名，每次运行覆盖）：
    data_logger/measurements/mpt2mit_read_test.csv

日志列：
    time_s                    记录时刻（相对本次运行起点，200 Hz 节拍）
    sample_stamp_s            编码器样点自带时间戳（相对首帧），用于看采样/记录相位关系
    sample_age_ms             (记录时刻 - 样点时间戳) x 1000，同频下正常应 < 5 ms，摆动到 5 ms 是相位不锁定造成的
    raw_24bit                 编码器 24 位原始值
    raw_angle_deg             单圈角度 (-180, 180]，未解缠、未乘方向
    encoder_joint_pos_rad     解缠后的关节角（已乘 encoder_direction）
    vel_filtered_rad_s        闭环实际使用的速度（相邻帧基线差分 + 3 点中值 + 10 Hz IIR）
    vel_raw_rad_s             相邻两帧裸差分速度（噪声大，但能暴露解缠/丢帧问题）
    frame_dt_ms               相邻两帧样点时间戳差（理想 5.0，即 200 Hz）
    status                    编码器状态字节
    consecutive_failures      连续读取失败计数

单位约定：
    encoder_joint_pos_rad 已是关节端角度（编码器直接装在关节端，不再除 1:2 锥齿轮比），
    图中换算成度便于人工核对。两个关节程序的 encoder_direction 不同（P1=-1、P2=+1），
    所以同一物理转向在 P1 / P2 上的正负号相反，这是设计如此，不是错误。

输出（默认 draw/pics/mpt2mit_read.png），一张图三个子图：
    上  关节端位置（deg）
    中  速度：vel_filtered vs vel_raw
    下  诊断：sample_age_ms + frame_dt_ms（看相位摆动与批量送达）

用法:
    python3 draw/make_pics/plot_mpt2mit_read.py
    python3 draw/make_pics/plot_mpt2mit_read.py <日志.csv>
    python3 draw/make_pics/plot_mpt2mit_read.py <日志.csv> -o draw/pics --show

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

LOG_PATH = os.path.join("data_logger", "measurements", "mpt2mit_read_test.csv")
OUT_NAME = "mpt2mit_read.png"

C_TIME = "time_s"
C_STAMP = "sample_stamp_s"
C_AGE = "sample_age_ms"
C_RAW24 = "raw_24bit"
C_RAW_DEG = "raw_angle_deg"
C_POS = "encoder_joint_pos_rad"
C_VEL_F = "vel_filtered_rad_s"
C_VEL_R = "vel_raw_rad_s"
C_FRAME_DT = "frame_dt_ms"
C_STATUS = "status"
C_FAIL = "consecutive_failures"

REQUIRED = (C_TIME, C_POS, C_VEL_F)

DEG_PER_RAD = 180.0 / math.pi

COLOR_POS = "#d62728"
COLOR_FILTERED = "#1f77b4"
COLOR_RAW = "#ff7f0e"
COLOR_DIAG = "#2ca02c"
COLOR_STALE = "#9467bd"

# 200 Hz 采样 + 200 Hz 记录：帧间隔理想值 5 ms，样点年龄门限取 1.6~2 帧
FRAME_DT_IDEAL_MS = 5.0
STALE_AGE_MS = 9.0


def load_log(path):
    """读取日志，返回 {列名: [值...]}；缺列记为空列表。"""
    with open(path, newline="") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"{path} 没有表头行")
        missing = [c for c in REQUIRED if c not in reader.fieldnames]
        if missing:
            raise ValueError(
                f"{path} 不是编码器读数自检日志，缺少列：{', '.join(missing)}\n"
                f"  实际表头：{', '.join(reader.fieldnames)}")

        data = {name: [] for name in reader.fieldnames}
        for row in reader:
            for name in reader.fieldnames:
                raw = row.get(name)
                if raw is None or raw == "":
                    continue
                try:
                    data[name].append(float(raw))
                except ValueError:
                    continue
    return data


def series(data, name):
    """取一列；缺列时返回 None，画图时跳过而不是报错。"""
    values = data.get(name) or []
    if not values:
        return None
    return values[: len(data[C_TIME])]


def empty_guard(data, path):
    if not data[C_TIME]:
        print(f"[警告] {path} 只有表头、没有数据行"
              f"（常见于串口打开失败或未收到任何有效样点），不绘图。", file=sys.stderr)
        return True
    return False


def add_axes_note(ax, text):
    ax.text(0.99, 0.02, text, transform=ax.transAxes, ha="right", va="bottom",
            fontsize=7, color="0.35")


def plot_all(data, out_dir, show=False):
    t = data[C_TIME]
    pos = series(data, C_POS)
    vel_f = series(data, C_VEL_F)
    vel_r = series(data, C_VEL_R)
    age = series(data, C_AGE)
    frame_dt = series(data, C_FRAME_DT)

    fig, (ax_pos, ax_vel, ax_diag) = plt.subplots(
        3, 1, figsize=(11, 9), sharex=True,
        gridspec_kw={"height_ratios": [3, 2, 2]})

    # ── 上：位置 ───────────────────────────────────────────────
    if pos:
        deg = [v * DEG_PER_RAD for v in pos]
        ax_pos.plot(t, deg, color=COLOR_POS, lw=1.2, label="encoder joint pos (deg)")
        add_axes_note(ax_pos, f"range {min(deg):.3f}° ~ {max(deg):.3f}°  "
                              f"(travel {max(deg) - min(deg):.3f}°)")
    else:
        ax_pos.text(0.5, 0.5, "no position data", transform=ax_pos.transAxes,
                    ha="center", va="center", color="0.5")
    ax_pos.set_ylabel("joint position (deg)")
    ax_pos.set_title("MPT encoder -> joint-end closed loop readback")
    ax_pos.grid(True, alpha=0.3)

    # ── 中：速度 ───────────────────────────────────────────────
    if vel_f:
        ax_vel.plot(t, vel_f, color=COLOR_FILTERED, lw=1.2,
                    label="vel_filtered (closed-loop value)")
        add_axes_note(ax_vel, f"peak |vel_filtered| = "
                              f"{max(abs(v) for v in vel_f):.4f} rad/s")
    if vel_r:
        ax_vel.plot(t, vel_r, color=COLOR_RAW, lw=0.6, alpha=0.55,
                    label="vel_raw (adjacent-frame difference)")
    if not vel_f and not vel_r:
        ax_vel.text(0.5, 0.5, "no velocity data", transform=ax_vel.transAxes,
                    ha="center", va="center", color="0.5")
    ax_vel.set_ylabel("joint velocity (rad/s)")
    ax_vel.grid(True, alpha=0.3)

    # ── 下：诊断（年龄 + 帧间隔）───────────────────────────────
    ax_diag2 = ax_diag.twinx()
    drew = False
    if age:
        ax_diag.plot(t, age, color=COLOR_DIAG, lw=0.8, label="sample age (ms)")
        ax_diag.axhline(STALE_AGE_MS, color=COLOR_STALE, lw=0.8, ls=":", alpha=0.8)
        add_axes_note(ax_diag, f"max age = {max(age):.2f} ms "
                               f"(dotted = {STALE_AGE_MS:g} ms threshold)")
        drew = True
    if frame_dt:
        ax_diag2.plot(t, frame_dt, color=COLOR_RAW, lw=0.6, alpha=0.45,
                      label="frame dt (ms)")
        ax_diag2.axhline(FRAME_DT_IDEAL_MS, color="0.5", lw=0.7, ls="--", alpha=0.6)
        drew = True
    if not drew:
        ax_diag.text(0.5, 0.5, "no diagnostic data", transform=ax_diag.transAxes,
                     ha="center", va="center", color="0.5")
    ax_diag.set_ylabel("sample age (ms)")
    ax_diag2.set_ylabel("frame dt (ms)")
    ax_diag.set_xlabel("time (s)")
    ax_diag.grid(True, alpha=0.3)

    for a in (ax_pos, ax_vel, ax_diag, ax_diag2):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="upper right", fontsize=8)

    fig.tight_layout()
    path = os.path.join(out_dir, OUT_NAME)
    fig.savefig(path, dpi=120)
    if show:
        plt.show()
    plt.close(fig)
    return path


def summarize(data):
    """终端摘要：直接影响「读数是否正常」判断的几个量。"""
    lines = []
    t = data[C_TIME]
    lines.append(f"记录行数：{len(t)}，时长 {t[-1] - t[0]:.3f} s"
                 f"（平均 {len(t) / max(t[-1] - t[0], 1e-9):.1f} Hz）")

    pos = series(data, C_POS)
    if pos:
        deg = [v * DEG_PER_RAD for v in pos]
        lines.append(f"关节位置：{min(deg):.3f}° ~ {max(deg):.3f}°，"
                     f"位移 {max(deg) - min(deg):.3f}°")

    vel_f = series(data, C_VEL_F)
    if vel_f:
        lines.append(f"滤波速度峰值：{max(abs(v) for v in vel_f):.4f} rad/s")
    vel_r = series(data, C_VEL_R)
    if vel_r:
        lines.append(f"裸差分速度峰值：{max(abs(v) for v in vel_r):.4f} rad/s")

    age = series(data, C_AGE)
    if age:
        stale = sum(1 for v in age if v > STALE_AGE_MS)
        lines.append(f"样点年龄：max {max(age):.2f} ms，"
                     f"超过 {STALE_AGE_MS:g} ms 的行 {stale} 行"
                     f"（{100.0 * stale / len(age):.1f}%）")

    frame_dt = series(data, C_FRAME_DT)
    if frame_dt:
        valid = [v for v in frame_dt if v > 0.0]
        if valid:
            lines.append(f"帧间隔：{min(valid):.3f} ~ {max(valid):.3f} ms"
                         f"（理想 {FRAME_DT_IDEAL_MS:g}）")

    stamp = series(data, C_STAMP)
    if stamp and len(stamp) == len(t):
        # 采样与记录同为 200 Hz 但相位不锁定：记录拍偶尔比采样拍早一点点，
        # 就只能拿到上一帧，因此会零散出现少量重复行；若逼近 50%，说明两个
        # 线程被锁成同一相位；若出现长时间连续重复，说明采样线程被拖慢或串口停摆。
        repeat = sum(1 for a, b in zip(stamp, stamp[1:]) if b == a)
        lines.append(f"重复样点行：{repeat} 行（{100.0 * repeat / max(len(stamp) - 1, 1):.1f}%），"
                     f"200Hz 采样/200Hz 记录下零散少量属正常")

    status = series(data, C_STATUS)
    if status:
        bad = sum(1 for s in status if s != 0)
        lines.append(f"编码器状态非 0 的样本：{bad}")

    fail = series(data, C_FAIL)
    if fail:
        lines.append(f"连续读取失败计数峰值：{int(max(fail))}")

    raw24 = series(data, C_RAW24)
    if raw24:
        lines.append(f"24 位原始值：{int(min(raw24))} ~ {int(max(raw24))}")
    return lines


def main() -> int:
    parser = argparse.ArgumentParser(
        description="绘制 MPT 编码器读数自检日志（mpt2mit_read_test）")
    parser.add_argument("log", nargs="?", default=None,
                        help=f"日志路径；缺省取 {LOG_PATH}")
    parser.add_argument("-o", "--output-dir", default=None,
                        help="输出图片目录（默认 draw/pics）")
    parser.add_argument("--show", action="store_true", help="出图后弹窗显示（需要图形界面）")
    args = parser.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.dirname(os.path.dirname(here))
    path = args.log or os.path.join(repo_root, LOG_PATH)

    if not os.path.isfile(path):
        print(f"[错误] 找不到日志 {path}\n"
              f"       请先运行 build/mpt2mit_read_test --execute 生成日志。",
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

    out = plot_all(data, out_dir, show=args.show)

    print(f"[信息] {path}")
    for line in summarize(data):
        print(f"       {line}")
    print(f"[信息] 已输出 {out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())