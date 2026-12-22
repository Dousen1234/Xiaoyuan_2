"""
@file plot_p2_motor_feedback.py
@brief 绘制 tools/leg/p2_motor_feedback_test.cpp 的日志。

该程序的唯一实质差别是**控制环反馈来源**：
    - 原 p_joint_mit_test_P2：反馈 = 关节端 MPT 编码器（encoder_joint_* 列）
    - 本程序：反馈 = 电机端 MIT 反馈经 1:2 折算（motor_folded_* 列）
编码器照常读取并写入日志，但**不参与力矩计算**，只作对照。

日志前 15 列与原 P2 程序完全一致，后 6 列为新增：

    idx 15  motor_folded_pos_rad        电机折算关节位置（rad，控制环反馈）
    idx 16  motor_folded_vel_rad_s      电机折算关节速度（rad/s，median3+IIR 后）
    idx 17  motor_folded_torque_nm      电机折算关节力矩（Nm，观测用）
    idx 18  fold_vs_encoder_deg         电机折算角 − 编码器角（deg，对照残差）
    idx 19  motor_folded_vel_raw_rad_s  折算速度（滤波前）
    idx 20  encoder_age_ms              编码器样点年龄（ms）

重点看的三件事：
    1. 位置面板：q（电机折算）能不能跟上 q_d，还是也出现 stick-slip 台阶。
       若台阶消失 → 原异常确实由编码器反馈路径引入；
       若台阶仍在（但编码器列同步出现 10.9° 偏差）→ 是机械侧 stick-slip，
       与反馈源无关，换源只能减小抖动幅度，不能消除。
    2. 残差面板：fold_vs_encoder 就是「编码器看到的」与「电机看到的」之差。
       正常应在 ±0.5° 内；出现 ±10.9° 方波即复现了此前诊断到的冻结事件。
    3. 散点面板：q_enc vs q_motor。理想是 45° 直线；开口的迟滞环 = 传动链回差。

输出（默认 draw/pics/）：
    p2_mf_position.png  位置：目标 / 电机折算 / 编码器 + 跟踪误差
    p2_mf_residual.png  电机折算 − 编码器 残差（含 3° 告警线）
    p2_mf_velocity.png  速度：目标 / 电机折算 / 编码器
    p2_mf_torque.png    力矩：指令 / 电机反馈折算 / 电机反馈原始
    p2_mf_scatter.png   q_enc vs q_motor 散点（迟滞环）
    p2_mf_tau_err.png   力矩 vs 跟踪误差

用法:
  python3 draw/make_pics/plot_p2_motor_feedback.py
  python3 draw/make_pics/plot_p2_motor_feedback.py <日志.csv> -o draw/pics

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

LOG_PATH = os.path.join("data_logger", "measurements", "p2_motor_feedback_log.csv")

C_TIME = "time_s"
C_TGT_POS = "target_joint_pos_rad"
C_TGT_VEL = "target_joint_vel_rad_s"
C_ENC_POS = "encoder_joint_pos_rad"
C_ENC_VEL = "encoder_joint_vel_rad_s"
C_RAW_JOINT_TAU = "raw_joint_torque_cmd_nm"
C_SAFE_JOINT_TAU = "safe_joint_torque_cmd_nm"
C_MOTOR_TAU = "motor_torque_nm"
C_MOTOR_CUR = "motor_current_a"
C_ENC_STATUS = "encoder_status"

C_MF_POS = "motor_folded_pos_rad"
C_MF_VEL = "motor_folded_vel_rad_s"
C_MF_TAU = "motor_folded_torque_nm"
C_MF_RES = "fold_vs_encoder_deg"
C_MF_VEL_RAW = "motor_folded_vel_raw_rad_s"
C_ENC_AGE = "encoder_age_ms"

REQUIRED = (C_TIME, C_TGT_POS, C_ENC_POS, C_MF_POS)

DEG_PER_RAD = 180.0 / math.pi
COMPARE_WARN_DEG = 3.0  # 与 C++ 侧 kCompareWarnDeg 保持一致

COLOR_CMD = "#1f77b4"
COLOR_MOTOR = "#d62728"
COLOR_ENC = "#2ca02c"
COLOR_RAW = "#ff7f0e"
COLOR_AUX = "#7f7f7f"

# 上位机（kingkong）独立录制的编码器数据，与程序自己读的编码器同色，只是来源不同。
COLOR_UPC = "#2ca02c"

UPC_GLOB_PREFIX = "readout-data-"
UPC_DEFAULT_FS = 1000.0      # 上位机采样率，网格搜索已确认为整数 1000 Hz
UPC_SEARCH_LO = 5.0          # offset 搜索下界（s）
UPC_SEARCH_HI = 30.0         # offset 搜索上界（s）


def load_log(path):
    """读取日志，返回 {列名: [值...]}。缺列记为空列表，绘图时自动跳过。"""
    with open(path, newline="") as handle:
        reader = csv.DictReader(handle)
        if not reader.fieldnames:
            raise ValueError(f"{path} 没有表头行")
        missing = [c for c in REQUIRED if c not in reader.fieldnames]
        if missing:
            raise ValueError(
                f"{path} 不是 p2_motor_feedback_test 的日志，缺少列："
                f"{', '.join(missing)}\n"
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
    """取一列；缺列或整列为 nan 时返回 None（编码器关闭时日志写 nan）。"""
    values = data.get(name) or []
    if not values:
        return None
    if all(isinstance(v, float) and math.isnan(v) for v in values):
        return None
    n = len(data[C_TIME])
    return values[:n]


def setup_font():
    """中文字体：本机只有 Noto Sans CJK JP 可用。"""
    matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK JP", "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False


def add_note(ax, text):
    ax.text(0.99, 0.02, text, transform=ax.transAxes, ha="right", va="bottom",
            fontsize=7, color="0.35")


# ---------------------------------------------------------------------------
# 上位机（kingkong）录制数据
#
# 压缩包里两个 Float32Array，都记的同一个 MPT 编码器：
#   *_角度_*.bin   原始角度，float32，单位 deg，值域 [0, 360)
#   *_速度_*.bin   其实是角度差分再除以约 6，与角度完全同源，不是独立测量 → 丢弃
#
# 两个必须处理的坑：
#   1. 值域是 [0,360)，跨零点会跳 ±360° → np.unwrap 解包
#   2. 上位机录制与程序启动不同步 → 网格搜索 (fs, offset) 做时间对齐
# ---------------------------------------------------------------------------

def find_upc_zip(repo_root):
    """在仓库根找最新的 readout-data-*.zip。"""
    import glob as _glob
    cands = sorted(_glob.glob(os.path.join(repo_root, UPC_GLOB_PREFIX + "*.zip")))
    return cands[-1] if cands else None


def _read_kingkong_floats(zf, name):
    import numpy as np
    return np.frombuffer(zf.read(name), dtype="<f4").astype(np.float64)


def load_upc(zip_path):
    """读取上位机压缩包，返回 (angle_deg_unwrapped, velocity_col_raw)。

    角度已 unwrap，可直接与程序的编码器列比较。
    """
    import zipfile
    with zipfile.ZipFile(zip_path) as zf:
        names = zf.namelist()
        angle_name = next((n for n in names if "角度" in n), None)
        vel_name = next((n for n in names if "速度" in n), None)
        if angle_name is None:
            raise ValueError(f"{zip_path} 里找不到「角度」数据文件")
        angle = _read_kingkong_floats(zf, angle_name)
        vel = _read_kingkong_floats(zf, vel_name) if vel_name else None

    if angle.size < 100:
        raise ValueError(f"{zip_path} 角度数据只有 {angle.size} 点，太少")
    import numpy as np
    unwrapped = np.rad2deg(np.unwrap(np.deg2rad(angle), discont=np.pi))
    return unwrapped, vel


def _sample_matrix(t_query, t_log, log_mat):
    """把日志的若干列按 t_query 线性插值；超出日志区间的点置 nan。"""
    import numpy as np
    out = np.empty((log_mat.shape[0], t_query.size))
    for r in range(log_mat.shape[0]):
        s = np.interp(t_query, t_log, log_mat[r])
        s[(t_query < t_log[0]) | (t_query > t_log[-1])] = np.nan
        out[r] = s
    return out


def _robust_score(resid):
    """去掉最差 5% 后的平均绝对误差，抗台阶污染。"""
    import numpy as np
    e = np.abs(resid)
    e = e[~np.isnan(e)]
    if e.size == 0:
        return float("inf")
    e.sort()
    return float(e[: max(1, int(0.95 * e.size))].mean())


def fit_upc_offset(upc_deg, t_log, folded_deg, fs=UPC_DEFAULT_FS,
                   lo=UPC_SEARCH_LO, hi=UPC_SEARCH_HI):
    """求上位机 → 程序时间轴的映射 t = i/fs - offset。

    fs 由网格搜索确定为 1000 Hz（该点误差显著最优），这里只搜 offset。
    目标函数用「去最差 5% 的平均绝对残差」，比中位数稳定、比均值抗台阶。
    """
    import numpy as np
    t_up = np.arange(upc_deg.size) / fs
    best = None
    off = lo
    while off <= hi + 1e-9:
        tt = t_up - off
        m = (tt >= t_log[0]) & (tt <= t_log[-1])
        if m.sum() > 1000:
            ref = np.interp(tt[m], t_log, folded_deg)
            sc = _robust_score(upc_deg[m] - ref)
            if best is None or sc < best[0]:
                best = (sc, off, m)
        off += 0.002
    if best is None:
        raise ValueError("上位机数据与日志没有重叠区间，无法对齐")
    return best[1], best[0]


def upc_series(zip_path, t_log, folded_deg, fs=UPC_DEFAULT_FS):
    """读上位机数据并对齐到程序时间轴。

    返回 dict：t / deg / vel_deg_s / offset / score / raw_deg
    其中 t 覆盖 [t_log[0], t_log[-1]]，与日志逐点同轴，可直接叠加。
    """
    import numpy as np
    raw_deg, _vel_col = load_upc(zip_path)
    offset, score = fit_upc_offset(raw_deg, t_log, folded_deg, fs=fs)
    t_up = np.arange(raw_deg.size) / fs - offset
    m = (t_up >= t_log[0]) & (t_up <= t_log[-1])
    out_t = t_up[m]
    out_deg = raw_deg[m]
    # 上位机「速度」列不可用（是角度差分 ÷6），速度一律自己差分。
    out_vel = np.gradient(out_deg, out_t) if out_t.size > 2 else np.zeros_like(out_deg)
    return {
        "t": out_t,
        "deg": out_deg,
        "vel_deg_s": out_vel,
        "raw_deg": raw_deg,
        "offset": offset,
        "fs": fs,
        "score": score,
        "zip": zip_path,
    }


def fmt_upc_note(upc):
    return (f"上位机对齐 offset = {upc['offset']:.3f} s"
            f"（fs = {upc['fs']:.1f} Hz）")


def plot_position(data, out_dir, upc=None):
    t = data[C_TIME]
    fig, (ax, ax_err) = plt.subplots(
        2, 1, figsize=(11.5, 7), sharex=True, gridspec_kw={"height_ratios": [3, 1]})

    tgt = series(data, C_TGT_POS)
    mfp = series(data, C_MF_POS)
    enc = series(data, C_ENC_POS)

    if tgt:
        ax.plot(t, [v * DEG_PER_RAD for v in tgt], color=COLOR_CMD, lw=1.6,
                label="目标 q_d (deg)")
    if mfp:
        ax.plot(t, [v * DEG_PER_RAD for v in mfp], color=COLOR_MOTOR, lw=1.2,
                label="电机折算 q (deg) —— 控制环反馈")
    if enc:
        ax.plot(t, [v * DEG_PER_RAD for v in enc], color=COLOR_ENC, lw=1.0,
                ls="--", alpha=0.85, label="编码器 q_enc (deg) —— 仅对照")
    if upc is not None:
        ax.plot(upc["t"], upc["deg"], color=COLOR_UPC, lw=1.0, ls="--", alpha=0.9,
                label="编码器 q_enc (deg) —— 上位机独立录制")
    ax.set_ylabel("关节位置 (deg)")
    ax.set_title("P2 纯电机端反馈闭环：位置跟踪（编码器不参与控制环）")
    ax.grid(True, alpha=0.3)

    if tgt and mfp:
        err = [(a - b) * DEG_PER_RAD for a, b in zip(tgt, mfp)]
        ax_err.plot(t, err, color=COLOR_MOTOR, lw=1.0, label="跟踪误差 q_d − q (deg)")
        peak = max(abs(v) for v in err)
        ax_err.axhline(0.0, color="0.6", lw=0.8)
        ax_err.axhline(peak, color=COLOR_MOTOR, lw=0.7, ls=":", alpha=0.7)
        ax_err.axhline(-peak, color=COLOR_MOTOR, lw=0.7, ls=":", alpha=0.7)
    notes = []
    if tgt and mfp:
        notes.append(f"峰值 |误差| = {peak:.3f} deg")
    if enc and mfp:
        diff = [(a - b) * DEG_PER_RAD for a, b in zip(enc, mfp)]
        ax_err.plot(t, diff, color=COLOR_ENC, lw=0.9, alpha=0.8,
                    label="编码器 − 电机折算 (deg)")
    if upc is not None and mfp:
        import numpy as np
        fold = np.array([v * DEG_PER_RAD for v in mfp])
        ref = np.interp(upc["t"], t, fold)
        ax_err.plot(upc["t"], upc["deg"] - ref, color=COLOR_UPC, lw=0.9, alpha=0.85,
                    label="上位机编码器 − 电机折算 (deg)")
        notes.append(fmt_upc_note(upc))
    ax_err.axhline(COMPARE_WARN_DEG, color=COLOR_RAW, lw=0.7, ls="--", alpha=0.6)
    ax_err.axhline(-COMPARE_WARN_DEG, color=COLOR_RAW, lw=0.7, ls="--", alpha=0.6)
    ax_err.set_xlabel("time (s)")
    ax_err.set_ylabel("误差 (deg)")
    ax_err.grid(True, alpha=0.3)
    if notes:
        add_note(ax_err, "   ".join(notes))

    for a in (ax, ax_err):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p2_mf_position.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_residual(data, out_dir):
    """残差 = 编码器 − 电机折算，就是 stick-slip 冻结的直接体现。"""
    t = data[C_TIME]
    fig, (ax, ax_age) = plt.subplots(
        2, 1, figsize=(11.5, 6), sharex=True, gridspec_kw={"height_ratios": [3, 1]})

    res = series(data, C_MF_RES)
    if res is None:
        enc = series(data, C_ENC_POS)
        mfp = series(data, C_MF_POS)
        if enc and mfp:
            res = [(a - b) * DEG_PER_RAD for a, b in zip(enc, mfp)]
    if res:
        ax.plot(t, res, color="#9467bd", lw=1.1, label="编码器 − 电机折算 (deg)")
        ax.axhline(0.0, color="0.6", lw=0.8)
        for y in (COMPARE_WARN_DEG, -COMPARE_WARN_DEG):
            ax.axhline(y, color=COLOR_RAW, lw=0.8, ls="--", alpha=0.7)
        big = [tt for tt, v in zip(t, res) if abs(v) > COMPARE_WARN_DEG]
        if big:
            ax.plot(big, [v for v in res if abs(v) > COMPARE_WARN_DEG], ".",
                    ms=2.5, color=COLOR_MOTOR,
                    label=f"|偏差| > {COMPARE_WARN_DEG:.0f}°（{len(big)} 点）")
        add_note(ax, f"峰值 |偏差| = {max(abs(v) for v in res):.3f} deg")
    else:
        ax.text(0.5, 0.5, "无残差数据", transform=ax.transAxes,
                ha="center", va="center", color="0.5")
    ax.set_ylabel("偏差 (deg)")
    ax.set_title("电机折算 vs 编码器：>10° 方波即复现 stick-slip 冻结事件")
    ax.grid(True, alpha=0.3)

    age = series(data, C_ENC_AGE)
    if age:
        ax_age.plot(t, age, color=COLOR_AUX, lw=0.9, label="编码器样点年龄 (ms)")
        ax_age.axhline(50.0, color=COLOR_RAW, lw=0.8, ls="--",
                       label="feedback_timeout_s = 50 ms")
    ax_age.set_xlabel("time (s)")
    ax_age.set_ylabel("age (ms)")
    ax_age.grid(True, alpha=0.3)

    for a in (ax, ax_age):
        if a.get_legend_handles_labels()[0]:
            a.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p2_mf_residual.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_velocity(data, out_dir, upc=None):
    t = data[C_TIME]
    fig, ax = plt.subplots(figsize=(11.5, 5))

    tgt = series(data, C_TGT_VEL)
    mfv = series(data, C_MF_VEL)
    raw = series(data, C_MF_VEL_RAW)
    encv = series(data, C_ENC_VEL)

    if tgt:
        ax.plot(t, [v * DEG_PER_RAD for v in tgt], color=COLOR_CMD, lw=1.5,
                label="目标 dq_d (deg/s)")
    if raw:
        ax.plot(t, [v * DEG_PER_RAD for v in raw], color="#c5b0d5", lw=0.7,
                alpha=0.8, label="电机折算 dq 原始 (deg/s)")
    if mfv:
        ax.plot(t, [v * DEG_PER_RAD for v in mfv], color=COLOR_MOTOR, lw=1.1,
                label="电机折算 dq (deg/s，滤波后) —— 控制环反馈")
    if encv:
        ax.plot(t, [v * DEG_PER_RAD for v in encv], color=COLOR_ENC, lw=1.0,
                ls="--", alpha=0.85, label="编码器 dq_enc (deg/s) —— 仅对照")
    if upc is not None:
        ax.plot(upc["t"], upc["vel_deg_s"], color=COLOR_UPC, lw=0.9, ls="--",
                alpha=0.9, label="编码器 dq_enc (deg/s) —— 上位机录制（角度差分）")
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.set_xlabel("time (s)")
    ax.set_ylabel("关节速度 (deg/s)")
    ax.set_title("速度反馈对比：电机端直接反馈 vs 编码器位置差分")
    ax.grid(True, alpha=0.3)
    if ax.get_legend_handles_labels()[0]:
        ax.legend(loc="best", fontsize=8)
    fig.tight_layout()
    path = os.path.join(out_dir, "p2_mf_velocity.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_torque(data, out_dir):
    t = data[C_TIME]
    fig, (ax_tau, ax_cur) = plt.subplots(2, 1, figsize=(11.5, 6.5), sharex=True)

    raw_j = series(data, C_RAW_JOINT_TAU)
    safe_j = series(data, C_SAFE_JOINT_TAU)
    mft = series(data, C_MF_TAU)
    if raw_j:
        ax_tau.plot(t, raw_j, color=COLOR_RAW, lw=1.0, alpha=0.85,
                    label="外环 PD 输出 (Nm)")
    if safe_j:
        ax_tau.plot(t, safe_j, color=COLOR_CMD, lw=1.4,
                    label="实际下发安全力矩 (Nm)")
    if mft:
        ax_tau.plot(t, mft, color=COLOR_MOTOR, lw=1.0, ls="--",
                    label="电机反馈折算力矩 (Nm)")
    ax_tau.set_ylabel("关节力矩 (Nm)")
    ax_tau.set_title("力矩链：指令 vs 电机反馈折算")
    ax_tau.grid(True, alpha=0.3)

    cur = series(data, C_MOTOR_CUR)
    mtau = series(data, C_MOTOR_TAU)
    if cur:
        ax_cur.plot(t, cur, color="#1f77b4", lw=1.0, label="电机反馈电流 (A)")
        add_note(ax_cur, f"峰值 |I| = {max(abs(v) for v in cur):.3f} A")
    if mtau:
        ax2 = ax_cur.twinx()
        ax2.plot(t, mtau, color=COLOR_MOTOR, lw=0.9, alpha=0.75,
                 label="电机反馈力矩 (Nm，输出端)")
        ax2.set_ylabel("电机反馈力矩 (Nm)")
        h1, l1 = ax_cur.get_legend_handles_labels()
        h2, l2 = ax2.get_legend_handles_labels()
        ax_cur.legend(h1 + h2, l1 + l2, loc="best", fontsize=8)
    ax_cur.set_xlabel("time (s)")
    ax_cur.set_ylabel("电流 (A)")
    ax_cur.grid(True, alpha=0.3)

    if ax_tau.get_legend_handles_labels()[0]:
        ax_tau.legend(loc="best", fontsize=8)
    if not ax_cur.get_legend_handles_labels()[0]:
        pass
    fig.tight_layout()
    path = os.path.join(out_dir, "p2_mf_torque.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_scatter(data, out_dir):
    """q_enc vs q_motor：理想是 45° 直线，开口的环 = 传动链回差。"""
    enc = series(data, C_ENC_POS)
    mfp = series(data, C_MF_POS)
    if not enc or not mfp:
        return None
    x = [v * DEG_PER_RAD for v in mfp]
    y = [v * DEG_PER_RAD for v in enc]
    n = min(len(x), len(y))
    x, y = x[:n], y[:n]

    fig, (ax, ax_res) = plt.subplots(1, 2, figsize=(12, 5.5))

    ax.plot(x, y, ".", ms=1.5, color=COLOR_CMD, alpha=0.35, label="样本轨迹")
    lo = min(min(x), min(y))
    hi = max(max(x), max(y))
    ax.plot([lo, hi], [lo, hi], color=COLOR_MOTOR, lw=1.0, ls="--",
            label="理想 45° 线（无回差）")
    ax.set_xlabel("电机折算 q (deg)")
    ax.set_ylabel("编码器 q_enc (deg)")
    ax.set_title("位置一致性散点（开口宽度 = 回差）")
    ax.grid(True, alpha=0.3)
    ax.legend(loc="best", fontsize=8)

    res = [b - a for a, b in zip(x, y)]
    ax_res.plot(x, res, ".", ms=1.5, color="#9467bd", alpha=0.35)
    ax_res.axhline(0.0, color="0.6", lw=0.8)
    ax_res.axhline(COMPARE_WARN_DEG, color=COLOR_RAW, lw=0.8, ls="--", alpha=0.7)
    ax_res.axhline(-COMPARE_WARN_DEG, color=COLOR_RAW, lw=0.8, ls="--", alpha=0.7)
    ax_res.set_xlabel("电机折算 q (deg)")
    ax_res.set_ylabel("编码器 − 电机折算 (deg)")
    ax_res.set_title("偏差 vs 位置")
    ax_res.grid(True, alpha=0.3)
    add_note(ax_res, f"峰值 |偏差| = {max(abs(v) for v in res):.3f} deg")

    fig.tight_layout()
    path = os.path.join(out_dir, "p2_mf_scatter.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def plot_tau_err(data, out_dir):
    fig, ax = plt.subplots(figsize=(7.5, 6))
    tgt = series(data, C_TGT_POS)
    mfp = series(data, C_MF_POS)
    tau = series(data, C_SAFE_JOINT_TAU)
    if not (tgt and mfp and tau):
        plt.close(fig)
        return None
    n = min(len(tgt), len(mfp), len(tau))
    err = [(tgt[i] - mfp[i]) * DEG_PER_RAD for i in range(n)]
    sc = ax.scatter(err, tau[:n], c=data[C_TIME][:n], s=2.0, cmap="viridis")
    cb = fig.colorbar(sc, ax=ax)
    cb.set_label("time (s)")
    ax.axhline(0.0, color="0.6", lw=0.8)
    ax.axvline(0.0, color="0.6", lw=0.8)
    ax.set_xlabel("跟踪误差 q_d − q (deg)")
    ax.set_ylabel("下发关节力矩 (Nm)")
    ax.set_title("力矩 — 误差相图（斜率即等效刚度）")
    ax.grid(True, alpha=0.3)
    fig.tight_layout()
    path = os.path.join(out_dir, "p2_mf_tau_err.png")
    fig.savefig(path, dpi=120)
    plt.close(fig)
    return path


def summarize(data):
    t = data[C_TIME]
    lines = [f"样本数 {len(t)}，时长 {t[-1] - t[0]:.3f} s"]

    tgt = series(data, C_TGT_POS)
    mfp = series(data, C_MF_POS)
    enc = series(data, C_ENC_POS)

    if mfp:
        deg = [v * DEG_PER_RAD for v in mfp]
        lines.append(f"电机折算位置范围：{min(deg):.3f}°~{max(deg):.3f}°"
                     f"（位移 {max(deg) - min(deg):.3f}°）")
    if enc:
        deg = [v * DEG_PER_RAD for v in enc]
        lines.append(f"编码器位置范围：{min(deg):.3f}°~{max(deg):.3f}°"
                     f"（位移 {max(deg) - min(deg):.3f}°）")
    if tgt and mfp:
        err = [(a - b) * DEG_PER_RAD for a, b in zip(tgt, mfp)]
        lines.append(f"跟踪误差（电机折算）：峰值 {max(abs(v) for v in err):.3f} deg，"
                     f"均值 {sum(err) / len(err):+.3f} deg")
    if tgt and enc:
        err = [(a - b) * DEG_PER_RAD for a, b in zip(tgt, enc)]
        lines.append(f"跟踪误差（编码器）：  峰值 {max(abs(v) for v in err):.3f} deg，"
                     f"均值 {sum(err) / len(err):+.3f} deg")

    res = series(data, C_MF_RES)
    if res is None and enc and mfp:
        res = [(a - b) * DEG_PER_RAD for a, b in zip(enc, mfp)]
    if res:
        big = sum(1 for v in res if abs(v) > COMPARE_WARN_DEG)
        lines.append(f"编码器−电机折算 偏差：峰值 {max(abs(v) for v in res):.3f} deg，"
                     f"> {COMPARE_WARN_DEG:.0f}° 的点 {big} / {len(res)}"
                     f"（{100.0 * big / len(res):.1f}%）")

    tau = series(data, C_SAFE_JOINT_TAU)
    if tau:
        lines.append(f"下发关节力矩：峰值 {max(abs(v) for v in tau):.3f} Nm")
    mtau = series(data, C_MOTOR_TAU)
    if mtau:
        lines.append(f"电机反馈力矩：峰值 {max(abs(v) for v in mtau):.3f} Nm")
    cur = series(data, C_MOTOR_CUR)
    if cur:
        lines.append(f"电机反馈电流：峰值 {max(abs(v) for v in cur):.3f} A")
    status = series(data, C_ENC_STATUS)
    if status:
        bad = sum(1 for s in status if s != 0)
        lines.append(f"编码器状态非 0 的样本：{bad}")

    # 结论提示：残差是否出现 >10° 的方波，直接对应 stick-slip 是否复现。
    if res:
        if max(abs(v) for v in res) > 8.0:
            lines.append("判定：残差出现 >8° 台阶 → 编码器与电机折算明显脱钩，"
                         "stick-slip 在机械侧仍然存在")
        elif max(abs(v) for v in res) > COMPARE_WARN_DEG:
            lines.append("判定：残差仅 3~8° → 主要是回差，未见大幅 stick-slip")
        else:
            lines.append("判定：残差 <3° → 两路反馈一致，未见 stick-slip")
    return lines


def main() -> int:
    setup_font()
    parser = argparse.ArgumentParser(
        description="绘制 P2 纯电机端反馈闭环日志")
    parser.add_argument("log", nargs="?", default=None,
                        help=f"日志路径；缺省取 {LOG_PATH}")
    parser.add_argument("-o", "--output-dir", default=None,
                        help="输出图片目录（默认 draw/pics）")
    parser.add_argument("--upc", default=None,
                        help="上位机（kingkong）录制的 readout-data-*.zip；"
                             "缺省时自动在仓库根找最新的一个，加上就把上位机"
                             "编码器曲线叠到位置/速度图上")
    parser.add_argument("--no-upc", action="store_true",
                        help="不叠加任何上位机数据")
    args = parser.parse_args()

    here = os.path.dirname(os.path.abspath(__file__))
    repo_root = os.path.dirname(os.path.dirname(here))
    path = args.log or os.path.join(repo_root, LOG_PATH)

    if not os.path.isfile(path):
        print(f"[错误] 找不到日志 {path}\n"
              f"       请先运行 build/p2_motor_feedback_test --execute 生成日志。",
              file=sys.stderr)
        return 1

    out_dir = args.output_dir or os.path.join(os.path.dirname(here), "pics")
    os.makedirs(out_dir, exist_ok=True)

    try:
        data = load_log(path)
    except ValueError as exc:
        print(f"[错误] {exc}", file=sys.stderr)
        return 1

    if not data[C_TIME]:
        print(f"[警告] {path} 只有表头、没有数据行"
              f"（常见于 CAN 打开失败或自检未通过），不绘图。", file=sys.stderr)
        return 1

    upc = None
    zip_path = None
    if not args.no_upc:
        zip_path = args.upc or find_upc_zip(repo_root)
    if args.upc and not args.no_upc and not os.path.isfile(args.upc):
        print(f"[警告] 找不到上位机数据 {args.upc}，跳过编码器叠加", file=sys.stderr)
        zip_path = None
    if zip_path:
        try:
            fold_deg = [v * DEG_PER_RAD for v in data[C_MF_POS]]
            upc = upc_series(zip_path, data[C_TIME], fold_deg)
            res_txt = ""
            mfp = series(data, C_MF_POS)
            if mfp:
                import numpy as np
                ref = np.interp(upc["t"], data[C_TIME],
                                np.array([v * DEG_PER_RAD for v in mfp]))
                d = upc["deg"] - ref
                res_txt = f"，与电机折算残差中位 {np.median(d):+.3f}°（峰 {d.min():+.3f}° ~ {d.max():+.3f}°）"
            print(f"[信息] 上位机数据 {os.path.basename(zip_path)}")
            print(f"       位置范围 {upc['deg'].min():.3f}° ~ {upc['deg'].max():.3f}°")
            print(f"       {fmt_upc_note(upc)}{res_txt}")
        except Exception as exc:  # noqa: BLE001 - 叠加失败不应影响主流程
            print(f"[警告] 上位机数据处理失败：{exc}", file=sys.stderr)
            upc = None

    outputs = [
        plot_position(data, out_dir, upc),
        plot_residual(data, out_dir),
        plot_velocity(data, out_dir, upc),
        plot_torque(data, out_dir),
        plot_scatter(data, out_dir),
        plot_tau_err(data, out_dir),
    ]
    outputs = [p for p in outputs if p]

    print(f"[信息] {path}")
    for line in summarize(data):
        print(f"       {line}")
    if upc is not None:
        print(f"       [上位机] 位置范围 {upc['deg'].min():.3f}° ~ "
              f"{upc['deg'].max():.3f}°，{fmt_upc_note(upc)}")
    print(f"[信息] 已输出 {len(outputs)} 张图到 {out_dir}")
    for item in outputs:
        print(f"       {item}")
    return 0


if __name__ == "__main__":
    sys.exit(main())