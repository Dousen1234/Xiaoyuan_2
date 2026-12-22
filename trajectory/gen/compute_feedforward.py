#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""关节端重力 / 库仑摩擦 / 粘滞系数 辨识 + 前馈力计算

输入：tools/leg/p_joint_mit_test_P1.cpp（或 _P2.cpp）跑 trajectory/gen/gen_friction_traj_P1.py
      （或 _P2.py）生成的辨识轨迹后写出的日志
      data_logger/measurements/p_joint_mit_test_log_P1.csv（或 _P2.csv）

输出：G(q) = A*cos(q) + B*sin(q) + C       重力/负载力矩
      Fc0                                库仑摩擦
      b                                  粘滞系数
      以及给定点到点轨迹下的常数前馈建议值

为什么不能对逐样点做最小二乘
--------------------------
辨识轨迹在低速巡航段存在 4~5 Hz 极限环（stick-slip），
编码器速度纹波约占均值的 38%，力矩纹波约占 24%。
逐样点回归会被纹波主导：
  - 逐 8 deg 箱回归            -> b = -6.67 (std 6.6)
  - 逐样点全局加 J*a           -> b = -1.76 ~ +0.19, J = -9.2（无物理意义）
但纹波在窗口内均值为 0，所以「平台均值 / 分箱均值」天然免疫。

    T = G(q) + Fc0*sgn(v) + b*v          (前馈为 0 时 T 就是 PD 输出)

辨识流程（交替迭代，实测 1 步收敛）
--------------------------------
1. 按 abs(vd) 切常值速度平台，只取 n>=100 的长运动平台
2. 取 |vd|>0.05 的运动样点，按 5 deg 分箱，同箱内上下行配对：
       G(q) = ((T_up - b*v_up) + (T_dn - b*v_dn)) / 2
3. 用 2 的 G 拟合 A*cos+B*sin+C（箱加权）
4. 用长平台的均值重拟合 Fc0 与 b（平台加权）
5. 回到 2，直到收敛

用法
----
  python3 trajectory/gen/compute_feedforward.py                         # 缺省日志（P1）+ kp=320
  python3 trajectory/gen/compute_feedforward.py <log.csv>
  python3 trajectory/gen/compute_feedforward.py data_logger/measurements/p_joint_mit_test_log_P2.csv
  python3 trajectory/gen/compute_feedforward.py <log.csv> --kp 320 --kscale 1.0
  python3 trajectory/gen/compute_feedforward.py <log.csv> --tune 0,60,3.0   # 起终点(deg),时长(s)
  python3 trajectory/gen/compute_feedforward.py <log.csv> --tune 0,60,3.0 --tune -30,30,4.0
  python3 trajectory/gen/compute_feedforward.py <log.csv> --json out.json

注意 --kp / --kscale 只影响诊断打印（用日志里的力矩列反算 PD 校验用），
不影响 Fc0 / b / G 的拟合（拟合直接用日志的 raw_joint_torque_cmd_nm 列）。
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import os
import sys

DEG = 180.0 / math.pi

LOG_DEFAULT = os.path.join("data_logger", "measurements", "p_joint_mit_test_log_P1.csv")

# ---- 平台切分 ----
VD_PLATEAU_TOL = 1e-9     # vd 是严格常值，用它精确切平台
PLATEAU_TRIM_S = 0.10     # 每个平台两端各剔除的加减速过渡
PLATEAU_MIN_SAMPLES = 100  # 只保留长平台（短的是连续变速段被切成 len==1）

# ---- 运动样点 / 分箱 ----
MOTION_VD = 0.05          # |vd| > 此值算运动样点
BIN_DEG = 5.0
BIN_MIN_EACH_DIR = 40     # 每个箱上行、下行各需的最少样点数
DIR_V_EPS = 0.03          # 上行 / 下行判定（编码器速度）

# ---- 交替迭代 ----
B_SEED = 3.6
ITER_MAX = 20
ITER_TOL = 1e-6


# --------------------------------------------------------------------------
# 小规模线性最小二乘（<=3 未知数，纯 Python，无第三方依赖）
# --------------------------------------------------------------------------
def solve_weighted(mat, y, w):
    """加权最小二乘 x = argmin sum w_i (y_i - mat_i . x)^2（带部分主元高斯消元）"""
    n = len(mat)
    k = len(mat[0])
    ata = [[sum(w[t] * mat[t][i] * mat[t][j] for t in range(n)) for j in range(k)]
           for i in range(k)]
    atb = [sum(w[t] * mat[t][i] * y[t] for t in range(n)) for i in range(k)]

    for i in range(k):
        p = max(range(i, k), key=lambda t: abs(ata[t][i]))
        if abs(ata[p][i]) < 1e-15:
            return None
        ata[i], ata[p] = ata[p], ata[i]
        atb[i], atb[p] = atb[p], atb[i]
        for r in range(i + 1, k):
            f = ata[r][i] / ata[i][i]
            for c in range(i, k):
                ata[r][c] -= f * ata[i][c]
            atb[r] -= f * atb[i]

    x = [0.0] * k
    for i in reversed(range(k)):
        x[i] = (atb[i] - sum(ata[i][j] * x[j] for j in range(i + 1, k))) / ata[i][i]
    return x


def weighted_rms(res, w):
    sw = sum(w)
    if sw <= 0:
        return float("nan")
    return math.sqrt(sum(wi * ri * ri for wi, ri in zip(w, res)) / sw)


def mean(xs):
    return sum(xs) / len(xs) if xs else float("nan")


# --------------------------------------------------------------------------
# 日志读取
# --------------------------------------------------------------------------
REQUIRED = (
    "time_s",
    "target_joint_pos_rad",
    "target_joint_vel_rad_s",
    "encoder_joint_pos_rad",
    "encoder_joint_vel_rad_s",
    "raw_joint_torque_cmd_nm",
)


def load_log(path):
    if not os.path.isfile(path):
        raise SystemExit("日志不存在: %s" % path)
    with open(path, newline="") as f:
        rdr = csv.DictReader(f)
        missing = [c for c in REQUIRED if c not in (rdr.fieldnames or [])]
        if missing:
            raise SystemExit("日志缺少列: %s\n实际列: %s"
                             % (", ".join(missing), ", ".join(rdr.fieldnames or [])))
        rows = []
        for r in rdr:
            try:
                rows.append({
                    "t": float(r["time_s"]),
                    "qd": float(r["target_joint_pos_rad"]),
                    "vd": float(r["target_joint_vel_rad_s"]),
                    "q": float(r["encoder_joint_pos_rad"]),
                    "v": float(r["encoder_joint_vel_rad_s"]),
                    "T": float(r["raw_joint_torque_cmd_nm"]),
                })
            except (ValueError, KeyError):
                continue
    if len(rows) < 100:
        raise SystemExit("日志有效行数太少: %d" % len(rows))
    return rows


# --------------------------------------------------------------------------
# 平台切分
# --------------------------------------------------------------------------
def find_plateaus(rows, dt):
    trim = int(round(PLATEAU_TRIM_S / dt))
    segs = []
    n = len(rows)
    i = 0
    while i < n:
        j = i
        while j + 1 < n and abs(rows[j + 1]["vd"] - rows[i]["vd"]) < VD_PLATEAU_TOL:
            j += 1
        if abs(rows[i]["vd"]) > 0.0 and (j - i + 1) - 2 * trim >= PLATEAU_MIN_SAMPLES:
            segs.append((i + trim, j - trim))
        i = j + 1
    return segs


def plateau_summary(rows, segs):
    out = []
    for i0, i1 in segs:
        s = rows[i0:i1 + 1]
        out.append({
            "i0": i0,
            "i1": i1,
            "n": len(s),
            "t0": s[0]["t"],
            "t1": s[-1]["t"],
            "vd": s[0]["vd"],
            "q_min": min(r["q"] for r in s),
            "q_max": max(r["q"] for r in s),
            "q_mean": mean([r["q"] for r in s]),
            "v_mean": mean([r["v"] for r in s]),
            "T_mean": mean([r["T"] for r in s]),
        })
    return out


# --------------------------------------------------------------------------
# 5 deg 分箱 + 上下行配对
# --------------------------------------------------------------------------
def build_bins(rows, b):
    """返回每箱 [(q_center_rad, G_est, weight, v_up, v_dn, Fc_eff_raw)]"""
    motion = [r for r in rows if abs(r["vd"]) > MOTION_VD]
    if not motion:
        raise SystemExit("日志里没有 |target_joint_vel| > %.2f 的运动样点" % MOTION_VD)

    qmin = min(r["q"] for r in motion) * DEG
    qmax = max(r["q"] for r in motion) * DEG
    lo = int(math.floor(qmin / BIN_DEG)) * BIN_DEG
    hi = int(math.ceil(qmax / BIN_DEG)) * BIN_DEG

    bins = []
    qb = lo
    while qb < hi:
        up = [r for r in motion if qb <= r["q"] * DEG < qb + BIN_DEG and r["v"] > DIR_V_EPS]
        dn = [r for r in motion if qb <= r["q"] * DEG < qb + BIN_DEG and r["v"] < -DIR_V_EPS]
        if len(up) >= BIN_MIN_EACH_DIR and len(dn) >= BIN_MIN_EACH_DIR:
            v_up, T_up = mean([r["v"] for r in up]), mean([r["T"] for r in up])
            v_dn, T_dn = mean([r["v"] for r in dn]), mean([r["T"] for r in dn])
            g = ((T_up - b * v_up) + (T_dn - b * v_dn)) / 2.0
            bins.append({
                "q": (qb + BIN_DEG / 2.0) / DEG,
                "q_label": qb,
                "G": g,
                "w": len(up) + len(dn),
                "v_up": v_up,
                "v_dn": v_dn,
                "Fc_raw": (T_up - T_dn) / 2.0,
            })
        qb += BIN_DEG
    return bins


def fit_gravity(bins):
    mat = [[math.cos(b["q"]), math.sin(b["q"]), 1.0] for b in bins]
    y = [b["G"] for b in bins]
    w = [b["w"] for b in bins]
    x = solve_weighted(mat, y, w)
    if x is None:
        raise SystemExit("重力模型拟合失败（分箱退化）")
    res = [yi - sum(mat[i][k] * x[k] for k in range(3)) for i, yi in enumerate(y)]
    return x, weighted_rms(res, w), res


def fit_friction(plats, gfun, b_seed):
    """T_mean - <G(q)> = Fc*sgn(v) + b*v"""
    mat, y, w, aux = [], [], [], []
    for p in plats:
        gbar = gfun(p["q_mean"])
        mat.append([1.0 if p["v_mean"] > 0 else -1.0, p["v_mean"]])
        y.append(p["T_mean"] - gbar)
        w.append(p["n"])
        aux.append(p)
    x = solve_weighted(mat, y, w)
    if x is None:
        return None, None
    res = [yi - (mat[i][0] * x[0] + mat[i][1] * x[1]) for i, yi in enumerate(y)]
    return x, weighted_rms(res, w)


def fit_residual_with_g(rows, gcoef):
    motion = [r for r in rows if abs(r["vd"]) > MOTION_VD]
    A, B, C = gcoef

    def gfun(qr):
        return A * math.cos(qr) + B * math.sin(qr) + C

    mat, y = [], []
    for r in motion:
        mat.append([1.0 if r["v"] > 0 else -1.0, r["v"]])
        y.append(r["T"] - gfun(r["q"]))
    w = [1.0] * len(y)
    x = solve_weighted(mat, y, w)
    res = [yi - (mat[i][0] * x[0] + mat[i][1] * x[1]) for i, yi in enumerate(y)]
    return x, weighted_rms(res, w), res, motion


# --------------------------------------------------------------------------
# 点到点五次多项式前馈仿真
# --------------------------------------------------------------------------
def quintic_traj(q0, q1, dur, dt=0.001):
    n = max(2, int(round(dur / dt)))
    out = []
    for i in range(n + 1):
        s = i / n
        s3, s4, s5 = s ** 3, s ** 4, s ** 5
        pos = q0 + (q1 - q0) * (10 * s3 - 15 * s4 + 6 * s5)
        vel = (q1 - q0) * (30 * s * s - 60 * s3 + 30 * s4) / dur
        out.append((i * dt, pos, vel))
    return out


def simulate_constant(traj, model, kp=320.0):
    """把理想前馈 tau_ff(q,v) 与「只填一个常数」做对比。

    注意：这里 rms0 是「理想前馈本身」的均方根（等价于前馈=0 时 PD 必须自己
    产生这么多力矩），rms1 是扣掉最优常数后的残余（= tau 的标准差）。
    两者都用 kp 折算成等效 PD 位置误差，方便直观看效果。
    """
    A, B, C, Fc0, b = model

    def tau(q, v):
        sgn = 1.0 if v > 1e-9 else (-1.0 if v < -1e-9 else 0.0)
        return A * math.cos(q) + B * math.sin(q) + C + Fc0 * sgn + b * v

    taus = [tau(q, v) for _, q, v in traj]
    avg = mean(taus)
    rms0 = math.sqrt(mean([x * x for x in taus]))
    resid = [x - avg for x in taus]
    rms1 = math.sqrt(mean([x * x for x in resid]))
    return {
        "tau": taus,
        "mean": avg,
        "min": min(taus),
        "max": max(taus),
        "rms0": rms0,
        "rms1": rms1,
        "impr": (rms0 - rms1) / rms0 * 100.0 if rms0 > 0 else 0.0,
        "err0_deg": rms0 / kp * DEG,
        "err1_deg": rms1 / kp * DEG,
        "maxres_nm": max(abs(x) for x in resid),
        "maxres_deg": max(abs(x) for x in resid) / kp * DEG,
    }


# --------------------------------------------------------------------------
# 主流程
# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(
        description="辨识关节端 G(q)/Fc0/b 并给出常数前馈建议",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("log", nargs="?", default=LOG_DEFAULT, help="日志 csv 路径")
    ap.add_argument("--kp", type=float, default=320.0, help="PD 比例增益（仅用于校验）")
    ap.add_argument("--kd", type=float, default=15.0, help="PD 微分增益（仅用于校验）")
    ap.add_argument("--tune", action="append", default=None, metavar="Q0,Q1,T",
                    help="点到点轨迹 起点deg,终点deg,时长s；可重复")
    ap.add_argument("--json", default=None, help="把结果写成 json")
    args = ap.parse_args(argv)

    if not args.tune:
        args.tune = ["0,60,3.0"]

    rows = load_log(args.log)
    ts = [r["t"] for r in rows]
    dt = mean([ts[i + 1] - ts[i] for i in range(len(ts) - 1)])
    dur = ts[-1] - ts[0]

    print("=" * 78)
    print("日志 %s" % args.log)
    print("  %d 样点   时长 %.3f s   dt 均值 %.4f ms" % (len(rows), dur, dt * 1000))
    print("  关节位置 %.3f .. %.3f deg   跨度 %.3f deg"
          % (min(r["q"] for r in rows) * DEG, max(r["q"] for r in rows) * DEG,
             (max(r["q"] for r in rows) - min(r["q"] for r in rows)) * DEG))

    # ---- PD 律校验：证明前馈为 0 ----
    kp, kd = args.kp, args.kd
    res_pd = [r["T"] - (kp * (r["qd"] - r["q"]) + kd * (r["vd"] - r["v"])) for r in rows]
    rms_pd = math.sqrt(mean([x * x for x in res_pd]))
    print("\n[PD 律校验] T ?= kp*(qd-q) + kd*(vd-v)   (kp=%.0f, kd=%.0f)" % (kp, kd))
    print("  残差 rms = %.6f Nm   max|res| = %.6f Nm" % (rms_pd, max(abs(x) for x in res_pd)))
    if rms_pd < 1e-3:
        print("  => 日志力矩列就是纯 PD 输出，feedforward_joint_nm 确认为 0")
    else:
        print("  => 残差偏大：kp/kd 不匹配，或前馈不为 0。用 --kp/--kd 指定实际值")

    # ---- 平台 ----
    segs = find_plateaus(rows, dt)
    plats = plateau_summary(rows, segs)
    print("\n[常值速度长平台] %d 个（n>=%d，两端各 trim %.2f s）"
          % (len(plats), PLATEAU_MIN_SAMPLES, PLATEAU_TRIM_S))
    if len(plats) < 3:
        raise SystemExit("长平台太少（%d 个），无法辨识 b。"
                         "请确认跑的是 gen_friction_traj_<关节>.py 生成的轨迹"
                         % len(plats))
    print("  %18s %8s %8s %9s %16s %9s"
          % ("t0~t1 [s]", "n", "vd", "v_enc", "q [deg]", "T [Nm]"))
    for p in plats:
        print("  %8.2f~%8.2f %8d %+8.4f %+9.4f %7.1f..%7.1f %+9.4f"
              % (p["t0"], p["t1"], p["n"], p["vd"], p["v_mean"],
                 p["q_min"] * DEG, p["q_max"] * DEG, p["T_mean"]))

    # ---- 交替迭代 ----
    b = B_SEED
    gcoef = None
    prev = None
    print("\n[交替迭代] 种子 b=%.3f" % b)
    for it in range(ITER_MAX):
        bins = build_bins(rows, b)
        if len(bins) < 4:
            raise SystemExit("有效分箱只有 %d 个，无法辨识 G(q)" % len(bins))
        gcoef, rms_g, _ = fit_gravity(bins)

        def gfun(qr, _c=gcoef):
            return _c[0] * math.cos(qr) + _c[1] * math.sin(qr) + _c[2]

        xf, rms_f = fit_friction(plats, gfun, b)
        if xf is None:
            raise SystemExit("Fc/b 拟合失败")
        fc, b_new = xf
        print("  iter%d: A=%+.6f B=%+.6f C=%+.6f | Fc=%+.4f b=%+.4f | "
              "rms_G=%.4f rms_F=%.4f bins=%d"
              % (it, gcoef[0], gcoef[1], gcoef[2], fc, b_new, rms_g, rms_f, len(bins)))
        if prev is not None and abs(b_new - b) < ITER_TOL and abs(fc - prev) < ITER_TOL:
            b = b_new
            break
        prev, b = fc, b_new
    fc0 = fc

    A, B, C = gcoef

    def gfun(qr):
        return A * math.cos(qr) + B * math.sin(qr) + C

    # 迭代收敛后再算一遍最终统计量
    bins = build_bins(rows, b)
    gcoef, rms_g, _ = fit_gravity(bins)
    A, B, C = gcoef
    xf, rms_f = fit_friction(plats, gfun, b)
    fc0, b = xf

    print("\n" + "=" * 78)
    print("辨识结果")
    print("=" * 78)
    print("  G(q) = %+.4f*cos(q) %+.4f*sin(q) %+.4f    [Nm]" % (A, B, C))
    print("  Fc0  = %+.4f Nm        （库仑摩擦）" % fc0)
    print("  b    = %+.4f Nm*s/rad  （粘滞系数）" % b)
    print("  拟合残差 rms: G 模型 %.4f Nm（%d 箱加权）/ Fc,b %.4f Nm（%d 平台加权）"
          % (rms_g, len(bins), rms_f, len(plats)))
    print("\n  G(q) 抽样:")
    print("  %10s %10s   %10s %10s" % ("q [deg]", "G [Nm]", "q [deg]", "G [Nm]"))
    samp = [-72, -60, -40, -20, 0, 20, 40, 60, 72]
    for i in range(0, len(samp), 2):
        a = samp[i]
        s = "  %+10.1f %+10.4f" % (a, gfun(a / DEG))
        if i + 1 < len(samp):
            s += "   %+10.1f %+10.4f" % (samp[i + 1], gfun(samp[i + 1] / DEG))
        print(s)

    print("\n  逐 %.0f deg 箱 Fc_eff 明细（corr 列 = 扣掉 b*v 后的纯库仑项）:" % BIN_DEG)
    print("  %10s %7s %9s %9s %12s %12s"
          % ("q_center", "n", "v_up", "v_dn", "Fc_raw", "Fc_corr"))
    fcs = []
    fc_corrs = []
    for bn in bins:
        v_mid = (bn["v_up"] - bn["v_dn"]) / 2.0
        fcc = bn["Fc_raw"] - b * v_mid
        fcs.append(bn["Fc_raw"])
        fc_corrs.append(fcc)
        print("  %+10.1f %7d %+9.4f %+9.4f %+12.4f %+12.4f"
              % (bn["q"] * DEG, bn["w"], bn["v_up"], bn["v_dn"], bn["Fc_raw"], fcc))
    print("  Fc_raw : 均值 %.4f  min %.4f  max %.4f  极差 %.4f (%.1f%%)"
          % (mean(fcs), min(fcs), max(fcs), max(fcs) - min(fcs),
             (max(fcs) - min(fcs)) / mean(fcs) * 100.0))
    print("  Fc_corr: 均值 %.4f  min %.4f  max %.4f  极差 %.4f (%.1f%%)"
          % (mean(fc_corrs), min(fc_corrs), max(fc_corrs),
             max(fc_corrs) - min(fc_corrs),
             (max(fc_corrs) - min(fc_corrs)) / mean(fc_corrs) * 100.0))
    print("  => 极差越小说明 Fc0 越能用一个常数代表" )

    # ---- 逐样点残差诊断 ----
    xm, rms_m, res_m, motion = fit_residual_with_g(rows, gcoef)
    print("\n  逐样点重构残差（用于说明极限环地板，不代表模型好坏）:")
    print("    n=%d  rms=%.4f Nm  mean=%+.4f Nm  max|.|=%.4f Nm"
          % (len(motion), rms_m, mean(res_m), max(abs(x) for x in res_m)))
    print("    按 |v| 分组（meanRes 应接近 0，否则 b 有系统偏差）:")
    edges = [(0.05, 0.08), (0.08, 0.11), (0.11, 0.14), (0.14, 0.18),
             (0.18, 0.22), (0.22, 0.30)]
    for lo, hi in edges:
        idx = [i for i, r in enumerate(motion) if lo <= abs(r["v"]) < hi]
        if not idx:
            continue
        rr = [res_m[i] for i in idx]
        print("      |v| in [%.2f,%.2f)  n=%5d  meanRes=%+.4f  rms=%.4f"
              % (lo, hi, len(idx), mean(rr),
                 math.sqrt(mean([x * x for x in rr]))))

    # ---- 点到点常数前馈仿真 ----
    model = (A, B, C, fc0, b)
    print("\n" + "=" * 78)
    print("常数前馈仿真（五次多项式点到点）")
    print("=" * 78)
    print("  说明：feedforward_joint_nm 是纯常数，只能填一个 Nm 值；")
    print("        理想前馈 tau_ff(q,v) = G(q) + Fc0*sgn(v) + b*v 随位置/方向变，")
    print("        下面『建议常数』= 该轨迹上 tau_ff 的时间平均（最小化残余 rms）。")
    print("  等效误差 = 残余力矩 / kp，即 PD 需要额外走多少位置误差才能补上。")
    tune_out = []
    for spec in args.tune:
        parts = spec.split(",")
        if len(parts) != 3:
            raise SystemExit("--tune 格式应为 q0,q1,T  (如 0,60,3.0)")
        q0, q1, T = float(parts[0]) / DEG, float(parts[1]) / DEG, float(parts[2])
        traj = quintic_traj(q0, q1, T)
        sim = simulate_constant(traj, model, kp)
        print("\n  --- %+.1f deg -> %+.1f deg, 时长 %.2f s (五次多项式) ---"
              % (q0 * DEG, q1 * DEG, T))
        print("    tau_ff 理想: 平均 %+.4f   范围 %+.4f .. %+.4f   rms %.4f  Nm"
              % (sim["mean"], sim["min"], sim["max"], sim["rms0"]))
        print("    前馈=0 时 PD 需自行产生 rms %.4f Nm  -> 等效误差 %.3f deg"
              % (sim["rms0"], sim["err0_deg"]))
        print("    >>> 建议填 feedforward_joint_nm = %+.3f Nm <<<" % sim["mean"])
        print("    填后残余: rms %.4f Nm (等效误差 %.3f deg)  max %.4f Nm (%.3f deg)"
              % (sim["rms1"], sim["err1_deg"], sim["maxres_nm"], sim["maxres_deg"]))
        print("    改善 %.1f%%   （残余主要是 Fc0*sgn(v) 在起终点翻向造成，常数补不掉）"
              % sim["impr"])
        if sim["rms1"] > 1e-9 and sim["maxres_nm"] > 1.6 * sim["rms1"]:
            print("    [!] 起终点 v=0 处 tau_ff 会翻转约 2*Fc0 = %.2f Nm，"
                  "是常数前馈的硬缺口，仅靠 PD 吸收" % (2.0 * model[3]))
        print("    采样点:")
        print("    %8s %10s %10s %12s %12s"
              % ("t [s]", "q [deg]", "v [rad/s]", "tau_ff [Nm]", "偏差 [Nm]"))
        n = len(traj) - 1
        step = max(1, n // 10)
        for i in range(0, n + 1, step):
            t, q, v = traj[i]
            print("    %8.3f %+10.2f %+10.4f %+12.4f %+12.4f"
                  % (t, q * DEG, v, sim["tau"][i], sim["tau"][i] - sim["mean"]))
        tune_out.append({
            "q0_deg": q0 * DEG, "q1_deg": q1 * DEG, "dur_s": T,
            "ff_mean_nm": sim["mean"], "ff_min_nm": sim["min"],
            "ff_max_nm": sim["max"], "tau_rms_nm": sim["rms0"],
            "residual_rms_nm": sim["rms1"], "improve_pct": sim["impr"],
            "err0_deg": sim["err0_deg"], "err1_deg": sim["err1_deg"],
            "maxres_nm": sim["maxres_nm"], "maxres_deg": sim["maxres_deg"],
        })

    if len(tune_out) > 1:
        print("\n" + "-" * 78)
        print("  %22s %10s %10s %10s %9s" %
              ("轨迹", "建议常数", "残余rms", "等效误差", "改善"))
        for r in tune_out:
            print("  %+7.1f -> %+7.1f /%.1fs %+10.3f %10.4f %9.3f° %8.1f%%"
                  % (r["q0_deg"], r["q1_deg"], r["dur_s"], r["ff_mean_nm"],
                     r["residual_rms_nm"], r["err1_deg"], r["improve_pct"]))
        print("-" * 78)

    result = {
        "log": args.log,
        "samples": len(rows),
        "duration_s": dur,
        "dt_s": dt,
        "pd_check_rms_nm": rms_pd,
        "gravity": {"A": A, "B": B, "C": C,
                    "G_deg_nm": {str(q): gfun(q / DEG) for q in samp}},
        "coulomb_nm": fc0,
        "viscous_nm_s_per_rad": b,
        "rms_G_nm": rms_g,
        "rms_F_nm": rms_f,
        "bins": len(bins),
        "plateaus": len(plats),
        "Fc_eff_raw": {"mean": mean(fcs), "min": min(fcs), "max": max(fcs)},
        "sample_residual_rms_nm": rms_m,
        "tune": tune_out,
    }
    if args.json:
        with open(args.json, "w") as f:
            json.dump(result, f, indent=2, ensure_ascii=False)
        print("\n结果已写入 %s" % args.json)

    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except BrokenPipeError:
        sys.exit(0)