#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""关节端重力 / 库仑摩擦 / 粘滞系数 辨识轨迹生成器

给 tools/leg/p_joint_mit_test 使用：直接覆盖写它读取的那份
    data_logger/trajectories/p_joint_trajectory_P1.csv
（不需要再手工 cp 一次）

三条硬约束
----------
1. 关节端范围严格 |q| <= 80 deg      -> 默认 -72 .. +72 deg（余 8 deg）
2. 速度不快于现有 -60..60 轨迹
   现有基准: |v|max = 0.2454 rad/s, |a|max = 0.0945 rad/s^2
   本轨迹:   |v|max = 0.2400 rad/s (98%), |a|max = 0.0940 rad/s^2 (99.5%)
3. 一条完整连续的轨迹
   单 CSV、t 从 0 起、严格递增、位置/速度/加速度均连续（无跳变）

辨识原理
--------
驻留（|v|≈0）时外环 PD 律只剩比例项（前馈为 0）：

    T = kp * (q_target - q_encoder) = -G(q) - F_fric

从上行方向停下来:  T_up = -G + Fc
从下行方向停下来:  T_dn = -G - Fc

    G(q)  = -(T_up + T_dn) / 2      重力矩（含回差偏置）
    Fc(q) =  (T_up - T_dn) / 2      库仑摩擦

所以每个测量角度必须「上行到访一次 + 下行到访一次」。

匀速巡航时 T = -G - Fc*sign(v) - b*v
同一行程用两个不同速度各跑一趟，做差消掉 G 与 Fc，得粘滞系数 b。

相位编排
--------
  A. 上行阶梯  0 -> +72    每 20 deg 一个驻留点（20/40/60/72）
  B. 下行阶梯 +72 -> -72   同一批角度再从下行方向各到访一次
  C. 回升阶梯 -72 -> 0
  D. 粘滞辨识  0 <-> 45 在 0.08 / 0.20 rad/s 各往返一趟（行程相同，便于做差）
  E. 全程扫掠  0 <-> 72 高速往返，把峰值速度拉到 0.24 rad/s 对标现有轨迹

  驻留角度集合: 0, ±20, ±40, ±60, ±72
  可双向配对角度 7 个: 0, ±20, ±40, ±60   -> 参与 G/Fc 分离
  ±72 只被单向到访，不参与分离，只用于验算力上界

关于阶梯段速度的说明（物理必然，不是保守）
------------------------------------------
smoothstep 速度剖面在行程 dq、峰值加速度 a 下的最高速度是

    v_max = sqrt(dq * a / 1.5)

a = 0.094 时: 12deg->0.1146  20deg->0.1479  45deg->0.2219  72deg->0.2806
所以 20 deg 一跳的阶梯段物理上只能到 0.148 rad/s，全部退化成三角速度剖面
（无恒速平台）。0.24 rad/s 只在 >= 52.7 deg 的行程上才可能达到，由 E 段承担。
阶梯段准静态反而更利于辨识，E 段负责复刻现有速度工况。

安全提示
--------
峰值力矩 ≈ kp × 回差，与速度几乎无关（实测 t=9.115s 峰值 -6.086 Nm，
逐项拆解 kp*err=-5.292、kd*verr=-0.793，合计 -6.085）。当前门限 10.56 Nm
余量 74%，本轨迹换向次数多，每次换向都可能出现同量级峰值。
先跑小幅度版本确认不撞限位，再跑全幅。

用法
----
    # 1) 生成全幅轨迹（直接写到 p_joint_mit_test 读取的位置）
    python3 trajectory/gen/gen_friction_traj_P1.py

    # 2) 先来一发小幅度冒烟测试（±14.4 deg，半速）
    python3 trajectory/gen/gen_friction_traj_P1.py --amp 0.2 --speed 0.5

    # 3) 只检查某个轨迹文件能不能被 C++ 加载器接受（不生成、不动机器人）
    python3 trajectory/gen/gen_friction_traj_P1.py --check data_logger/trajectories/p_joint_trajectory_P1.csv

    # 4) 写到别处并打印完整相位表
    python3 trajectory/gen/gen_friction_traj_P1.py -o /tmp/traj.csv -v

退出码：0 成功 / 1 自检或校验失败 / 2 参数错误
"""
import argparse
import math
import os
import sys

HZ = 500.0                      # CSV 采样率 [Hz]（控制环 200 Hz，采样更细）
D2R = math.pi / 180.0
D2D = 1.0 / D2R

# 主程序完全不读 CSV 里的 kp/kd/torque/current 四列（增益只来自源码常量），
# 这里填占位值仅为满足 experiment_io.h 的列数校验。
KP_COL, KD_COL = 320.0, 15.0

A_MAX = 0.094                   # 峰值加速度上限 [rad/s^2]（现有轨迹实测 0.0945）
VC_FAST = 0.240                 # 全程扫掠巡航速度 [rad/s]（现有 0.2454 的 98%）
VC_VISC_HI = 0.200              # 粘滞辨识 快档 [rad/s]
VC_VISC_LO = 0.080              # 粘滞辨识 慢档 [rad/s]
DWELL_S = 2.0                   # 驻留时长 [s]（分析脚本砍掉前 0.5 s，净 1.5 s）

DEFAULT_OUT = "data_logger/trajectories/p_joint_trajectory_P1.csv"

# ('dwell', 角度deg, 时长s)
# ('sweep', 起点deg, 终点deg, 期望巡航速度rad/s)  <- 实际速度由 a_max 自动封顶
PHASES = [
    # ---------- A. 上行阶梯 0 -> +72 ----------
    ('dwell',   0.0, DWELL_S),
    ('sweep',   0.0,  20.0, VC_FAST),
    ('dwell',  20.0, DWELL_S),
    ('sweep',  20.0,  40.0, VC_FAST),
    ('dwell',  40.0, DWELL_S),
    ('sweep',  40.0,  60.0, VC_FAST),
    ('dwell',  60.0, DWELL_S),
    ('sweep',  60.0,  72.0, VC_FAST),
    ('dwell',  72.0, DWELL_S),

    # ---------- B. 下行阶梯 +72 -> -72 ----------
    ('sweep',  72.0,  60.0, VC_FAST),
    ('dwell',  60.0, DWELL_S),
    ('sweep',  60.0,  40.0, VC_FAST),
    ('dwell',  40.0, DWELL_S),
    ('sweep',  40.0,  20.0, VC_FAST),
    ('dwell',  20.0, DWELL_S),
    ('sweep',  20.0,   0.0, VC_FAST),
    ('dwell',   0.0, DWELL_S),
    ('sweep',   0.0, -20.0, VC_FAST),
    ('dwell', -20.0, DWELL_S),
    ('sweep', -20.0, -40.0, VC_FAST),
    ('dwell', -40.0, DWELL_S),
    ('sweep', -40.0, -60.0, VC_FAST),
    ('dwell', -60.0, DWELL_S),
    ('sweep', -60.0, -72.0, VC_FAST),
    ('dwell', -72.0, DWELL_S),

    # ---------- C. 回升阶梯 -72 -> 0 ----------
    ('sweep', -72.0, -60.0, VC_FAST),
    ('dwell', -60.0, DWELL_S),
    ('sweep', -60.0, -40.0, VC_FAST),
    ('dwell', -40.0, DWELL_S),
    ('sweep', -40.0, -20.0, VC_FAST),
    ('dwell', -20.0, DWELL_S),
    ('sweep', -20.0,   0.0, VC_FAST),
    ('dwell',   0.0, DWELL_S),

    # ---------- D. 粘滞辨识 0 <-> +45，两个速度各往返一趟 ----------
    ('sweep',   0.0,  45.0, VC_VISC_LO),
    ('sweep',  45.0,   0.0, VC_VISC_LO),
    ('sweep',   0.0,  45.0, VC_VISC_HI),
    ('sweep',  45.0,   0.0, VC_VISC_HI),
    ('dwell',   0.0, DWELL_S),

    # ---------- E. 高速全程扫掠（对标现有 -60..60 的速度工况）----------
    ('sweep',   0.0,  72.0, VC_FAST),
    ('dwell',  72.0, DWELL_S),      # 反转前先停稳，避免抱闸式冲击
    ('sweep',  72.0,   0.0, VC_FAST),
    ('dwell',   0.0, DWELL_S),
]


def smoothstep(u):
    return u * u * (3.0 - 2.0 * u)


def sweep_profile(qa, qb, vc_want, a_max):
    """返回 (巡航速度, 加速时长, 巡航时长)。短行程自动降速成三角形剖面。"""
    dq = abs(qb - qa)
    vc = min(vc_want, math.sqrt(dq * a_max / 1.5))   # 三角剖面恰好够用时的速度
    tb = 1.5 * vc / a_max                            # smoothstep 峰值加速度 = 1.5*vc/tb
    tc = dq / vc - tb                                # 由 vc*(tb+tc) = dq 解出
    return vc, tb, max(tc, 0.0)


def scale_phases(amp):
    out = []
    for ph in PHASES:
        if ph[0] == 'dwell':
            out.append(('dwell', ph[1] * amp, ph[2]))
        else:
            out.append(('sweep', ph[1] * amp, ph[2] * amp, ph[3]))
    return out


def build(amp=1.0, speed=1.0):
    """生成 (t, q, v) 三个等长列表。amp 缩放角度，speed 同时缩放速度与加速度。"""
    phases = scale_phases(amp)
    a_max = A_MAX * speed
    ts, qs, vs = [], [], []
    t = 0.0
    for ph in phases:
        if ph[0] == 'dwell':
            _, q_deg, dur = ph
            q = q_deg * D2R
            n = int(round(dur * HZ))
            for i in range(n):
                ts.append(t + i / HZ)
                qs.append(q)
                vs.append(0.0)
            t += n / HZ
            continue

        _, qa_deg, qb_deg, vc_want = ph
        qa, qb = qa_deg * D2R, qb_deg * D2R
        sgn = 1.0 if qb > qa else -1.0
        vc, tb, tc = sweep_profile(qa, qb, vc_want * speed, a_max)
        n = int(round((2.0 * tb + tc) * HZ))
        for i in range(n):
            s = i / HZ
            if s < tb:                              # 加速 0 -> vc
                u = s / tb
                q = qa + sgn * vc * tb * (u ** 3 - 0.5 * u ** 4)
                v = sgn * vc * smoothstep(u)
            elif s < tb + tc:                       # 恒速巡航
                q = qa + sgn * (0.5 * vc * tb + vc * (s - tb))
                v = sgn * vc
            else:                                   # 减速 vc -> 0
                u = (s - tb - tc) / tb
                q = qa + sgn * (0.5 * vc * tb + vc * tc
                                + vc * tb * (u - u ** 3 + 0.5 * u ** 4))
                v = sgn * vc * (1.0 - smoothstep(u))
            ts.append(t + s)
            qs.append(q)
            vs.append(v)
        t += n / HZ

    ts.append(t)                                    # 精确收尾
    qs.append(phases[-1][1] * D2R)
    vs.append(0.0)
    return ts, qs, vs


def self_check(ts, qs, vs):
    """与 include/taihu/experiment_io.h::load() 的校验逐条对应。"""
    assert ts[0] == 0.0, "首点时间必须为 0"
    assert len(ts) >= 2, "至少两个样点"
    assert all(b > a for a, b in zip(ts, ts[1:])), "时间必须严格递增"
    assert max(map(abs, qs)) <= 12.5, "位置超 ±12.5 rad"
    assert max(map(abs, vs)) <= 18.0, "速度超 ±18 rad/s"
    err = max(abs((qs[i + 1] - qs[i - 1]) / (ts[i + 1] - ts[i - 1]) - vs[i])
              for i in range(1, len(ts) - 1))
    assert err < 1e-3, f"速度与位置导数不一致 {err:.2e}"
    jump = max(abs(qs[i + 1] - qs[i]) for i in range(len(qs) - 1))
    assert jump < 0.01, f"位置跳变 {jump:.4f} rad"


def write(path, ts, qs, vs):
    d = os.path.dirname(path)
    if d:
        os.makedirs(d, exist_ok=True)
    with open(path, 'w') as f:
        f.write("time_s,target_pos_rad,target_vel_rad_s,target_torque_nm,"
                "kp,kd,target_current_a\n")
        for ti, qi, vi in zip(ts, qs, vs):
            f.write(f"{ti:.9f},{qi:.9f},{vi:.9f},0.000000000,"
                    f"{KP_COL},{KD_COL},0.000000000\n")


def check_file(path):
    """按 experiment_io.h::load() 的规则校验一份已有轨迹，返回 True/False。"""
    need = ["time_s", "target_pos_rad", "target_vel_rad_s",
            "target_torque_nm", "kp", "kd"]
    try:
        with open(path, newline='') as f:
            raw = f.read().splitlines()
    except OSError as e:
        print(f"[FAIL] 打不开：{e}")
        return False
    if not raw:
        print("[FAIL] 空文件")
        return False

    hdr = [c.strip() for c in raw[0].split(',')]
    miss = [c for c in need if c not in hdr]
    if miss:
        print(f"[FAIL] 缺少必需列：{miss}")
        return False
    idx = {c: hdr.index(c) for c in need}

    n = 0
    t_prev = None
    vmax = amax = qmax = 0.0
    for ln, line in enumerate(raw[1:], start=2):
        if not line.strip():
            continue
        cols = line.split(',')
        if len(cols) != len(hdr):
            print(f"[FAIL] 第 {ln} 行列数 {len(cols)} != 表头 {len(hdr)}")
            return False
        try:
            t = float(cols[idx["time_s"]])
            q = float(cols[idx["target_pos_rad"]])
            v = float(cols[idx["target_vel_rad_s"]])
            kp = float(cols[idx["kp"]])
            kd = float(cols[idx["kd"]])
        except ValueError:
            print(f"[FAIL] 第 {ln} 行有非数值")
            return False
        if not all(map(math.isfinite, (t, q, v, kp, kd))):
            print(f"[FAIL] 第 {ln} 行有非有限值")
            return False
        if t < 0 or (t_prev is not None and t <= t_prev):
            print(f"[FAIL] 第 {ln} 行时间 t={t} 未严格递增（上一行 {t_prev}）")
            return False
        if abs(q) > 12.5:
            print(f"[FAIL] 第 {ln} 行位置 {q} rad 超 ±12.5")
            return False
        if abs(v) > 18.0:
            print(f"[FAIL] 第 {ln} 行速度 {v} 超 ±18")
            return False
        if not (0.0 <= kp <= 1000.0) or not (0.0 <= kd <= 30.0):
            print(f"[FAIL] 第 {ln} 行 kp={kp} kd={kd} 超编码范围")
            return False
        t_prev = t
        n += 1
        vmax = max(vmax, abs(v))
        qmax = max(qmax, abs(q))

    if n < 2:
        print(f"[FAIL] 只有 {n} 个样点")
        return False
    if float(raw[1].split(',')[idx["time_s"]]) != 0.0:
        print("[FAIL] 首点时间不是 0")
        return False

    print(f"[ OK ] {path}")
    print(f"       样点 {n}  时长 {t_prev:.2f} s  "
          f"|q|max {qmax * D2D:.2f} deg  |v|max {vmax:.4f} rad/s")
    if qmax * D2D > 80.0:
        print(f"       ⚠ |q|max = {qmax * D2D:.1f} deg 已超过 ±80 deg 约束")
    return True


def report(path, ts, qs, vs, amp, speed, verbose):
    acc = [abs((vs[i + 1] - vs[i]) / (ts[i + 1] - ts[i])) for i in range(len(ts) - 1)]
    jump = max(abs(qs[i + 1] - qs[i]) for i in range(len(qs) - 1))
    n_dw = sum(1 for v in vs if v == 0.0)
    print(f"点数 {len(ts)}   总时长 {ts[-1]:.2f} s   dt = {1000.0 / HZ:.2f} ms")
    print(f"缩放         amp = {amp}   speed = {speed}")
    print(f"角度         {min(qs) * D2D:+.2f} .. {max(qs) * D2D:+.2f} deg   (约束 ±80)")
    print(f"峰值 |v|     {max(map(abs, vs)):.4f} rad/s     (现有基准 0.2454)")
    print(f"峰值 |a|     {max(map(abs, acc)):.4f} rad/s^2   (现有基准 0.0945)")
    print(f"单步最大位移 {jump * D2D:.5f} deg（无跳变）")
    print(f"驻留点占比   {100.0 * n_dw / len(vs):.1f}%")
    if max(qs) * D2D > 72.0 + 1e-6:
        print(f"⚠ 极值 {max(qs) * D2D:.1f} deg 已超设计值 72 deg，"
              f"距 80 deg 约束只剩 {80.0 - max(qs) * D2D:.1f} deg")

    if not verbose:
        return
    phases = scale_phases(amp)
    a_max = A_MAX * speed
    print("\n相位表：")
    print(f"{'t0[s]':>9} {'t1[s]':>9} {'段':>6} {'q0[deg]':>9} {'q1[deg]':>9} "
          f"{'vc[rad/s]':>10} {'Tacc[s]':>8}")
    t = 0.0
    for ph in phases:
        if ph[0] == 'dwell':
            _, q_deg, dur = ph
            print(f"{t:>9.2f} {t + dur:>9.2f} {'dwell':>6} "
                  f"{q_deg:>9.2f} {q_deg:>9.2f} {'0':>10} {'-':>8}")
            t += dur
        else:
            _, qa, qb, vc_w = ph
            vc, tb, tc = sweep_profile(qa * D2R, qb * D2R, vc_w * speed, a_max)
            dur = 2 * tb + tc
            print(f"{t:>9.2f} {t + dur:>9.2f} {'sweep':>6} "
                  f"{qa:>9.2f} {qb:>9.2f} {vc:>10.4f} {tb:>8.3f}"
                  + ("   <- 三角剖面(无恒速平台)" if tc <= 1e-9 else ""))
            t += dur


def main(argv):
    ap = argparse.ArgumentParser(
        description="关节端重力/摩擦/粘滞辨识轨迹生成器",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--output", default=DEFAULT_OUT,
                    help=f"输出路径（默认 {DEFAULT_OUT}，即 p_joint_mit_test 读取的那份）")
    ap.add_argument("--amp", type=float, default=1.0,
                    help="角度缩放系数，1.0 = ±72deg（冒烟测试可用 0.2）")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="速度/加速度缩放系数，1.0 = 与现有轨迹相当")
    ap.add_argument("--check", metavar="CSV",
                    help="只校验已有轨迹能否被 C++ 加载器接受，不生成、不覆盖")
    ap.add_argument("-v", "--verbose", action="store_true", help="打印完整相位表")
    a = ap.parse_args(argv)

    if a.check:
        return 0 if check_file(a.check) else 1

    if not (0.05 <= a.amp <= 1.10):
        print("--amp 应在 0.05 ~ 1.10 之间（1.10 -> ±79.2deg，"
              "再大就破 ±80deg 约束）")
        return 2
    if not (0.05 <= a.speed <= 1.2):
        print("--speed 应在 0.05 ~ 1.2 之间")
        return 2

    ts, qs, vs = build(a.amp, a.speed)
    try:
        self_check(ts, qs, vs)
    except AssertionError as e:
        print(f"[FAIL] 自检未通过：{e}")
        return 1
    if max(map(abs, qs)) * D2D > 80.0:
        print(f"[FAIL] 幅度 {max(map(abs, qs)) * D2D:.2f} deg 超过 ±80 deg 约束")
        return 1

    write(a.output, ts, qs, vs)
    report(a.output, ts, qs, vs, a.amp, a.speed, a.verbose)
    print(f"\n-> 已写入 {os.path.abspath(a.output)}")
    print("   该路径就是 tools/leg/p_joint_mit_test 读取的轨迹，无需再 cp。")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))