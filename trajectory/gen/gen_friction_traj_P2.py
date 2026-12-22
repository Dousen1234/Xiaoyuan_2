#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""关节端重力 / 库仑摩擦 / 粘滞系数 辨识轨迹生成器 —— P2 关节专用

给 tools/leg/p_joint_mit_test_P2 使用：直接覆盖写它读取的那份
    data_logger/trajectories/p_joint_trajectory_P2.csv
（不需要再手工 cp 一次）

P2 与 P1 的差异（为什么不能沿用 P1 脚本）
----------------------------------------
P1 的机械范围是 ±120°，脚本里的 PHASES 全部以 0° 为中心对称展开
（0 -> +72 -> -72 -> 0），`--amp` 只是整体等比缩放，中心锁死在 0°。

P2 的机械范围是 -180° ~ +60°（跨度 240°），**0° 不在中心**，而是靠近上端。
所以本脚本改用**绝对角度表**，不做以 0 为中心的等比缩放，而是：
  - 轨迹区间固定为辨识区间 IDENT_MIN_DEG .. IDENT_MAX_DEG
  - `--scale` 只做「向 0° 收缩」的冒烟缩放，上限 1.0（绝不超过全幅）

数值来源
--------
  关节端软限位        -170° .. +50°      （跨度 220°；机械 -180~+60）
  辨识区间（60% = 144°） -114° .. +30°
  对照组区间（50% = 120°）-90° .. +30°

辨识区间刻意取「完全包含对照组区间」，这样对照组轨迹整段都落在
辨识样本覆盖范围内，A/B 改善量里不会混进摩擦模型的外推误差。
起点 0° 位于区间内（距下界 114°、距上界 30°），满足「在电机零点按 ZERO
后从 0° 起步」的安全要求（首拍跟踪误差为 0）。

三条硬约束（沿用 P1 的工程约束）
------------------------------
1. 关节端范围严格在辨识区间内，绝不碰软限位 -170 / +50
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

⚠ 注意 trajectory/gen/compute_feedforward.py 的实际算法与上面「驻留做差」不同：
  它用 find_plateaus() 按 abs(vd) 切常速平台（dwell 段 vd=0 会被过滤掉），
  再用 build_bins() 对 |vd|>0.05 的运动样点按 5° 分箱、同箱上下行配对。
  因此本轨迹有两条硬性要求：
    (a) 每个 5° 箱必须有 >=40 个上行样点 和 >=40 个下行样点
    (b) 必须存在 >=52.7° 的整段行程，才能形成真正的常速平台
        （行程 dq 在平滑剖面下的最高速度 vc = sqrt(dq*a/1.5)，
         a=0.094 时 52.7° 刚好能到 0.24 rad/s，低于此只能退化成三角剖面）
  所以下面的相位编排同时保留了阶梯驻留（旧方法的交叉校验）和全行程扫掠
  （新方法需要的常速平台与全区间双向覆盖）。

相位编排（绝对角度）
------------------
  0. 起点     在 0° 驻留，然后引入段 0 -> -114（长距离下行）
  A. 上行阶梯 -114 -> +30  每 18° 一个驻留点
  B. 下行阶梯 +30 -> -114  同一批角度再从下行方向各到访一次
  C. 归零     -114 -> 0
  D. 粘滞辨识 0 <-> -90 在 0.08 / 0.20 rad/s 各往返一趟（行程相同，便于做差）
  E. 全行程扫掠 0 -> -114 -> 0，把峰值速度拉到 0.24 rad/s

  驻留角度集合（LADDER_DEG）: -114, -96, -78, -60, -42, -24, -6, 12, 30
  0° 由 A/B 阶梯的 -6 -> 12 与 12 -> -6 扫掠双向穿过，因此也参与配对。

  E 段的扫掠端自动取「离 0° 更远」的一端（本区间为 -114°，行程 114°）。
  不能取 +30°：只有 30° 行程，vc 会降到 0.129 rad/s 以下，退化成三角剖面，
  全区间最高速工况就没有恒速平台了。

安全提示
--------
峰值力矩 ≈ kp × 回差，与速度几乎无关（P1 实测 t=9.115s 峰值 -6.086 Nm，
逐项拆解 kp*err=-5.292、kd*verr=-0.793，合计 -6.085）。当前门限 10.56 Nm
余量 74%，本轨迹换向次数多，每次换向都可能出现同量级峰值。
先跑小幅度版本（--scale 0.2）确认不撞限位，再跑全幅。

另外：主程序启动时会做「启动对齐校验」——要求当前关节角与轨迹首点
（0°）偏差 < 15°，否则直接报错抱闸。所以务必先把关节摆到 0° 再 ZERO。

用法
----
    # 1) 生成全幅轨迹（直接写到 p_joint_mit_test_P2 读取的位置）
    python3 trajectory/gen/gen_friction_traj_P2.py

    # 2) 先来一发小幅度冒烟测试（区间收缩到 -6 .. +22.8 deg，半速）
    python3 trajectory/gen/gen_friction_traj_P2.py --scale 0.2 --speed 0.5

    # 3) 只检查某个轨迹文件能不能被 C++ 加载器接受（不生成、不动机器人）
    python3 trajectory/gen/gen_friction_traj_P2.py --check data_logger/trajectories/p_joint_trajectory_P2.csv

    # 4) 写到别处并打印完整相位表
    python3 trajectory/gen/gen_friction_traj_P2.py -o /tmp/traj.csv -v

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

# ---- 几何约束（P2）----
# 机械正向与程序内正方向一致（encoder_direction = +1），
# 区间已按真实机械方向镜像：机械上界 +60/下界 -180，软限位 +50/-170。
JOINT_MIN_DEG = -170.0          # 关节端软限位（机械 -180°，2026-12-06 用户统一）
JOINT_MAX_DEG = 50.0
IDENT_MIN_DEG = -114.0          # 辨识区间（144° = 240° × 60%）
IDENT_MAX_DEG = 30.0
P2P_MIN_DEG = -90.0             # 对照组区间（120° = 240° × 50%）
P2P_MAX_DEG = 30.0
START_DEG = 0.0                 # 轨迹首点，必须与标零位置一致

# ---- 动力学参数（与 P1 保持一致，保证速度工况可比）----
A_MAX = 0.094                   # 峰值加速度上限 [rad/s^2]（现有轨迹实测 0.0945）
VC_FAST = 0.240                 # 全行程扫掠巡航速度 [rad/s]（现有 0.2454 的 98%）
VC_VISC_HI = 0.200              # 粘滞辨识 快档 [rad/s]
VC_VISC_LO = 0.080              # 粘滞辨识 慢档 [rad/s]
DWELL_S = 2.0                   # 驻留时长 [s]（分析脚本砍掉前 0.5 s，净 1.5 s）

# 粘滞辨识的往返区间 -90 .. 0（90° 在 [0.08, 0.20] 两档都能形成长平台）
VISC_HI_DEG = -90.0

DEFAULT_OUT = "data_logger/trajectories/p_joint_trajectory_P2.csv"

# 阶梯驻留角度：从辨识区间下界到上界，步长 18°（144 / 8 = 18，正好整除）
LADDER_DEG = [-114.0, -96.0, -78.0, -60.0, -42.0, -24.0, -6.0, 12.0, 30.0]


def smoothstep(u):
    return u * u * (3.0 - 2.0 * u)


def sweep_profile(qa, qb, vc_want, a_max):
    """返回 (巡航速度, 加速时长, 巡航时长)。短行程自动降速成三角形剖面。"""
    dq = abs(qb - qa)
    vc = min(vc_want, math.sqrt(dq * a_max / 1.5))   # 三角剖面恰好够用时的速度
    tb = 1.5 * vc / a_max                            # smoothstep 峰值加速度 = 1.5*vc/tb
    tc = dq / vc - tb                                # 由 vc*(tb+tc) = dq 解出
    return vc, tb, max(tc, 0.0)


def make_phases(scale=1.0):
    """生成绝对角度相位表。scale 只向 0° 收缩（冒烟测试用），上限 1.0。"""
    ladder = [a * scale for a in LADDER_DEG]
    lo, hi = ladder[0], ladder[-1]
    zero = START_DEG * scale
    visc_hi = VISC_HI_DEG * scale
    D = DWELL_S

    ph = []
    # ---------- 0. 起点驻留 + 引入段 0 -> lo ----------
    ph.append(('dwell', zero, D))
    ph.append(('sweep', zero, lo, VC_FAST))
    ph.append(('dwell', lo, D))

    # ---------- A. 上行阶梯 lo -> hi ----------
    for a, b in zip(ladder, ladder[1:]):
        ph.append(('sweep', a, b, VC_FAST))
        ph.append(('dwell', b, D))

    # ---------- B. 下行阶梯 hi -> lo ----------
    down = ladder[::-1]
    for a, b in zip(down, down[1:]):
        ph.append(('sweep', a, b, VC_FAST))
        ph.append(('dwell', b, D))

    # ---------- C. 归零 lo -> 0 ----------
    ph.append(('sweep', lo, zero, VC_FAST))
    ph.append(('dwell', zero, D))

    # ---------- D. 粘滞辨识 0 <-> +90，两个速度各往返一趟 ----------
    for vc in (VC_VISC_LO, VC_VISC_HI):
        ph.append(('sweep', zero, visc_hi, vc))
        ph.append(('sweep', visc_hi, zero, vc))
    ph.append(('dwell', zero, D))

    # ---------- E. 全行程扫掠（复刻现有 -60..60 的速度工况）----------
    # 起点终点必须同为 zero：这样上行与下行的恒速平台覆盖完全相同的角度区间，
    # fit_friction() 用 q_mean 线性化 G(q) 时不会引入上下行不对称偏置。
    # （若改成 0 -> far -> 反端 -> 0，两段平台 q_mean 不同，会让 Fc0/b 偏 1% 量级）
    # 扫掠端取「离 0° 更远」的一端：区间 -114..+30 不对称，只有远端行程
    # 才够长到形成恒速平台（vc = sqrt(dq*a/1.5) 需要 dq >= 52.7° 才不降速）。
    far = lo if abs(lo) >= abs(hi) else hi
    ph.append(('sweep', zero, far, VC_FAST))
    ph.append(('dwell', far, D))        # 反转前先停稳，避免抱闸式冲击
    ph.append(('sweep', far, zero, VC_FAST))
    ph.append(('dwell', zero, D))
    return ph


def build(scale=1.0, speed=1.0):
    """生成 (t, q, v) 三个等长列表。scale 收缩角度，speed 同时缩放速度与加速度。"""
    phases = make_phases(scale)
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


def _joint_gate(deg):
    """P2 主程序的位置门禁 = 软限位本身（2026-12-06 统一，不再外扩 10°），越界会 abort。"""
    return JOINT_MIN_DEG, JOINT_MAX_DEG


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

    gate_lo, gate_hi = _joint_gate(0.0)
    n = 0
    t_prev = None
    vmax = amax = 0.0
    qmin = qmax = 0.0
    first = True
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
        qd = q * D2D
        if qd < gate_lo or qd > gate_hi:
            print(f"[FAIL] 第 {ln} 行关节角 {qd:.2f}° 超出 P2 门禁 "
                  f"[{gate_lo:.0f}, {gate_hi:.0f}]°，主程序会 abort")
            return False
        t_prev = t
        n += 1
        vmax = max(vmax, abs(v))
        amax = max(amax, abs(v))
        if first:
            qmin = qmax = qd
            first = False
        else:
            qmin = min(qmin, qd)
            qmax = max(qmax, qd)

    if n < 2:
        print(f"[FAIL] 只有 {n} 个样点")
        return False
    if float(raw[1].split(',')[idx["time_s"]]) != 0.0:
        print("[FAIL] 首点时间不是 0")
        return False

    print(f"[ OK ] {path}")
    print(f"       样点 {n}  时长 {t_prev:.2f} s  "
          f"关节角 {qmin:.2f}° .. {qmax:.2f}°  |v|max {vmax:.4f} rad/s")
    print(f"       软限位 {JOINT_MIN_DEG:.0f}° .. {JOINT_MAX_DEG:.0f}°   "
          f"门禁 {gate_lo:.0f}° .. {gate_hi:.0f}°  （均在范围内）")
    if qmin < IDENT_MIN_DEG - 1e-6 or qmax > IDENT_MAX_DEG + 1e-6:
        print(f"       ⚠ 超出辨识区间 [{IDENT_MIN_DEG:.0f}°, {IDENT_MAX_DEG:.0f}°]，"
              f"越界部分的前馈将由模型外推，辨识值不可靠")
    else:
        print(f"       ✓ 完全落在辨识区间 "
              f"[{IDENT_MIN_DEG:.0f}°, {IDENT_MAX_DEG:.0f}°] 内")
    return True


def report(path, ts, qs, vs, scale, speed, verbose):
    acc = [abs((vs[i + 1] - vs[i]) / (ts[i + 1] - ts[i])) for i in range(len(ts) - 1)]
    jump = max(abs(qs[i + 1] - qs[i]) for i in range(len(qs) - 1))
    n_dw = sum(1 for v in vs if v == 0.0)
    qmin, qmax = min(qs) * D2D, max(qs) * D2D
    print(f"点数 {len(ts)}   总时长 {ts[-1]:.2f} s   dt = {1000.0 / HZ:.2f} ms")
    print(f"缩放         scale = {scale}   speed = {speed}")
    print(f"角度         {qmin:+.2f} .. {qmax:+.2f} deg")
    print(f"软限位     {JOINT_MIN_DEG:+.0f} .. {JOINT_MAX_DEG:+.0f} deg"
          f"   辨识区间 {IDENT_MIN_DEG:+.0f} .. {IDENT_MAX_DEG:+.0f} deg")
    print(f"余量         距下极限 {qmin - JOINT_MIN_DEG:.1f} deg，"
          f"距上极限 {JOINT_MAX_DEG - qmax:.1f} deg")
    print(f"峰值 |v|     {max(map(abs, vs)):.4f} rad/s     (现有基准 0.2454)")
    print(f"峰值 |a|     {max(map(abs, acc)):.4f} rad/s^2   (现有基准 0.0945)")
    print(f"单步最大位移 {jump * D2D:.5f} deg（无跳变）")
    print(f"驻留点占比   {100.0 * n_dw / len(vs):.1f}%")

    if not verbose:
        return
    phases = make_phases(scale)
    a_max = A_MAX * speed
    print("\n相位表：")
    print(f"{'t0[s]':>9} {'t1[s]':>9} {'段':>6} {'q0[deg]':>9} {'q1[deg]':>9} "
          f"{'vc[rad/s]':>10} {'Tacc[s]':>8} {'Tcru[s]':>8}")
    t = 0.0
    for ph in phases:
        if ph[0] == 'dwell':
            _, q_deg, dur = ph
            print(f"{t:>9.2f} {t + dur:>9.2f} {'dwell':>6} "
                  f"{q_deg:>9.2f} {q_deg:>9.2f} {'0':>10} {'-':>8} {'-':>8}")
            t += dur
        else:
            _, qa, qb, vc_w = ph
            vc, tb, tc = sweep_profile(qa * D2R, qb * D2R, vc_w * speed, a_max)
            dur = 2 * tb + tc
            print(f"{t:>9.2f} {t + dur:>9.2f} {'sweep':>6} "
                  f"{qa:>9.2f} {qb:>9.2f} {vc:>10.4f} {tb:>8.3f} {tc:>8.3f}"
                  + ("   <- 三角剖面(无恒速平台)" if tc <= 1e-6 else ""))
            t += dur


def main(argv):
    ap = argparse.ArgumentParser(
        description="P2 关节端重力/摩擦/粘滞辨识轨迹生成器",
        formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("-o", "--output", default=DEFAULT_OUT,
                    help=f"输出路径（默认 {DEFAULT_OUT}，即 p_joint_mit_test_P2 读取的那份）")
    ap.add_argument("--scale", type=float, default=1.0,
                    help="角度向 0° 收缩系数（冒烟测试可用 0.2），上限 1.0 = "
                         f"{IDENT_MIN_DEG:.0f}..{IDENT_MAX_DEG:.0f}deg")
    ap.add_argument("--speed", type=float, default=1.0,
                    help="速度/加速度缩放系数，1.0 = 与现有轨迹相当")
    ap.add_argument("--check", metavar="CSV",
                    help="只校验已有轨迹能否被 C++ 加载器接受，不生成、不覆盖")
    ap.add_argument("-v", "--verbose", action="store_true", help="打印完整相位表")
    a = ap.parse_args(argv)

    if a.check:
        return 0 if check_file(a.check) else 1

    if not (0.05 <= a.scale <= 1.0):
        print(f"--scale 应在 0.05 ~ 1.00 之间（1.00 就是辨识区间 "
              f"{IDENT_MIN_DEG:.0f}..{IDENT_MAX_DEG:.0f}deg，不允许再放大）")
        return 2
    if not (0.05 <= a.speed <= 1.2):
        print("--speed 应在 0.05 ~ 1.2 之间")
        return 2

    ts, qs, vs = build(a.scale, a.speed)
    try:
        self_check(ts, qs, vs)
    except AssertionError as e:
        print(f"[FAIL] 自检未通过：{e}")
        return 1

    qmin, qmax = min(qs) * D2D, max(qs) * D2D
    gate_lo, gate_hi = _joint_gate(0.0)
    if qmin < gate_lo or qmax > gate_hi:
        print(f"[FAIL] 角度 {qmin:.2f}..{qmax:.2f}° 超出 P2 门禁 "
              f"[{gate_lo:.0f}, {gate_hi:.0f}]°")
        return 1
    if qmin < JOINT_MIN_DEG or qmax > JOINT_MAX_DEG:
        print(f"[FAIL] 角度 {qmin:.2f}..{qmax:.2f}° 超出软限位 "
              f"[{JOINT_MIN_DEG:.0f}, {JOINT_MAX_DEG:.0f}]°")
        return 1

    write(a.output, ts, qs, vs)
    report(a.output, ts, qs, vs, a.scale, a.speed, a.verbose)
    print(f"\n-> 已写入 {os.path.abspath(a.output)}")
    print("   该路径就是 tools/leg/p_joint_mit_test_P2 读取的轨迹，无需再 cp。")
    print("   上机前请先把关节摆到 0° 并按 ZERO（启动对齐校验容差 "
          "15°）。")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
