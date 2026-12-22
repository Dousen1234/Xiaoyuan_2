#!/usr/bin/env python3
"""生成 P2 关节四段往返的五次多项式点到点轨迹（前馈 A/B 对照实验用）。

目标形态（P2 专用：非对称落点 + 变段长）：
    0° -> -90° -> 0° -> +30° -> 0°
       8 s      8 s     5 s      5 s      合计 26 s
段间无驻留（可选用 --dwell 在每个落点插驻留）。

为什么先负向、且负向段更长：
    P2 的软限位范围是 -180°~+60°，0° 偏在区间上缘，负向可用行程远大于正向。
    把 -90° 的大行程段排在最前并用 8 s 走完，峰值速度 0.368 rad/s；
    若沿用 5 s，峰值会到 0.589 rad/s，b*v 项外推更严重。
    正向 +30° 小行程只需 5 s（峰值 0.196 rad/s）。
    这样两段的峰值速度/加速度量级接近，A/B 对照的工况更纯净。

为什么 P2 不能沿用 P1 的对称形态：
    P1 的软限位范围是对称的 -120°~+120°，所以轨迹用 0 为中心 ±A 往返即可。
    P2 的软限位范围是 -180°~+60°，0 点偏在区间上缘，对称轨迹既浪费
    负向行程、又会在正向撞限位。因此落点直接按 P2 的实际可用区间取。

为什么必须从 0° 起步：
    控制环第一拍的目标就是轨迹首点，没有 ramp 也没有软启动，
    而跟踪误差门禁从第一拍就生效。轨迹从 0° 起、在 0° 标零，
    首拍误差恒为 0，这是唯一能保证「一解抱闸就对齐」的形态。

速度：五次多项式峰值速度 = 1.875 * |dq| / T，峰值加速度 = 5.7735 * |dq| / T²。
    段 1/2：90° / 8 s -> v 0.368 rad/s，a 0.1417 rad/s²
    段 3/4：30° / 5 s -> v 0.196 rad/s，a 0.1209 rad/s²
    全轨迹峰值 0.368 rad/s，是辨识轨迹速度上限 0.2400 rad/s 的 1.53 倍，
    b*v 项有轻度外推。

用法:
    python3 trajectory/gen/gen_p2p_traj_P2.py                          # 0->-90->0->+30->0，段长 8/8/5/5，共 26s
    python3 trajectory/gen/gen_p2p_traj_P2.py --check                  # 只校验并打印，不写文件
    python3 trajectory/gen/gen_p2p_traj_P2.py --dwell 2                # 每个落点插 2s 驻留（共 36s）
    python3 trajectory/gen/gen_p2p_traj_P2.py --dur 7.5                # 四段统一放慢到 7.5s
    python3 trajectory/gen/gen_p2p_traj_P2.py --dur-lo 10 --dur-hi 6   # 负向段/正向段分别指定
"""

import argparse
import math
import os
import sys

TRAJ_PATH = os.path.join("data_logger", "trajectories", "p_joint_trajectory_P2.csv")
DT = 0.002  # 500 Hz，与控制环 200 Hz 对齐

# P2 关节端软限位范围（度）。区间已按真实机械方向镜像：上界 +60，下界 -180。
JOINT_MIN_DEG = -170.0  # 软限位（机械 -180°，2026-12-06 统一）
JOINT_MAX_DEG = +50.0
# P2 辨识轨迹覆盖区间（度）。对照轨迹越出这个范围的部分，
# 前馈属于拟合外推，A/B 改善量会混进外推误差，因此只做提示不强制。
IDENT_MIN_DEG = -114.0
IDENT_MAX_DEG = +30.0

# experiment_io::load() 的硬校验（include/taihu/experiment_io.h:44-48）
MAX_POS_RAD = 12.5
MAX_VEL_RAD_S = 18.0

KP = 320.0
KD = 15.0

# 前馈模型常数，仅用于打印峰值估算，不参与轨迹生成
FF_A = +0.1415498217026825
FF_B = -0.7033618186101875
FF_C = -0.06073632577499168
FF_FC = +2.502768025448873
FF_B_VIS = +3.61928212311566
ID_LIMIT_VEL = 0.2400  # 辨识轨迹速度上限
# 与 tools/leg/p_joint_mit_test_P2.cpp 的 max_command_motor_torque_nm 保持一致
# （模组端 5060 ±13.2 Nm 的 80%），只用于打印余量提示
MOTOR_TORQUE_LIMIT_NM = 10.56
# 多周期上限：20 周期时 P2 最长 20*26 s=520 s
MAX_CYCLES = 20


def quintic(s):
    """归一化五次多项式 0->1，s in [0,1]。起终点 v=a=0。"""
    return 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5


def quintic_vel(s, dur):
    """d/dt quintic(s)，其中 s = t/dur。"""
    return (30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4) / dur


def build(lo_deg, hi_deg, dur_lo, dur_hi, dwell, no_dwell, mid_deg=0.0,
          cycles=1):
    """返回 (pts, schedule)。

    pts      : [(t, pos_rad, vel_rad_s), ...]，时间戳严格递增
    schedule : [(kind, t_start, t_end, q_start, q_end), ...] 理论时间表，
               运动段时长精确等于对应段的 dur，驻留段精确等于 dwell。

    落点序列固定为 0° -> lo° -> 0° -> hi° -> 0°，即先向负向、再向正向，
    从 0° 起步并回到 0° 收尾，因此首末拍误差都恒为 0。
    段时长按段索引取 [dur_lo, dur_lo, dur_hi, dur_hi]：
    负向两个往返段用 dur_lo（大行程，默认 8 s），正向两段用 dur_hi（默认 5 s）。

    cycles   : 连续重复的周期数。单周期首末拍都在 mid° 且 vel=0，因此
               周期衔接处天然 C2 连续，直接重复落点序列即可。
               时间戳跨周期连续累加，不重置。

    t 始终等于「最后已追加采样点的时刻」，每次追加前 t += DT，因此每段
    时长精确等于 dur/dwell（首点 t=0 单独放入 pts）。
    """
    lo = math.radians(lo_deg)
    hi = math.radians(hi_deg)
    mid = math.radians(mid_deg)
    waypoints = [mid, lo, mid, hi, mid]  # 5 个落点 -> 4 段运动
    durations = [dur_lo, dur_lo, dur_hi, dur_hi]
    pts = [(0.0, mid, 0.0)]
    schedule = []
    t = 0.0

    def hold(duration, pos):
        nonlocal t
        n = int(round(duration / DT))
        if n <= 0:
            return
        t0 = t
        for _ in range(n):
            t += DT
            pts.append((t, pos, 0.0))
        schedule.append(("驻留", t0, t, pos, pos))

    def move(q0, q1, duration):
        nonlocal t
        t0 = t
        n = int(round(duration / DT))
        for i in range(1, n + 1):
            s = i / n
            t += DT
            pts.append((t, q0 + (q1 - q0) * quintic(s),
                        (q1 - q0) * quintic_vel(s, duration)))
        schedule.append(("运动", t0, t, q0, q1))

    for cycle in range(cycles):
        for i, q in enumerate(waypoints):
            # 接缝处的 mid 在上一周期末尾已驻留过，不重复插驻留段
            if not no_dwell and not (cycle > 0 and i == 0):
                hold(dwell, q)
            if i < len(waypoints) - 1:
                move(q, waypoints[i + 1], durations[i])

    return pts, schedule


def check(pts):
    problems = []
    if not pts:
        return ["轨迹为空"], {}
    if any(b[0] <= a[0] for a, b in zip(pts, pts[1:])):
        problems.append("时间戳未严格递增")

    pos = [p[1] for p in pts]
    vel = [p[2] for p in pts]
    if max(abs(p) for p in pos) > MAX_POS_RAD:
        problems.append("|pos| %.4f rad 超过 MIT 编码上限 %.1f"
                        % (max(abs(p) for p in pos), MAX_POS_RAD))
    if max(abs(v) for v in vel) > MAX_VEL_RAD_S:
        problems.append("|vel| %.4f rad/s 超过 MIT 编码上限 %.1f"
                        % (max(abs(v) for v in vel), MAX_VEL_RAD_S))
    if not all(math.isfinite(p) for p in pos + vel):
        problems.append("位置或速度含非有限值")

    acc = [(b[2] - a[2]) / DT for a, b in zip(pts, pts[1:])]
    g_max = max(abs(FF_A * math.cos(p) + FF_B * math.sin(p) + FF_C) for p in pos)
    vel_max = max(abs(v) for v in vel)
    stats = {
        "samples": len(pts),
        "duration": pts[-1][0],
        "pos_min_deg": math.degrees(min(pos)),
        "pos_max_deg": math.degrees(max(pos)),
        "vel_max": vel_max,
        "acc_max": max(abs(a) for a in acc),
        "g_max": g_max,
        "tau_ff_max": g_max + FF_FC + FF_B_VIS * vel_max,
    }
    return problems, stats


def write(pts, path):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "w", newline="") as handle:
        handle.write("time_s,target_pos_rad,target_vel_rad_s,target_torque_nm,"
                     "kp,kd,target_current_a\n")
        for t, p, v in pts:
            handle.write("%.9f,%.9f,%.9f,%.9f,%.1f,%.1f,%.9f\n"
                         % (t, p, v, 0.0, KP, KD, 0.0))


def main():
    ap = argparse.ArgumentParser(
        description="生成 P2 关节 0->lo->0->hi->0 四段往返的五次多项式轨迹"
                    "（负向段 8 s、正向段 5 s）")
    ap.add_argument("--lo", type=float, default=-90.0,
                    help="负向落点（度），默认 -90，须 > -180；轨迹先走这一段")
    ap.add_argument("--hi", type=float, default=30.0,
                    help="正向落点（度），默认 30，须 < 60")
    ap.add_argument("--dur", type=float, default=None,
                    help="四段运动时长统一设置（秒）。给定则覆盖 "
                         "--dur-lo/--dur-hi；默认不设，按 8/8/5/5")
    ap.add_argument("--dur-lo", type=float, default=8.0,
                    help="负向两个往返段的时长（秒），默认 8")
    ap.add_argument("--dur-hi", type=float, default=5.0,
                    help="正向两个往返段的时长（秒），默认 5")
    ap.add_argument("--dwell", type=float, default=0.0,
                    help="每个落点的驻留时长（秒），默认 0（严格按四段时长之和）")
    ap.add_argument("--no-dwell", action="store_true",
                    help="等价于 --dwell 0（保留为显式写法）")
    ap.add_argument("--cycles", type=int, default=1,
                    help="连续重复的周期数，默认 1（单周期 0->lo->0->hi->0）")
    ap.add_argument("-o", "--output", default=TRAJ_PATH,
                    help="输出路径，默认 %s" % TRAJ_PATH)
    ap.add_argument("--check", action="store_true",
                    help="只校验并打印，不写文件")
    args = ap.parse_args()

    if not JOINT_MIN_DEG < args.lo < 0.0:
        ap.error("--lo 必须在 (%g, 0) 度之间（P2 软限位下界 %g°）"
                 % (JOINT_MIN_DEG, JOINT_MIN_DEG))
    if not 0.0 < args.hi < JOINT_MAX_DEG:
        ap.error("--hi 必须在 (0, %g) 度之间（P2 软限位上界 %g°）"
                 % (JOINT_MAX_DEG, JOINT_MAX_DEG))
    if args.dur is not None:
        if args.dur <= 0.0:
            ap.error("--dur 必须为正")
        dur_lo = dur_hi = args.dur
    else:
        dur_lo, dur_hi = args.dur_lo, args.dur_hi
        if dur_lo <= 0.0:
            ap.error("--dur-lo 必须为正")
        if dur_hi <= 0.0:
            ap.error("--dur-hi 必须为正")
    if args.dwell < 0.0:
        ap.error("--dwell 不能为负")
    if args.cycles < 1:
        ap.error("--cycles 必须 >= 1")
    if args.cycles > MAX_CYCLES:
        ap.error("--cycles 不得超过 %d" % MAX_CYCLES)

    pts, schedule = build(args.lo, args.hi, dur_lo, dur_hi,
                          args.dwell, args.no_dwell, cycles=args.cycles)
    problems, st = check(pts)

    span_lo = abs(args.lo)
    span_hi = abs(args.hi)
    print("轨迹：0° -> %+.0f° -> 0° -> %+.0f° -> 0°，段长 %.1f/%.1f/%.1f/%.1f s，dt=%.3f s"
          % (args.lo, args.hi, dur_lo, dur_lo, dur_hi, dur_hi, DT))
    # 首周期含 5 段驻留；后续周期接缝处不再重复驻留，只有 4 段
    dwell_s = 0.0 if (args.no_dwell or args.dwell <= 0.0) else args.dwell
    cycle_dur = 2.0 * dur_lo + 2.0 * dur_hi + 5.0 * dwell_s
    print("  周期数：%d（首周期 %.1f s，总时长 %.1f s）"
          % (args.cycles, cycle_dur, st["duration"]))
    print("  驻留：%s" % ("无" if (args.no_dwell or args.dwell <= 0.0)
                         else "每个落点 %.1f s" % args.dwell))
    print("  样点 %d，总时长 %.3f s" % (st["samples"], st["duration"]))
    print("  位置范围 %+.3f° ~ %+.3f°（P2 软限位范围 %+.0f° ~ %+.0f°）"
          % (st["pos_min_deg"], st["pos_max_deg"], JOINT_MIN_DEG, JOINT_MAX_DEG))
    theory_v_lo = 1.875 * math.radians(span_lo) / dur_lo
    theory_v_hi = 1.875 * math.radians(span_hi) / dur_hi
    theory_v = max(theory_v_lo, theory_v_hi)
    print("  |v| 峰值 %.4f rad/s（理论 %.4f；负向段 %.4f = 1.875*%.0f°/%.1fs，"
          "正向段 %.4f = 1.875*%.0f°/%.1fs）"
          % (st["vel_max"], theory_v, theory_v_lo, span_lo, dur_lo,
             theory_v_hi, span_hi, dur_hi))
    print("  |a| 峰值 %.4f rad/s²（理论 %.4f；负向段 %.4f，正向段 %.4f）"
          % (st["acc_max"],
             max(5.7735 * math.radians(span_lo) / dur_lo**2,
                 5.7735 * math.radians(span_hi) / dur_hi**2),
             5.7735 * math.radians(span_lo) / dur_lo**2,
             5.7735 * math.radians(span_hi) / dur_hi**2))
    ratio = st["vel_max"] / ID_LIMIT_VEL
    print("  速度外推：%.2f 倍于辨识轨迹上限 %.4f rad/s%s"
          % (ratio, ID_LIMIT_VEL, "   <-- 超 2 倍，b*v 不可靠" if ratio > 2.0 else ""))
    print("  前馈峰值估算 |tau_ff| <= %.3f Nm（关节端）-> 模组端 %.3f Nm，"
          "门限 %.2f，余量 %.2fx"
          % (st["tau_ff_max"], st["tau_ff_max"] / 2.0, MOTOR_TORQUE_LIMIT_NM,
             MOTOR_TORQUE_LIMIT_NM / (st["tau_ff_max"] / 2.0)))

    outside = []
    if st["pos_min_deg"] < IDENT_MIN_DEG:
        outside.append("%+.1f° 低于辨识下界 %+.1f°"
                       % (st["pos_min_deg"], IDENT_MIN_DEG))
    if st["pos_max_deg"] > IDENT_MAX_DEG:
        outside.append("%+.1f° 高于辨识上界 %+.1f°"
                       % (st["pos_max_deg"], IDENT_MAX_DEG))
    if outside:
        print("  [提示] 轨迹越出 P2 辨识区间 [%+.0f°, %+.0f°]：%s"
              % (IDENT_MIN_DEG, IDENT_MAX_DEG, "；".join(outside)))
        print("         越界部分的前馈属于拟合外推，A/B 对照改善量会混入外推误差。")
    else:
        print("  [提示] 轨迹完全落在 P2 辨识区间 [%+.0f°, %+.0f°] 内，无外推。"
              % (IDENT_MIN_DEG, IDENT_MAX_DEG))

    print("\n  理论时间表：")
    # 多周期只列第 1 个周期，后续周期只是整体平移同一个模板
    shown = [s for s in schedule if s[1] < cycle_dur - 0.5 * DT]
    for kind, t0, t1, q0, q1 in shown:
        print("    %-4s %7.3f ~ %7.3f s (%5.3f s)  %+7.2f° -> %+7.2f°  Δ%+7.2f°"
              % (kind, t0, t1, t1 - t0,
                 math.degrees(q0), math.degrees(q1), math.degrees(q1 - q0)))
    if args.cycles > 1:
        print("    ... 同上模板再重复 %d 次，每个周期整体平移 %.3f s"
              % (args.cycles - 1, cycle_dur))

    if problems:
        print("\n[失败] 不满足加载校验：", file=sys.stderr)
        for p in problems:
            print("  - " + p, file=sys.stderr)
        return 1

    if args.check:
        print("\n[--check] 校验通过，未写文件")
        return 0

    write(pts, args.output)
    print("\n[完成] 已写入 %s（%d 行）" % (args.output, len(pts)))
    return 0


if __name__ == "__main__":
    sys.exit(main())