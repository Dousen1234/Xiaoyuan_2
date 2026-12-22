#!/usr/bin/env python3
"""生成 Y1 关节四段往返的五次多项式点到点轨迹（前馈 A/B 对照实验用）。

目标形态（Y1 专用：对称落点 + 等长段）：
    0° -> +72° -> 0° -> -72° -> 0°
       6 s       6 s      6 s       6 s      合计 24 s
段间无驻留（可选用 --dwell 在每个落点插驻留）。

为什么先正后负：
    这是用户给 Y 轴的实测约定顺序。轨迹从 0° 起、先向正方向走到 +72°，
    再返回 0°、走到 -72°，最后回到 0°。

为什么幅度取 ±72°：
    Y1（J1）软限位 ±130°（机械 ±180°），约定辨识幅度为行程的 50%（±60°），
    对照实验取辨识幅度的 1.2 倍（±72°）以检验前馈的外推能力，
    同时距机械限位仍有 48° 余量。

为什么必须从 0° 起步：
    控制环第一拍的目标就是轨迹首点，没有 ramp 也没有软启动，
    而跟踪误差门禁从第一拍就生效。轨迹从 0° 起、在 0° 标零，
    首拍误差恒为 0，这是唯一能保证「一解抱闸就对齐」的形态。

Y 轴与 P 轴的关键差别：
    Y1 是直驱（CRA-RI30-40，减速比 101，motor_output_per_joint = 1.0），
    没有锥齿轮，所以关节端力矩 == 电机端力矩，不做 /2 换算。
    力矩上限是 3040 的 ±3.3 Nm 的 80% = 2.64 Nm（P 轴是 10.56 Nm）。

速度：五次多项式峰值速度 = 1.875 * |dq| / T，峰值加速度 = 5.7735 * |dq| / T²。
    72° / 6 s -> v 0.393 rad/s，a 0.2013 rad/s²
    全轨迹峰值 0.393 rad/s，是辨识轨迹速度上限 0.2200 rad/s 的 1.79 倍，
    b*v 项有轻度外推。

用法:
    python3 trajectory/gen/gen_p2p_traj_Y1.py                          # 0->+72->0->-72->0，段长 6/6/6/6，共 24s
    python3 trajectory/gen/gen_p2p_traj_Y1.py --check                  # 只校验并打印，不写文件
    python3 trajectory/gen/gen_p2p_traj_Y1.py --dwell 1.5              # 每个落点插 1.5s 驻留（共 30s）
    python3 trajectory/gen/gen_p2p_traj_Y1.py --dur 8                  # 四段统一放慢到 8s
    python3 trajectory/gen/gen_p2p_traj_Y1.py --pos-a 60 --pos-b -60   # 改用 ±60°
"""

import argparse
import math
import os
import sys

TRAJ_PATH = os.path.join("data_logger", "trajectories", "y_joint_trajectory_Y1.csv")
DT = 0.002  # 500 Hz，与控制环 200 Hz 对齐

# Y1（J1）关节端软限位范围（度）。
JOINT_MIN_DEG = -130.0  # 软限位（机械 ±180°，2026-12-06 统一）
JOINT_MAX_DEG = +130.0
# Y1 辨识轨迹覆盖区间（度）。对照轨迹越出这个范围的部分，
# 前馈属于拟合外推，A/B 改善量会混进外推误差，因此只做提示不强制。
IDENT_MIN_DEG = -60.0
IDENT_MAX_DEG = +60.0

# experiment_io::load() 的硬校验（include/taihu/experiment_io.h:44-48）
MAX_POS_RAD = 12.5
MAX_VEL_RAD_S = 18.0

KP = 40.0
KD = 2.0

# 前馈模型常数：Y1 尚未辨识，先全部为 0（0 前馈对照组的基准）。
# 跑完辨识轨迹并用 trajectory/gen/compute_feedforward.py 拟合后，把结果填到这里，
# 峰值估算才会反映真实前馈量。
FF_A = 0.0
FF_B = 0.0
FF_C = 0.0
FF_FC = 0.0
FF_B_VIS = 0.0
ID_LIMIT_VEL = 0.2200  # 辨识轨迹速度上限（Y1 实测 0.2200 rad/s）
# 与 tools/leg/y_joint_mit_test_Y1.cpp 的 max_command_motor_torque_nm 保持一致
# （3040 电机端 ±3.3 Nm 的 80%），只用于打印余量提示
MOTOR_TORQUE_LIMIT_NM = 2.64
# 多周期上限：20 周期时 Y1 最长 20*24 s=480 s
MAX_CYCLES = 20


def quintic(s):
    """归一化五次多项式 0->1，s in [0,1]。起终点 v=a=0。"""
    return 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5


def quintic_vel(s, dur):
    """d/dt quintic(s)，其中 s = t/dur。"""
    return (30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4) / dur


def build(pos_a_deg, pos_b_deg, dur_a, dur_b, dwell, no_dwell, mid_deg=0.0,
          cycles=1):
    """返回 (pts, schedule)。

    pts      : [(t, pos_rad, vel_rad_s), ...]，时间戳严格递增
    schedule : [(kind, t_start, t_end, q_start, q_end), ...] 理论时间表，
               运动段时长精确等于对应段的 dur，驻留段精确等于 dwell。

    落点序列固定为 0° -> a° -> 0° -> b° -> 0°，即先向 a 方向、再向 b 方向。
    Y1 的实测约定是先正后负，因此 a = +72、b = -72。
    从 0° 起步并回到 0° 收尾，首末拍误差都恒为 0。
    段时长按段索引取 [dur_a, dur_a, dur_b, dur_b]。

    cycles   : 连续重复的周期数。单周期首末拍都在 mid° 且 vel=0，因此
               周期衔接处天然 C2 连续，直接重复落点序列即可。
               时间戳跨周期连续累加，不重置。

    t 始终等于「最后已追加采样点的时刻」，每次追加前 t += DT，因此每段
    时长精确等于 dur/dwell（首点 t=0 单独放入 pts）。
    """
    a = math.radians(pos_a_deg)
    b = math.radians(pos_b_deg)
    mid = math.radians(mid_deg)
    waypoints = [mid, a, mid, b, mid]  # 5 个落点 -> 4 段运动
    durations = [dur_a, dur_a, dur_b, dur_b]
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
        description="生成 Y1 关节 0->a->0->b->0 四段往返的五次多项式轨迹"
                    "（默认 0->+72->0->-72->0，每段 6 s）")
    ap.add_argument("--pos-a", type=float, default=72.0,
                    help="第一落点（度），默认 +72，须落在 (0, %g)；轨迹先走这一段"
                         % JOINT_MAX_DEG)
    ap.add_argument("--pos-b", type=float, default=-72.0,
                    help="第二落点（度），默认 -72，须落在 (%g, 0)；轨迹后走这一段"
                         % JOINT_MIN_DEG)
    ap.add_argument("--dur", type=float, default=None,
                    help="四段运动时长统一设置（秒）。给定则覆盖 "
                         "--dur-a/--dur-b；默认不设，按 6/6/6/6")
    ap.add_argument("--dur-a", type=float, default=6.0,
                    help="第一落点两个往返段的时长（秒），默认 6")
    ap.add_argument("--dur-b", type=float, default=6.0,
                    help="第二落点两个往返段的时长（秒），默认 6")
    ap.add_argument("--dwell", type=float, default=0.0,
                    help="每个落点的驻留时长（秒），默认 0（严格按四段时长之和）")
    ap.add_argument("--no-dwell", action="store_true",
                    help="等价于 --dwell 0（保留为显式写法）")
    ap.add_argument("--cycles", type=int, default=1,
                    help="连续重复的周期数，默认 1")
    ap.add_argument("-o", "--output", default=TRAJ_PATH,
                    help="输出路径，默认 %s" % TRAJ_PATH)
    ap.add_argument("--check", action="store_true",
                    help="只校验并打印，不写文件")
    args = ap.parse_args()

    if not 0.0 < args.pos_a < JOINT_MAX_DEG:
        ap.error("--pos-a 必须在 (0, %g) 度之间（Y1 软限位上界 %g°）"
                 % (JOINT_MAX_DEG, JOINT_MAX_DEG))
    if not JOINT_MIN_DEG < args.pos_b < 0.0:
        ap.error("--pos-b 必须在 (%g, 0) 度之间（Y1 软限位下界 %g°）"
                 % (JOINT_MIN_DEG, JOINT_MIN_DEG))
    if args.dur is not None:
        if args.dur <= 0.0:
            ap.error("--dur 必须为正")
        dur_a = dur_b = args.dur
    else:
        dur_a, dur_b = args.dur_a, args.dur_b
        if dur_a <= 0.0:
            ap.error("--dur-a 必须为正")
        if dur_b <= 0.0:
            ap.error("--dur-b 必须为正")
    if args.dwell < 0.0:
        ap.error("--dwell 不能为负")
    if args.cycles < 1:
        ap.error("--cycles 必须 >= 1")
    if args.cycles > MAX_CYCLES:
        ap.error("--cycles 不得超过 %d" % MAX_CYCLES)

    pts, schedule = build(args.pos_a, args.pos_b, dur_a, dur_b,
                          args.dwell, args.no_dwell, cycles=args.cycles)
    problems, st = check(pts)

    span_a = abs(args.pos_a)
    span_b = abs(args.pos_b)
    print("轨迹：0° -> %+.0f° -> 0° -> %+.0f° -> 0°，段长 %.1f/%.1f/%.1f/%.1f s，dt=%.3f s"
          % (args.pos_a, args.pos_b, dur_a, dur_a, dur_b, dur_b, DT))
    # 首周期含 5 段驻留；后续周期接缝处不再重复驻留，只有 4 段
    dwell_s = 0.0 if (args.no_dwell or args.dwell <= 0.0) else args.dwell
    cycle_dur = 2.0 * dur_a + 2.0 * dur_b + 5.0 * dwell_s
    print("  周期数：%d（首周期 %.1f s，总时长 %.1f s）"
          % (args.cycles, cycle_dur, st["duration"]))
    print("  驻留：%s" % ("无" if (args.no_dwell or args.dwell <= 0.0)
                         else "每个落点 %.1f s" % args.dwell))
    print("  样点 %d，总时长 %.3f s" % (st["samples"], st["duration"]))
    print("  位置范围 %+.3f° ~ %+.3f°（Y1 软限位范围 %+.0f° ~ %+.0f°）"
          % (st["pos_min_deg"], st["pos_max_deg"], JOINT_MIN_DEG, JOINT_MAX_DEG))
    theory_v_a = 1.875 * math.radians(span_a) / dur_a
    theory_v_b = 1.875 * math.radians(span_b) / dur_b
    theory_v = max(theory_v_a, theory_v_b)
    print("  |v| 峰值 %.4f rad/s（理论 %.4f；正段 %.4f = 1.875*%.0f°/%.1fs，"
          "负段 %.4f = 1.875*%.0f°/%.1fs）"
          % (st["vel_max"], theory_v, theory_v_a, span_a, dur_a,
             theory_v_b, span_b, dur_b))
    print("  |a| 峰值 %.4f rad/s²（理论 %.4f；正段 %.4f，负段 %.4f）"
          % (st["acc_max"],
             max(5.7735 * math.radians(span_a) / dur_a**2,
                 5.7735 * math.radians(span_b) / dur_b**2),
             5.7735 * math.radians(span_a) / dur_a**2,
             5.7735 * math.radians(span_b) / dur_b**2))
    ratio = st["vel_max"] / ID_LIMIT_VEL
    print("  速度外推：%.2f 倍于辨识轨迹上限 %.4f rad/s%s"
          % (ratio, ID_LIMIT_VEL, "   <-- 超 2 倍，b*v 不可靠" if ratio > 2.0 else ""))
    if st["tau_ff_max"] <= 0.0:
        print("  前馈峰值估算：Y1 尚未辨识（FF_* 全为 0），本轨迹即 0 前馈对照组")
    else:
        print("  前馈峰值估算 |tau_ff| <= %.3f Nm（关节端 = 电机端，直驱）"
              "，门限 %.2f，余量 %.2fx"
              % (st["tau_ff_max"], MOTOR_TORQUE_LIMIT_NM,
                 MOTOR_TORQUE_LIMIT_NM / st["tau_ff_max"]))
    # 直驱力矩全部由 kp*误差 + kd*误差 分担，钳位 2.64 Nm 对应多大跟踪误差
    print("  钳位余量：kp=%.0f 下 %.2f Nm 允许 %.2f° 跟踪误差"
          % (KP, MOTOR_TORQUE_LIMIT_NM, math.degrees(MOTOR_TORQUE_LIMIT_NM / KP)))

    outside = []
    if st["pos_min_deg"] < IDENT_MIN_DEG:
        outside.append("%+.1f° 低于辨识下界 %+.1f°"
                       % (st["pos_min_deg"], IDENT_MIN_DEG))
    if st["pos_max_deg"] > IDENT_MAX_DEG:
        outside.append("%+.1f° 高于辨识上界 %+.1f°"
                       % (st["pos_max_deg"], IDENT_MAX_DEG))
    if outside:
        print("  [提示] 轨迹越出 Y1 辨识区间 [%+.0f°, %+.0f°]：%s"
              % (IDENT_MIN_DEG, IDENT_MAX_DEG, "；".join(outside)))
        print("         越界部分的前馈属于拟合外推，A/B 对照改善量会混入外推误差。")
    else:
        print("  [提示] 轨迹完全落在 Y1 辨识区间 [%+.0f°, %+.0f°] 内，无外推。"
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