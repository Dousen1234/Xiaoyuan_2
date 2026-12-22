#!/usr/bin/env python3
"""生成四段往返的五次多项式点到点轨迹（前馈 A/B 对照实验用）。

目标形态：
    0° -> +60° -> 0° -> -60° -> 0°
四段运动，每段 5 s，合计 20 s，段间无驻留（可选用 --dwell 加）。

可选驻留段的作用（不是凑时间）：
    静止时 v=0，前馈只剩 G(q)。用驻留段的实测保持力矩可以直接核对
    重力项 ff_A/ff_B/ff_C 的符号与幅度，是验证辨识结果最直接的手段。
    需要这个核对时加 --dwell 2 即可，但总时长会相应变长。

速度：五次多项式峰值速度 = 1.875 * |dq| / T。
    60°/5s -> 0.3927 rad/s = 辨识数据上限 0.2400 的 1.64 倍。
    b*v 是唯一需要外推的项，1.64 倍可接受；若改成 3 s 会到 2.73 倍，不推荐。

用法:
    python3 trajectory/gen/gen_p2p_traj_P1.py              # 0->+60->0->-60->0，每段 5s，共 20s
    python3 trajectory/gen/gen_p2p_traj_P1.py --check      # 只校验并打印，不写文件
    python3 trajectory/gen/gen_p2p_traj_P1.py --dwell 2    # 每个落点插 2s 驻留（共 28s）
    python3 trajectory/gen/gen_p2p_traj_P1.py --amp 40 --dur 5
"""

import argparse
import math
import os
import sys

TRAJ_PATH = os.path.join("data_logger", "trajectories", "p_joint_trajectory_P1.csv")
DT = 0.002  # 500 Hz，与控制环 200 Hz 对齐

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
# 与 tools/leg/p_joint_mit_test_P1.cpp 的 max_command_motor_torque_nm 保持一致
# （模组端 5060 ±13.2 Nm 的 80%），只用于打印余量提示
MOTOR_TORQUE_LIMIT_NM = 10.56
# 多周期上限：20 周期时 P1 最长 20*4*5 s=400 s、CSV 约 20 万行
MAX_CYCLES = 20


def quintic(s):
    """归一化五次多项式 0->1，s in [0,1]。起终点 v=a=0。"""
    return 10.0 * s**3 - 15.0 * s**4 + 6.0 * s**5


def quintic_vel(s, dur):
    """d/dt quintic(s)，其中 s = t/dur。"""
    return (30.0 * s**2 - 60.0 * s**3 + 30.0 * s**4) / dur


def build(amp_deg, dur, dwell, no_dwell, cycles=1):
    """返回 (pts, schedule)。

    pts      : [(t, pos_rad, vel_rad_s), ...]，时间戳严格递增
    schedule : [(kind, t_start, t_end, q_start, q_end), ...] 理论时间表，
               运动段时长精确等于 dur，驻留段精确等于 dwell。

    cycles   : 连续重复的周期数。单周期是 0->+A->0->-A->0 一个完整来回，
               首末拍都在 0° 且 vel=0，因此周期衔接处天然 C2 连续，
               直接重复落点序列即可，不需要在接缝补任何过渡段。
               时间戳跨周期连续累加，不重置。

    t 始终等于「最后已追加采样点的时刻」，每次追加前 t += DT，因此每段
    时长精确等于 dur/dwell（首点 t=0 单独放入 pts）。
    """
    amp = math.radians(amp_deg)
    waypoints = [0.0, +amp, 0.0, -amp, 0.0]  # 5 个落点 -> 4 段运动
    pts = [(0.0, 0.0, 0.0)]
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
            # 接缝处的 0° 在上一周期末尾已驻留过，不重复插驻留段
            if not no_dwell and not (cycle > 0 and i == 0):
                hold(dwell, q)
            if i < len(waypoints) - 1:
                move(q, waypoints[i + 1], dur)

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
        description="生成 0->+A->0->-A->0 四次往返的五次多项式轨迹")
    ap.add_argument("--amp", type=float, default=60.0,
                    help="往返幅度（度），默认 60，上限 70")
    ap.add_argument("--dur", type=float, default=5.0,
                    help="每段运动时长（秒），默认 5")
    ap.add_argument("--dwell", type=float, default=0.0,
                    help="每个落点的驻留时长（秒），默认 0（严格按 4 段×dur）")
    ap.add_argument("--no-dwell", action="store_true",
                    help="等价于 --dwell 0（保留为显式写法）")
    ap.add_argument("--cycles", type=int, default=1,
                    help="连续重复的周期数，默认 1（单周期 0->+A->0->-A->0）")
    ap.add_argument("-o", "--output", default=TRAJ_PATH,
                    help="输出路径，默认 %s" % TRAJ_PATH)
    ap.add_argument("--check", action="store_true",
                    help="只校验并打印，不写文件")
    args = ap.parse_args()

    if not 0.0 < args.amp <= 70.0:
        ap.error("--amp 必须在 (0, 70] 度之间（软限位 ±110°，2026-12-06 统一；70° 为保守辨识幅度上限）")
    if args.dur <= 0.0:
        ap.error("--dur 必须为正")
    if args.dwell < 0.0:
        ap.error("--dwell 不能为负")
    if args.cycles < 1:
        ap.error("--cycles 必须 >= 1")
    if args.cycles > MAX_CYCLES:
        ap.error("--cycles 不得超过 %d（否则样点 %d 行、实机需跑 %.0f 分钟，"
                 "CSV 约 %.0f MB）"
                 % (MAX_CYCLES, args.cycles * 4 * int(round(args.dur / DT)) + 1,
                    args.cycles * 4 * args.dur / 60.0,
                    args.cycles * 4 * args.dur * 500 * 80 / 1e6))

    pts, schedule = build(args.amp, args.dur, args.dwell, args.no_dwell,
                          args.cycles)
    problems, st = check(pts)

    # 首周期含 5 段驻留；后续周期接缝处不再重复驻留，只有 4 段
    dwell_s = 0.0 if (args.no_dwell or args.dwell <= 0.0) else args.dwell
    cycle_dur = 4.0 * args.dur + 5.0 * dwell_s

    print("轨迹：0° -> %+.0f° -> 0° -> %+.0f° -> 0°，每段 %.1f s，dt=%.3f s"
          % (args.amp, -args.amp, args.dur, DT))
    print("  周期数：%d（首周期 %.1f s，总时长 %.1f s）"
          % (args.cycles, cycle_dur, st["duration"]))
    print("  驻留：%s" % ("无" if (args.no_dwell or args.dwell <= 0.0)
                         else "每个落点 %.1f s" % args.dwell))
    print("  样点 %d，总时长 %.3f s" % (st["samples"], st["duration"]))
    print("  位置范围 %+.3f° ~ %+.3f°" % (st["pos_min_deg"], st["pos_max_deg"]))
    print("  |v| 峰值 %.4f rad/s（理论 1.875*|dq|/T = %.4f）"
          % (st["vel_max"], 1.875 * math.radians(args.amp) / args.dur))
    print("  |a| 峰值 %.4f rad/s²" % st["acc_max"])
    ratio = st["vel_max"] / ID_LIMIT_VEL
    print("  速度外推：%.2f 倍于辨识上限 %.4f rad/s%s"
          % (ratio, ID_LIMIT_VEL, "   <-- 超 2 倍，b*v 不可靠" if ratio > 2.0 else ""))
    print("  前馈峰值估算 |tau_ff| <= %.3f Nm（关节端）-> 模组端 %.3f Nm，"
          "门限 %.2f，余量 %.2fx"
          % (st["tau_ff_max"], st["tau_ff_max"] / 2.0, MOTOR_TORQUE_LIMIT_NM,
             MOTOR_TORQUE_LIMIT_NM / (st["tau_ff_max"] / 2.0)))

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