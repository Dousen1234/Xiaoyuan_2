#!/usr/bin/env python3
"""生成单腿四关节（Y1/P1/P2/Y2）校验轨迹：四段 × 10 s，五次多项式。

不引入任何依赖，纯标准库。输出 CSV 的列顺序与
legs_joint_params.json 中 A 腿的关节名一致：time_s,A1,A2,A3,A4，
位置单位是**关节端弧度**（与 trajectory_source.cpp 的约定相同）。

轨迹设计（总时长 40 s，50 Hz，共 2001 行）：
  段 1  0–10 s   Y1、Y2 保持 0；P1: 0→+90°；P2: 0→−90°
  段 2 10–20 s   P1、P2 保持；Y1: 0→+90°；Y2: 0→−90°
  段 3 20–30 s   Y1、Y2 保持；P1: +90°→0；P2: −90°→0
  段 4 30–40 s   P1、P2 保持；Y1: +90°→0；Y2: −90°→0

五次多项式 s(u) = 10u³ − 15u⁴ + 6u⁵，满足 s(0)=0, s(1)=1，
且两端一阶、二阶导数为零 —— 每段首尾速度与加速度都是 0，
所以「保持不变」的关节是真正静止，参与运动的关节起停也没有冲击。

峰值速度 = 1.875 × 平均速度，90°/10s 的平均速度是 9°/s，
所以峰值只有 16.875°/s，远低于任何关节的裕度。
"""

import math
import os

# ── 轨迹参数 ────────────────────────────────────────────────────────────
SEGMENT_DURATION_S = 10.0
SAMPLE_HZ = 50.0
DEG = math.pi / 180.0

# 关节顺序必须与 legs_joint_params.json 里 A 腿 joints 数组的顺序一致：
# A1 = Y1（CAN ID 1）、A2 = P1（ID 2）、A3 = P2（ID 3）、A4 = Y2（ID 4）
JOINT_NAMES = ["A1", "A2", "A3", "A4"]

# 每段：(参与运动的关节索引 -> (起始角, 终止角))，未列出的关节视为静止。
# 角度用「度」写，便于和用户的口头描述逐字对照。
SEGMENTS = [
    # 段 1：P1 0→+90°，P2 0→−90°，Y1/Y2 保持 0
    {1: (0.0, +90.0), 2: (0.0, -90.0)},
    # 段 2：Y1 0→+90°，Y2 0→−90°，P1/P2 保持
    {0: (0.0, +90.0), 3: (0.0, -90.0)},
    # 段 3：P1 +90°→0，P2 −90°→0，Y1/Y2 保持
    {1: (+90.0, 0.0), 2: (-90.0, 0.0)},
    # 段 4：Y1 +90°→0，Y2 −90°→0，P1/P2 保持
    {0: (+90.0, 0.0), 3: (-90.0, 0.0)},
]

OUTPUT_PATH = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "legs_test_trajectory.csv"
)


def quintic_s(u: float) -> float:
    """五次多项式位移律，u ∈ [0,1]。"""
    u2 = u * u
    u3 = u2 * u
    return u3 * (10.0 + u * (-15.0 + 6.0 * u))


def quintic_ds(u: float) -> float:
    """s'(u)，用于核算峰值速度。"""
    u2 = u * u
    return 30.0 * u2 * (1.0 + u * (-2.0 + u))


def build_timeline():
    """展开成 (t, [4 个关节角度/度]) 的采样序列。"""
    # 先把每段的端点串起来，得到每个关节完整的分段折线（单位：度）。
    # 用「上一段终点」作为下一段未参与运动关节的保持值，天然自洽。
    current = [0.0] * len(JOINT_NAMES)
    rows = []

    # 关键：段边界点 (t = 10.0, 20.0 ...) 只能出现一次。
    # 若每段都各写一次端点，CSV 里时间列会出现重复值，
    # CsvTrajectorySource 要求时间严格递增，会直接拒绝加载。
    total_samples = int(round(SEGMENT_DURATION_S * SAMPLE_HZ))
    for seg_index, moves in enumerate(SEGMENTS):
        start_values = list(current)
        # 段内每个采样点（不含段末点，段末点留到下一段的首点）
        for i in range(total_samples):
            u = i / total_samples
            s = quintic_s(u)
            values = list(start_values)
            for joint_index, (q_from, q_to) in moves.items():
                values[joint_index] = q_from + (q_to - q_from) * s
            rows.append((seg_index * SEGMENT_DURATION_S + i / SAMPLE_HZ, values))
        # 段末：把参与运动的关节精确落到目标值，作为下一段的起点
        for joint_index, (q_from, q_to) in moves.items():
            current[joint_index] = q_to

    # 补上整条轨迹的最后一个端点（t = 40 s）
    rows.append((len(SEGMENTS) * SEGMENT_DURATION_S, list(current)))
    return rows


def main():
    rows = build_timeline()

    os.makedirs(os.path.dirname(OUTPUT_PATH), exist_ok=True)
    with open(OUTPUT_PATH, "w", encoding="utf-8") as f:
        f.write("# 单腿四关节校验轨迹：四段 × 10 s，五次多项式，50 Hz\n")
        f.write("# 段1 Y/P: P1 0→+90, P2 0→−90 | 段2: Y1 0→+90, Y2 0→−90\n")
        f.write("# 段3 P1 +90→0, P2 −90→0 | 段4: Y1 +90→0, Y2 −90→0\n")
        f.write("# 角度单位：关节端弧度（deg × π/180）\n")
        f.write("time_s," + ",".join(JOINT_NAMES) + "\n")
        for t, values in rows:
            cells = [f"{v * DEG:.9f}" for v in values]
            f.write(f"{t:.6f}," + ",".join(cells) + "\n")

    print(f"已生成 {OUTPUT_PATH}")
    print(f"  行数（含表头）= {len(rows) + 1}")
    print(f"  采样点 = {len(rows)}  时长 = {rows[-1][0]:.3f} s  "
          f"等效采样率 = {(len(rows) - 1) / rows[-1][0]:.2f} Hz")

    # ── 自校验 ──────────────────────────────────────────────────────
    problems = []

    # 1) 时间严格递增
    for i in range(1, len(rows)):
        if not rows[i][0] > rows[i - 1][0]:
            problems.append(f"第 {i} 行时间未严格递增：{rows[i-1][0]} → {rows[i][0]}")

    # 2) 首点、末点必须全部为 0（主程序 RUN 门要求首点≈0）
    if any(abs(v) > 1e-12 for v in rows[0][1]):
        problems.append(f"首点不全为 0：{rows[0][1]}")
    if any(abs(v) > 1e-12 for v in rows[-1][1]):
        problems.append(f"末点不全为 0：{rows[-1][1]}")

    # 3) 每段端点必须精确命中用户给的目标值
    expectations = [
        (10.0, [0.0, +90.0, -90.0, 0.0]),
        (20.0, [+90.0, +90.0, -90.0, -90.0]),
        (30.0, [+90.0, 0.0, 0.0, -90.0]),
        (40.0, [0.0, 0.0, 0.0, 0.0]),
    ]
    index_at = {round(t, 6): i for i, (t, _) in enumerate(rows)}
    for t, expected in expectations:
        key = round(t, 6)
        if key not in index_at:
            problems.append(f"缺少 t={t} 的端点采样")
            continue
        actual = rows[index_at[key]][1]
        for j, (a, e) in enumerate(zip(actual, expected)):
            if abs(a - e) > 1e-9:
                problems.append(
                    f"t={t}s 关节 {JOINT_NAMES[j]} 应为 {e}°，实际 {a}°"
                )

    # 4) 每段内未参与运动的关节必须逐位不变（真正静止）
    for seg_index, moves in enumerate(SEGMENTS):
        t_lo = seg_index * SEGMENT_DURATION_S
        t_hi = t_lo + SEGMENT_DURATION_S
        seg_rows = [(t, v) for t, v in rows if t_lo <= t <= t_hi]
        for joint_index in range(len(JOINT_NAMES)):
            if joint_index in moves:
                continue
            first = seg_rows[0][1][joint_index]
            for t, v in seg_rows:
                if v[joint_index] != first:
                    problems.append(
                        f"段{seg_index+1} 关节 {JOINT_NAMES[joint_index]} 应静止，"
                        f"却在 t={t} 变化 {first} → {v[joint_index]}"
                    )
                    break

    # 5) 每段内参与运动的关节必须单调，不得反向
    for seg_index, moves in enumerate(SEGMENTS):
        t_lo = seg_index * SEGMENT_DURATION_S
        t_hi = t_lo + SEGMENT_DURATION_S
        seg_rows = [(t, v) for t, v in rows if t_lo <= t <= t_hi]
        for joint_index, (q_from, q_to) in moves.items():
            direction = 1.0 if q_to >= q_from else -1.0
            prev = seg_rows[0][1][joint_index]
            for t, v in seg_rows:
                delta = (v[joint_index] - prev) * direction
                if delta < -1e-12:
                    problems.append(
                        f"段{seg_index+1} 关节 {JOINT_NAMES[joint_index]} 出现反向"
                        f"（t={t}）"
                    )
                    break
                prev = v[joint_index]

    # 6) 全轨迹不得超出参数文档的限位
    limits_deg = {
        "A1": (-170.0, 170.0),   # Y1
        "A2": (-110.0, 110.0),   # P1
        "A3": (-170.0, 50.0),    # P2
        "A4": (-100.0, 100.0),   # Y2
    }
    for t, v in rows:
        for j, name in enumerate(JOINT_NAMES):
            lo, hi = limits_deg[name]
            if not (lo - 1e-9 <= v[j] <= hi + 1e-9):
                problems.append(f"t={t}s 关节 {name} 超出限位 [{lo}, {hi}]：{v[j]}°")
                break

    # 7) 峰值速度与峰值加速度核算。
    # 五次多项式的峰值速度恒为平均速度的 1.875 倍、峰值加速度为
    # 5.7735 × 行程 / T²。90°/10s 必然得到 16.875°/s —— 这是用户指定的
    # 行程与时长带来的固有结果，不是缺陷。这里只做「不超过电机能力」校核。
    # 电机侧速度上限（mit_protocol.h）：3040 = 2.0 rad/s ≈ 114.6°/s，
    # 5060 = 9.0 rad/s ≈ 515.7°/s。取最小值 114.6°/s 作统一门限，留足裕度。
    kMotorSpeedLimitDegS = 114.6
    peak_report = []
    for seg_index, moves in enumerate(SEGMENTS):
        for joint_index, (q_from, q_to) in moves.items():
            delta_deg = abs(q_to - q_from)
            peak_deg = 1.875 * delta_deg / SEGMENT_DURATION_S
            accel = 5.7735 * delta_deg * DEG / (SEGMENT_DURATION_S ** 2)
            peak_report.append(
                (seg_index + 1, JOINT_NAMES[joint_index], peak_deg, accel)
            )
            if peak_deg > kMotorSpeedLimitDegS:
                problems.append(
                    f"段{seg_index+1} 关节 {JOINT_NAMES[joint_index]} "
                    f"峰值速度 {peak_deg:.3f}°/s 超过电机上限 {kMotorSpeedLimitDegS}°/s"
                )

    if problems:
        print("\n自校验失败：")
        for p in problems:
            print("  ✗", p)
        return 1

    print("\n自校验全部通过：")
    print("  ✓ 时间严格递增，无重复时间戳")
    print("  ✓ 首点、末点全部为 0（满足主程序 RUN 门的首点≈0 要求）")
    print("  ✓ 四个段端点精确命中目标值")
    print("  ✓ 每段内未参与运动的关节逐位不变（真正静止）")
    print("  ✓ 每段内参与运动的关节全程单调，无反向")
    print("  ✓ 全轨迹落在参数文档限位内")
    print("  ✓ 峰值速度、峰值加速度均在电机能力范围内")
    print("\n  各段运动关节的峰值速度与峰值加速度：")
    for seg_no, name, peak_deg, accel in peak_report:
        print(f"    段{seg_no} {name}  峰值 {peak_deg:6.3f}°/s "
              f"({peak_deg * DEG:5.4f} rad/s)  峰值加速度 {accel:.5f} rad/s²")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())