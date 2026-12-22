#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""gen_s1_joint.py —— S1 单关节辨识：把一个关节的多段激励拼成**一条连续轨迹**。

设计目标（用户要求）
--------------------
「只需运行一次就完成一个关节的参数辨识」：
    smoke（符号链）→ 重力阶梯（G + Fc）→ 超低速蠕变（Stribeck）
    → 多档低速（b）→ 高速（b 的真实性）→ 加减速 bump（J）
全部首尾相接成一条 CSV，段间在 0° 静止 2 s，只解一次抱闸、只回零一次。

产出（可直接喂 ident_runner）
------------------------------
    <name>_s1.csv               表头 time_s,<name>
    <name>_s1.csv.marks.json    每段的 [t0,t1] 与参数（拟合脚本按它切段）

用法
----
    python3 gen_s1_joint.py --joint A2
    python3 gen_s1_joint.py --leg A            # A1..A4 全出
    python3 gen_s1_joint.py --joint B3 -o out  # 自定义输出目录
"""
import argparse
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from traj_lib import Traj, D2R, R2D, self_check, write_csv_named, write_marks, report

# ─────────────────────────────────────────── 关节参数表
# soft   : 软限位 (lo, hi)，来自 params/legs_joint_params.json
# win    : 辨识窗口 (lo, hi)，必须落在 soft 内且满足余量
# gate   : 跟踪误差门。用户 2026-12-07 裁决：步态与辨识统一 5°
# clamp  : 电机端钳位 Nm
# G      : 现有重力基线 (A, B, C) 关节端 Nm，仅用于力矩预算
# Fc/b/J : 力矩预算用的保守口径（关节端）
# idx    : 配置/参数文件里的关节名（ident_runner 的表头要用它）
JOINTS = {
    "A1": dict(idx="A1", model="3040", motor_id=1, addr="-",  ratio=1.0,
               # 3040 模组额定 ±3.3 Nm。A1/A4 实测 PD 瞬态到 2.65 Nm 就把 2.64 的上限顶穿了，
               # 所以钳位按模组额定值 3.3 设（2026-12-07 用户裁决）。
               soft=(-130.0, 130.0), win=(-25.0, 25.0), gate=5.0, clamp=3.3,
               # ★ 辨识增益不是步态增益：kp 60/kd 3 在 6 Hz 自激（见 seg_low 注释），
               #   降到 25/1.2 使刚体模态降到 3.9 Hz，离滤波/延迟带足够远。
               #   Fc/b/G/J 是物理量，与用哪组 kp/kd 无关。
               kp=25, kd=1.2, G=(0.013, 0.004, -0.012), Fc=0.40, b=0.35, J=0.04,
               vmax=0.25, vhi=(0.25, 0.35)),
    "A2": dict(idx="A2", model="5060", motor_id=2, addr=1,    ratio=2.0,
               # ★ 窗口按「两腿互相不撞」收紧，不是按软限位：
               #   髋距仅 450 mm，A2 后摆 q2=−50° 时足端 x=−105，离 B 腿轴线 −225 只剩 120 mm；
               #   而 B2 因足端 +70 偏置，正向 +50° 时足端 x=+195，离 A 腿轴线只剩 30 mm。
               #   两腿统一取 [−48, +32]：与另一腿最近 132 mm，且完整覆盖步态包络 [−37,+7]。
               soft=(-110.0, 110.0), win=(-48.0, 32.0), gate=5.0, clamp=13.5,
               kp=180, kd=10, G=(0.215, 7.302, 0.015), Fc=5.0, b=8.0, J=0.60,
               vhi=(0.8, 1.2)),
    "A3": dict(idx="A3", model="5060", motor_id=3, addr=2,    ratio=2.0,
               soft=(-170.0, 50.0),  win=(-114.0, 38.0), gate=5.0, clamp=13.5,
               kp=120, kd=7, G=(0.559, 1.105, -0.026), Fc=2.31, b=6.0, J=0.50,
               vhi=(0.8, 1.2)),
    "A4": dict(idx="A4", model="3040", motor_id=4, addr="-",  ratio=1.0,
               soft=(-130.0, 130.0), win=(-25.0, 25.0), gate=5.0, clamp=3.3,
               kp=40, kd=2,  G=(0.006, -0.008, -0.005), Fc=0.50, b=0.40, J=0.12,
               vhi=(0.6, 0.9)),
}
# B 腿机械口径与 A 腿相同，仅编码器地址不同；重力基线未辨识，先沿用 A 腿做预算
for k in ("A1", "A2", "A3", "A4"):
    b = dict(JOINTS[k])
    b["idx"] = "B" + k[1]
    if k in ("A2", "A3"):
        b["addr"] = 3 if k == "A2" else 4
    if k == "A2":
        # B 腿与 A 腿用同一窗口（足端 +70 偏置使两者不严格镜像，
        # 但 [−48,+32] 对两条腿都满足 ≥130 mm 间隙，且参数可直接横向比较）
        b["win"] = (-48.0, 32.0)
        b["G"] = (0.0, 7.5, 0.0) if k == "A2" else (0.0, 1.4, 0.0)
    JOINTS["B" + k[1]] = b


def G_of(q_rad, G):
    A, B, C = G
    return A * math.cos(q_rad) + B * math.sin(q_rad) + C


# ─────────────────────────────────────────── 各元件

def seg_smoke(tr, jd, amp=10.0):
    """冒烟：验证符号链、编码器方向、限位。±10° 慢速。"""
    tr.dwell(0.0, 1.0, tag="smoke")
    for q in (amp, 0.0, -amp, 0.0):
        tr.sweep(tr.qs[-1][0] * R2D, q, 0.10, 0.28, tag="smoke")
        tr.dwell(q, 1.0, tag="smoke")


def seg_ladder(tr, jd, n_step=8, dwell=2.0, vc=0.22):
    """重力阶梯：窗口内等分 n_step 段，上行一遍、下行一遍。

    上下行在同一角度各驻留一次 ⇒ (τ↑+τ↓)/2 消摩擦得 G，(τ↑−τ↓)/2 得 Fc。
    """
    lo, hi = jd["win"]
    grid = [lo + (hi - lo) * i / (n_step - 1) for i in range(n_step)]
    tr.sweep(tr.qs[-1][0] * R2D, lo, vc, 0.30, tag="ladder")
    tr.dwell(lo, dwell, tag="dwell")
    for seq in (grid[1:], list(reversed(grid[:-1]))):
        for q in seq:
            tr.sweep(tr.qs[-1][0] * R2D, q, vc, 0.30, tag="ladder")
            tr.dwell(q, dwell, tag="dwell")
    tr.sweep(tr.qs[-1][0] * R2D, 0.0, vc, 0.30, tag="ladder")
    tr.dwell(0.0, 1.5, tag="dwell")


def seg_creep(tr, jd, vc=0.008, span=12.0):
    """超低速蠕变：破静摩擦、看 Stribeck 负斜率段。窗口须 ≥3× 死区。"""
    lo, hi = jd["win"]
    span = min(span, (hi - lo) * 0.5)
    tr.dwell(0.0, 1.5, tag="creep")
    for q in (-span, 0.0):
        tr.sweep(tr.qs[-1][0] * R2D, q, vc, 0.05, tag="creep")
        tr.dwell(q, 1.5, tag="dwell")


def seg_low(tr, jd):
    """多档低速匀速往返：b 的主体数据。单速档会简并（A3 的教训）。

    ★ 高速档按关节封顶（jd["vmax"]）：Y 关节的 kp/J 比偏高，刚体模态约 6 Hz，
      正落在 10 Hz 速度滤波 + 环路延迟最伤的频段。实测 A1 在 0.5 rad/s 时
      进入 6 Hz 自激振荡，速度在 1~24°/s 间来回摆、kd·v 冲到 2.8 Nm，
      总指令 3.37 Nm 顶穿 3.3 钳位（2026-12-07 两次失败同一位置）。
      Y 关节封顶 0.25 rad/s：步态里 Y 轴恒为 0，高速段对它没有信息价值。
    """
    lo, hi = jd["win"]
    span_max = min(-lo, hi) * 0.9
    vmax = jd.get("vmax", 0.50)
    for vc, frac, amax in ((0.02, 0.07, 0.10), (0.05, 0.15, 0.15),
                           (0.12, 0.33, 0.28), (0.22, 0.66, 0.28),
                           (vmax, 1.00, 1.0)):
        span = span_max * frac
        tr.dwell(0.0, 1.2, tag="dwell")
        for q in (-span, 0.0):
            tr.sweep(tr.qs[-1][0] * R2D, q, vc, amax, tag="cruise")
            tr.dwell(q, 1.2, tag="dwell")


def seg_high(tr, jd):
    """高速段：裁决 b 是否真如低速拟合值（Stribeck 下降）。

    ★ 速度上限按关节给（jd["vhi"]）：Y 关节 kp/kd 小、钳位只有 3.3 Nm，
      1.2 rad/s 时 PD 瞬态实测顶到 2.65 Nm（占 2.64 的 100%），已发生过一次
      保护性停机。Y 关节降到 0.6/0.9 rad/s，P 关节保持 0.8/1.2（钳位 27 Nm 富余）。
    """
    lo, hi = jd["win"]
    v1, v2 = jd.get("vhi", (0.8, 1.2))
    tr.dwell(0.0, 1.5, tag="dwell")
    for vc, span, amax in ((v1, min(-lo, hi) * 0.95, 1.5),
                           (v2, min(-lo, hi) * 0.5, 2.5)):
        for q in (-span, 0.0):
            tr.sweep(tr.qs[-1][0] * R2D, q, vc, amax, tag="cruise")
            tr.dwell(q, 1.2, tag="dwell")


def seg_bumps(tr, jd, amp_deg=4.0, dur=0.35, n_cycle=8):
    """惯量 J 的激励：短程往复 p2p。

    为什么不用"三角速度 bump"：位移 = 1.5·vc²/a0，a0=2 时惯性力矩只有
    J·a ≈ 0.15×2 = 0.3 Nm，与力矩测量噪声（~0.25 Nm）同量级，J 会被噪声吃掉。

    改用短程 p2p：a_pk = 5.7735·Δq/dur²，Δq=8°、dur=0.35 s ⇒ a_pk ≈ 6.6 rad/s²，
    惯性力矩升到 ~1 Nm（信噪比 4 倍）。同时端点速度天然为 0，不会激起反向冲击。
    在 3 个姿态各做 8 个往复，姿态间可分离 G 与 J 的耦合。
    """
    lo, hi = jd["win"]
    half = min(-lo, hi)
    poses = [0.0, -0.55 * half, 0.30 * half]
    tr.dwell(0.0, 1.2, tag="dwell")
    for pose in poses:
        assert pose - amp_deg >= jd["win"][0] and pose + amp_deg <= jd["win"][1], \
            f"J 往复姿态 {pose:.1f}° ± {amp_deg}° 越辨识窗口"
        tr.sweep(tr.qs[-1][0] * R2D, pose, 0.4, 1.0, tag="ramp")
        tr.dwell(pose, 1.2, tag="dwell")
        for k in range(n_cycle):
            tgt = pose + (amp_deg if k % 2 == 0 else -amp_deg)
            tr.p2p(tr.qs[-1][0] * R2D, tgt, dur, tag="josc")
        tr.p2p(tr.qs[-1][0] * R2D, pose, dur, tag="josc")
        tr.dwell(pose, 1.0, tag="dwell")
    tr.sweep(tr.qs[-1][0] * R2D, 0.0, 0.4, 1.0, tag="ramp")
    tr.dwell(0.0, 1.2, tag="dwell")


def build_park(leg, hold_s=12.0):
    """全关节归零轨迹：四个关节目标全 0，保持 hold_s。

    上机第一步必须先跑这条：不参与测试的三个关节必须归零，
    否则腿的起始构型不确定，「扫掠包络」的前提不成立（envelope.py 手算的是
    其余关节归零时的包络）。跑这条同时也把四个编码器/电机反馈都验一遍。
    """
    tr = Traj(n=4)
    tr.dwell([0.0, 0.0, 0.0, 0.0], hold_s, tag="park")
    tr.finish([0.0, 0.0, 0.0, 0.0])
    return tr, [f"{leg}1", f"{leg}2", f"{leg}3", f"{leg}4"]


def build_smoke(name, amp=10.0):
    """只跑冒烟段：±10° 慢速，验证方向、编码器、限位、无碰撞。
    首次上机/换关节/换腿时先跑这条，确认无误再跑完整 S1。"""
    jd = JOINTS[name]
    tr = Traj(n=1)
    seg_smoke(tr, jd, amp=amp)
    tr.finish(0.0)
    return tr, jd


# ─────────────────────────────────────────── 拼接

def build(name, gap_s=2.0):
    jd = JOINTS[name]
    tr = Traj(n=1)
    seg_smoke(tr, jd)
    seg_ladder(tr, jd)
    seg_creep(tr, jd)
    seg_low(tr, jd)
    seg_high(tr, jd)
    seg_bumps(tr, jd)
    tr.finish(0.0)
    return tr, jd


def budget(tr, jd, e_assumed_deg=1.0):
    """逐样点估算关节端力矩并与钳位比。

    必须包含 **PD 项**：实测 A1 在 52°/s 段撞穿 2.64 Nm 上限，而当时只算
    「重力+摩擦+惯量」只有 0.67 Nm（29%）。真正的尖峰来自 kp·误差 + kd·速度差。
    这里按 1° 的典型跟踪误差估 kp·e（kd 项无法先验估计，只能靠实跑暴露）。
    """
    clamp_joint = jd["clamp"] * jd["ratio"]
    pd = jd["kp"] * math.radians(e_assumed_deg)
    peak, at = 0.0, (0, 0, 0)
    for i in range(1, len(tr.ts) - 1):
        a = (tr.vs[i + 1][0] - tr.vs[i - 1][0]) / (tr.ts[i + 1] - tr.ts[i - 1])
        v = tr.vs[i][0]
        q = tr.qs[i][0]
        fc = jd["Fc"] if abs(v) > 1e-6 else 0.0
        t = abs(G_of(q, jd["G"]) + fc + jd["b"] * v + jd["J"] * a) + pd
        if t > peak:
            peak, at = t, (q * R2D, v, a)
    return peak, peak / clamp_joint, at


def main(argv):
    ap = argparse.ArgumentParser(description="S1 单关节辨识轨迹（多段拼成一条）")
    ap.add_argument("--joint", help="A1/A2/A3/A4/B1/B2/B3/B4")
    ap.add_argument("--leg", choices=("A", "B"), help="整条腿四个关节全出")
    ap.add_argument("--park", action="store_true", help="只生成全关节归零轨迹")
    ap.add_argument("--smoke", action="store_true",
                    help="只生成十几秒的冒烟轨迹（±10° 慢速，用于首次上机确认方向/编码器/无碰撞）")
    ap.add_argument("-o", "--outdir", default=os.path.join(os.path.dirname(
        os.path.abspath(__file__)), "traj"))
    ap.add_argument("--gap", type=float, default=2.0)
    a = ap.parse_args(argv)

    if a.park:
        if not a.leg:
            ap.error("--park 需要 --leg")
        tr, cols = build_park(a.leg)
        os.makedirs(a.outdir, exist_ok=True)
        path = os.path.join(a.outdir, f"{a.leg}_park.csv")
        write_csv_named(path, tr, cols)
        write_marks(path + ".marks.json", tr, extra=dict(leg=a.leg, kind="park"))
        print(f"[ OK ] {a.leg}_park：{len(tr.ts)} 点 {tr.ts[-1]:.0f}s，"
              f"四关节目标全 0 → {path}")
        return 0

    if a.smoke:
        names = [a.joint] if a.joint else ([f"{a.leg}{i}" for i in (1, 2, 3, 4)] if a.leg else [])
        if not names:
            ap.error("--smoke 需要 --joint 或 --leg")
        os.makedirs(a.outdir, exist_ok=True)
        for n in names:
            tr, jd = build_smoke(n)
            path = os.path.join(a.outdir, f"{n}_smoke.csv")
            write_csv_named(path, tr, [jd["idx"]])
            write_marks(path + ".marks.json", tr,
                        extra=dict(joint=n, ident_idx=jd["idx"], kind="smoke"))
            print(f"[ OK ] {n}_smoke：{len(tr.ts)} 点 {tr.ts[-1]:.1f}s  "
                  f"±10°/0.10 rad/s → {path}")
        return 0

    names = []
    if a.joint:
        names = [a.joint]
    elif a.leg:
        names = [f"{a.leg}{i}" for i in (1, 2, 3, 4)]
    else:
        ap.error("给 --joint 或 --leg")
    for n in names:
        if n not in JOINTS:
            ap.error(f"未知关节 {n}")

    os.makedirs(a.outdir, exist_ok=True)
    print("  * τ预算 = |重力+摩擦+惯量| + kp·1°（已含 PD 估算；kd 瞬态无法先验）")
    print(f"{'关节':>4} {'点数':>7} {'时长':>8} {'范围°':>16} {'v峰':>6} {'a峰':>7} "
          f"{'余量上/下':>11} {'τ预算*':>8} {'钳位%':>6}")
    for n in names:
        tr, jd = build(n, a.gap)
        s = self_check(tr, n, soft=[jd["soft"]], gate=jd["gate"],
                       ratio=[jd["ratio"]])
        pk, frac, at = budget(tr, jd)
        r = s["joints"][0]
        print(f"{n:>4} {s['n']:7d} {s['dur']:7.1f}s [{r['qmin']:+6.1f},{r['qmax']:+6.1f}] "
              f"{r['vmax']:6.2f} {r['amax']:7.1f} "
              f"{r['m_hi']:5.0f}/{r['m_lo']:<5.0f} {pk:7.2f} {frac*100:5.0f}%")
        path = os.path.join(a.outdir, f"{n}_s1.csv")
        write_csv_named(path, tr, [jd["idx"]])
        write_marks(path + ".marks.json", tr,
                    extra=dict(joint=n, ident_idx=jd["idx"], gap_s=a.gap,
                               window=list(jd["win"]), gate=jd["gate"],
                               tau_peak_nm=pk, clamp_frac=frac,
                               tau_at_deg=at[0]))
        if frac > 0.85:
            print(f"       ⚠ {n} 力矩预算 {frac*100:.0f}% 偏高，建议降速")
        print(f"       → {path}")
        # 段时窗
        for kind, t0, t1, info in tr.marks:
            if kind in ("smoke", "ladder", "creep", "cruise", "bump") and abs(t1 - t0) > 1.0:
                pass
        segs = {}
        for kind, t0, t1, info in tr.marks:
            segs.setdefault(kind, []).append((t0, t1))
        print("       段时窗：" + "  ".join(
            f"{k}[{v[0][0]:.1f}~{v[-1][1]:.1f}]" for k, v in segs.items()
            if k in ("smoke", "ladder", "creep", "cruise", "bump")))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
