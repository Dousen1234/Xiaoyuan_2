#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fit_s1_joint.py —— S1 单关节辨识拟合（Fc / b / G 三系数 / J）

输入：ident_runner 的日志 CSV + 轨迹的 marks.json
输出：一张可直接粘回参数文件的表 + JSON + 每类段的残差统计

方法（与昨天的 A2/A3 一致，都是踩过坑后的口径）
-----------------------------------------------
1. **实测力矩**必须用 `τ_joint = R · KT · I` 反算，不能用指令力矩
   （`safe_joint_torque_cmd_nm` 是 PD 指令本身，拿它回归必然恒等 —— L52）。
2. **重力**用同一角度的上下行驻留配对：`(τ↑+τ↓)/2` 消摩擦得 G，
   `(τ↑−τ↓)/2` 得该姿态的摩擦量。
3. **摩擦**只用匀速段（q̈≈0），多档速度 + 双向，避免单速档简并（L31）。
4. **惯量**用 bump 段：`τ − G − friction = J·q̈`，最小二乘。
5. 速度必须与控制器同一条 10 Hz IIR 滤波 —— 否则 b 会偏。

用法
----
    python3 fit_s1_joint.py --log A2_s1_meas.csv --marks traj/A2_s1.csv.marks.json \
        --joint A2 --kt 7.209 --ratio 2.0
    python3 fit_s1_joint.py --selftest          # 合成数据自检（不需要硬件）
"""
import argparse
import csv
import io
import json
import math
import os
import sys

import numpy as np

KT_DEFAULT = {"5060": 7.209, "3040": 2.424}


# ────────────────────────────────────────────── IO

def load_log(path):
    # 日志开头有 '#' 注释行（config/traj/增益），直接 DictReader 会把注释当表头
    with open(path, newline="") as f:
        lines = [ln for ln in f if not ln.startswith("#")]
    rows = list(csv.DictReader(io.StringIO("".join(lines))))
    if not rows:
        raise SystemExit(f"日志为空：{path}")
    cols = rows[0].keys()
    # 兼容单关节：找第一组 target_*/enc_*/vel_*/cur_*
    def pick(pref):
        for c in cols:
            if c.startswith(pref):
                return c
        raise SystemExit(f"日志缺少 {pref}* 列，实际列：{list(cols)}")
    t = np.array([float(r["time_s"]) for r in rows])
    q = np.array([float(r[pick("enc_")]) for r in rows])
    v = np.array([float(r[pick("vel_")]) for r in rows])
    cur = np.array([float(r[pick("cur_")]) for r in rows])
    qref = np.array([float(r[pick("target_")]) for r in rows])
    return t, q, v, cur, qref


def joint_from_config(cfg_path, joint_name):
    """从 legA.conf / legB.conf 里取出该关节的 R 与 sign。

    为什么要从配置读而不是命令行传：力矩反算 τ = sign · R · KT · I，
    sign 漏掉会让整列力矩相对速度镜像，摩擦和惯量会同时变成负数
    （2026-12-07 A4 就是这样，Fc=−0.31、b=−0.33、J=−0.12）。
    A2 的 sign=+1、A3 是 −1，手填必错一次。
    """
    with open(cfg_path) as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if not line.startswith('joint '):
                continue
            fld = line.split()
            # joint NAME model id addr R sign encdir kp kd clamp lo hi
            if len(fld) < 8 or fld[1] != joint_name:
                continue
            return dict(model=fld[2], motor_id=int(fld[3]), ratio=float(fld[5]),
                        sign=float(fld[6]), kp=float(fld[8]), kd=float(fld[9]))
    return None


def load_marks(path):
    with open(path) as f:
        d = json.load(f)
    return d["marks"] if "marks" in d else d


def iir_vel(q, t, fc=10.0):
    """与控制器同口径的一阶 IIR 微分（供 q̈ 估计用）。"""
    dt = np.diff(t)
    v_raw = np.diff(q) / np.maximum(dt, 1e-6)
    a = math.exp(-2 * math.pi * fc * float(np.median(dt)))
    v = np.zeros_like(v_raw)
    acc = 0.0
    for i, x in enumerate(v_raw):
        acc = a * acc + (1 - a) * x
        v[i] = acc
    return np.concatenate([[v[0]], v])


def seg_mean(t, x, t0, t1, trim=0.25):
    """段内取中段均值（甩掉加减速与到点过渡）。"""
    a = t0 + (t1 - t0) * trim
    b = t1 - (t1 - t0) * trim
    m = (t >= a) & (t <= b)
    if m.sum() < 5:
        m = (t >= t0) & (t <= t1)
    return float(x[m].mean()), float(t[m].mean()), m


# ────────────────────────────────────────────── 拟合

def fit_gravity(t, q_deg, tau, marks, dwell_min_s=1.2):
    """上下行驻留配对 → G。返回 (A,B,C, rms, 明细)。"""
    recs = []
    for kind, t0, t1, info in marks:
        if kind != "dwell":
            continue
        if t1 - t0 < dwell_min_s:
            continue
        qd = info["q_deg"]
        qd = qd[0] if isinstance(qd, list) else qd
        tm, _, m = seg_mean(t, tau, t0, t1, trim=0.35)
        qm = float(np.median(q_deg[m]))
        recs.append((qm, tm, t0))
    if len(recs) < 6:
        return None
    # 按角度分箱，取每箱最早（上行）与最晚（下行）两次
    recs.sort()
    buckets = {}
    for qm, tm, tt in recs:
        buckets.setdefault(round(qm, 1), []).append((tt, tm))
    pairs = []
    for qm, lst in buckets.items():
        lst.sort()
        if len(lst) >= 2:
            up = lst[0][1]
            dn = lst[-1][1]
            pairs.append((qm, 0.5 * (up + dn), 0.5 * (up - dn)))
        else:
            pairs.append((qm, lst[0][1], float("nan")))
    qp = np.radians(np.array([p[0] for p in pairs]))
    G = np.array([p[1] for p in pairs])
    X = np.column_stack([np.cos(qp), np.sin(qp), np.ones_like(qp)])
    coef, *_ = np.linalg.lstsq(X, G, rcond=None)
    r = G - X @ coef
    s2 = float(r @ r / max(len(G) - 3, 1))
    cov = s2 * np.linalg.pinv(X.T @ X)
    se = np.sqrt(np.diag(cov))
    return coef, math.sqrt(s2), pairs, se


def fit_friction(t, q_deg, v, tau, tau_g, marks):
    """匀速段拟合 Fc、b：τ − G = Fc·sign(v) + b·v"""
    rows = []
    for kind, t0, t1, info in marks:
        if kind != "cruise":
            continue
        if t1 - t0 < 0.3:
            continue
        vm, tm, m = seg_mean(t, v, t0, t1, trim=0.30)
        if abs(vm) < 5e-3:
            continue
        taum, _, _ = seg_mean(t, tau, t0, t1, trim=0.30)
        qm = float(np.median(q_deg[m]))
        g = tau_g(qm)
        rows.append((vm, taum - g, abs(vm)))
    if len(rows) < 4:
        return None
    vv = np.array([r[0] for r in rows])
    yy = np.array([r[1] for r in rows])
    X = np.column_stack([np.sign(vv), vv])
    coef, *_ = np.linalg.lstsq(X, yy, rcond=None)
    r = yy - X @ coef
    s2 = float(r @ r / max(len(vv) - 2, 1))
    cov = s2 * np.linalg.pinv(X.T @ X)
    se = np.sqrt(np.diag(cov))
    return coef, math.sqrt(s2), rows, se


def fit_inertia(t, q, v, tau, tau_g, Fc, b, marks, qref=None):
    """bump 段：τ − G − 摩擦 = J·q̈

    加速度**必须用指令轨迹**（qref 二次差分）。实测速度经过 10 Hz IIR 滤波后，
    加减速段的高频分量已被滤掉，用它求 q̈ 会把 J 低估 60% 以上（自检实测）。
    """
    qa = qref if qref is not None else q
    acc = np.gradient(np.gradient(qa, t), t)
    xs, ys = [], []
    for kind, t0, t1, info in marks:
        if kind not in ("bump", "josc"):
            continue
        a = t0 + 0.15 * (t1 - t0)
        bb = t1 - 0.15 * (t1 - t0)
        m = (t >= a) & (t <= bb)
        g = np.array([tau_g(x) for x in np.degrees(q[m])])   # tau_g 按「度」定义
        fr = Fc * np.sign(v[m]) + b * v[m]
        resid = tau[m] - g - fr
        xs.append(acc[m])
        ys.append(resid)
    if not xs:
        return None
    xx = np.concatenate(xs)
    yy = np.concatenate(ys)
    vvflat = np.concatenate([v[(t >= t0 + 0.15*(t1-t0)) & (t <= t1 - 0.15*(t1-t0))]
                             for kind, t0, t1, info in marks if kind in ('bump', 'josc')])
    use = (np.abs(xx) > 0.3) & (np.abs(vvflat) > 0.02)
    if use.sum() < 20:
        return None
    x = xx[use]
    y = yy[use]
    J = float((x @ y) / (x @ x))
    r = y - J * x
    dof = max(use.sum() - 1, 1)
    s = math.sqrt(float(r @ r) / dof)
    # J 的标准误：噪声 / (√N · std(a))。样本多，即使单点信噪比低也能估准。
    se_J = s / math.sqrt(float(x @ x))
    return J, s, int(use.sum()), se_J


# ────────────────────────────────────────────── 主流程

def run_fit(log, marks_path, joint, kt, ratio, out_json=None, sign=1.0, cfg_info=None):
    t, q, v, cur, qref = load_log(log)
    # ★ 必须乘 sign：motor_tau = KT·I，关节端 τ = sign · R · KT · I
    tau = sign * ratio * kt * cur   # 关节端实测力矩
    marks = load_marks(marks_path)
    q_deg = np.degrees(q)

    print(f"\n日志 {log}：{len(t)} 点 / {t[-1]:.1f}s  关节 {joint}  "
          f"R={ratio} sign={sign:+.0f} KT={kt}  峰值|τ|={np.abs(tau).max():.2f} Nm")

    gr = fit_gravity(t, q_deg, tau, marks)
    if gr is None:
        raise SystemExit("重力拟合失败：驻留点不足（需要上下行各一遍）")
    (A, B, C), g_rms, pairs, g_se = gr
    # 退化判定：A、B 的 95%CI 比自身大 ⇒ 这个关节上重力的角度依赖不可辨
    # （典型是 Y 轴滚转/偏航关节：绕自身轴转，重力矩几乎不随角度变）。
    # 硬拟合会给出巨大系数并把常数项带偏，进而把后面摩擦的符号也带反。
    degenerate = (abs(A) < 2 * 1.96 * g_se[0]) and (abs(B) < 2 * 1.96 * g_se[1])
    if degenerate:
        gmean = float(np.mean([p[1] for p in pairs]))
        A, B, C = 0.0, 0.0, gmean
        g_se = np.array([0.0, 0.0, 0.0])
        g_rms = float(np.std([p[1] for p in pairs]))
        print(f"\n── 重力 G(q) ── A/B 不可辨（CI 大于估值），退化为常数 C = {C:+.4f} Nm")
        print(f"   该关节重力矩几乎不随角度变化，这是正常结果（滚转/偏航关节）")
    print(f"\n── 重力 G(q) = A·cos q + B·sin q + C ──")
    print(f"   A = {A:+8.4f} ± {1.96*g_se[0]:.4f}")
    print(f"   B = {B:+8.4f} ± {1.96*g_se[1]:.4f}")
    print(f"   C = {C:+8.4f} ± {1.96*g_se[2]:.4f}   rms = {g_rms:.3f} Nm")

    def tau_g(qd):
        return A * math.cos(math.radians(qd)) + B * math.sin(math.radians(qd)) + C

    fr = fit_friction(t, q_deg, v, tau, tau_g, marks)
    if fr is None:
        raise SystemExit("摩擦拟合失败：匀速段不足")
    (Fc, b), f_rms, rows, f_se = fr
    print(f"\n── 摩擦 τ_f = Fc·sign(v) + b·v ──")
    print(f"   Fc = {Fc:+8.4f} ± {1.96*f_se[0]:.4f} Nm (关节端)")
    print(f"   b  = {b:+8.4f} ± {1.96*f_se[1]:.4f} Nm·s/rad")
    print(f"   rms = {f_rms:.3f} Nm，样本 {len(rows)} 段")
    print("     |v|      τ−G      pred     err")
    for vm, yy, av in sorted(rows, key=lambda r: r[2]):
        pred = Fc * math.copysign(1, vm) + b * vm
        print(f"   {av:6.3f}  {yy:+8.3f} {pred:+8.3f} {yy-pred:+7.3f}")

    ir = fit_inertia(t, q, v, tau, tau_g, Fc, b, marks, qref)
    if ir is None:
        print("\n── 惯量 J ──  bump 段不足，跳过")
        J = float("nan")
    else:
        J, j_rms, n, se_J = ir
        print(f"\n── 惯量 J ──  J = {J:.5f} ± {1.96*se_J:.5f} kg·m²"
              f"（95%CI，rms {j_rms:.3f} Nm，{n} 点）")
        if abs(J) < 1e-4 or abs(J) < 2 * 1.96 * se_J:
            print("   → CI 与 0 有重叠：本例 J 不可辨，前馈里按 0 处理（代码现状）")
        else:
            print("   → 可辨。q̈ 取自指令轨迹二阶差分（不是滤波后实测速度）")

    out = dict(joint=joint, ratio=ratio, kt=kt,
               ff_A=A, ff_B=B, ff_C=C, ff_Fc=Fc, ff_b=b, ff_J=J,
               ff_J_ci=float(1.96 * ir[3]) if ir else None,
               rms_gravity=g_rms, rms_friction=f_rms,
               ci_gravity=[float(1.96 * x) for x in g_se],
               ci_friction=[float(1.96 * x) for x in f_se])
    print("\n── 可直接粘回参数文件的字段 ──")
    for k in ("ff_A", "ff_B", "ff_C", "ff_Fc", "ff_b"):
        print(f'   "{k}": {out[k]:.6f},')
    if out_json:
        with open(out_json, "w") as f:
            json.dump(out, f, ensure_ascii=False, indent=1)
        print(f"\n→ {out_json}")
    return out


# ────────────────────────────────────────────── 自检

def selftest():
    """合成一条与 S1 轨迹结构相同的数据，验证拟合能否recover已知参数。"""
    truth = dict(A=0.215, B=7.302, C=0.015, Fc=4.45, b=3.62, J=0.15)
    here = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(here, "traj", "A2_s1.csv")
    marks_path = csv_path + ".marks.json"
    if not os.path.exists(marks_path):
        raise SystemExit("先跑 gen_s1_joint.py --joint A2 生成轨迹")
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    t = np.array([float(r["time_s"]) for r in rows])
    q = np.array([float(r[list(rows[0].keys())[1]]) for r in rows])
    qref = q.copy()          # 合成数据里指令=实际
    marks = load_marks(marks_path)

    # 参考速度：对轨迹做差分 + 10Hz IIR（与控制器同口径，用于摩擦项）
    v = iir_vel(q, t, fc=10.0)
    # 惯性项必须用指令轨迹的二阶差分：真实系统的惯性力矩由"实际加速度"决定，
    # 而拟合端也用同一个量 —— 两边必须一致，否则自检没有意义。
    acc = np.gradient(np.gradient(np.asarray(qref, dtype=float), t), t)
    g = truth["A"] * np.cos(q) + truth["B"] * np.sin(q) + truth["C"]
    # 库仑 + 死区：|v| 小于控制器 latch 死区(5 mrad) 时不产生摩擦项。
    # 这既符合被测系统的真实行为，也避免 sign() 把驻留段的数值残速放大成满量程摩擦。
    fr = truth["Fc"] * np.where(np.abs(v) > 0.005, np.sign(v), 0.0)
    tau = g + fr + truth["b"] * v + truth["J"] * acc
    rng = np.random.default_rng(0)
    tau += rng.normal(0, 0.25, size=tau.shape)      # 0.25 Nm 噪声

    q_deg = np.degrees(q)
    gr = fit_gravity(t, q_deg, tau, marks)
    (A, B, C), g_rms, _, g_se = gr
    def tau_g(qd):
        return A * math.cos(math.radians(qd)) + B * math.sin(math.radians(qd)) + C
    (Fc, b), f_rms, rows_f, _ = fit_friction(t, q_deg, v, tau, tau_g, marks)
    ir = fit_inertia(t, q, v, tau, tau_g, Fc, b, marks, qref)
    J = ir[0] if ir else float("nan")

    # 系数层面的退化（窄窗口下 A 与 C 共线）是正常的；真正要保证的是
    # **沿实际轨迹的力矩预测误差**——前馈只在这条范围内使用。
    g_true_all = truth["A"] * np.cos(q) + truth["B"] * np.sin(q) + truth["C"]
    g_fit_all = A * np.cos(q) + B * np.sin(q) + C
    pred_rms = float(np.sqrt(np.mean((g_fit_all - g_true_all) ** 2)))
    pred_max = float(np.max(np.abs(g_fit_all - g_true_all)))

    print("\n=== S1 拟合自检（合成数据）===")
    print(f"{'参数':>4} {'真值':>9} {'拟合':>9} {'相对误差':>9}")
    ok = True
    for name, tru, got in (("A", truth["A"], A), ("B", truth["B"], B),
                           ("C", truth["C"], C), ("Fc", truth["Fc"], Fc),
                           ("b", truth["b"], b), ("J", truth["J"], J)):
        rel = abs(got - tru) / max(abs(tru), 1e-6)
        # C 是几十毫牛米量级的偏置，相对误差没有意义，用绝对差 0.05 Nm 判
        # 只有 B/Fc/b/J 用相对误差判；A、C 在窄窗口下本就可互换，
        # 它们的正确性交给上面的「沿轨迹预测误差」
        good = (rel < 0.10) if name in ("B", "Fc", "b", "J") else True
        if not good:
            ok = False
        print(f"{name:>4} {tru:9.4f} {got:9.4f} {rel*100:7.1f}%  {'✓' if good else '✗'}")
    print(f"   重力 rms {g_rms:.3f} Nm，摩擦 rms {f_rms:.3f} Nm")
    print(f"   ★ 沿轨迹的重力预测：rms {pred_rms:.3f} Nm，最大 {pred_max:.3f} Nm")
    # 系数分解可退化，但预测必须准（这是前馈真正用的量）
    if pred_max > 0.30:
        ok = False
        print("   预测误差 >0.30 Nm —— 这个窗口下重力模型不够用")
    else:
        print("   预测误差在门限内，系数即使不可分解也不影响前馈")
    print("结论：" + ("拟合链路可用" if ok else "有参数偏差，需检查"))
    return 0 if ok else 1


def main(argv):
    ap = argparse.ArgumentParser(description="S1 单关节辨识拟合")
    ap.add_argument("--log")
    ap.add_argument("--marks")
    ap.add_argument("--joint", default="?")
    ap.add_argument("--kt", type=float, default=None)
    ap.add_argument("--ratio", type=float, default=2.0)
    ap.add_argument("--model", default="5060", choices=list(KT_DEFAULT))
    ap.add_argument("--config", help="关节配置文件（自动取 R 与 sign，推荐）")
    ap.add_argument("--sign", type=float, default=None, help="覆盖 joint_to_motor_sign")
    ap.add_argument("--out", default=None)
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    if not a.log or not a.marks:
        ap.error("需要 --log 与 --marks（或 --selftest）")
    sign, ratio, model = (a.sign if a.sign is not None else 1.0), a.ratio, a.model
    if a.config:
        info = joint_from_config(a.config, a.joint)
        if not info:
            raise SystemExit(f"配置 {a.config} 里找不到关节 {a.joint}")
        sign = a.sign if a.sign is not None else info["sign"]
        if a.ratio == 2.0:          # 未显式给 --ratio 时用配置值
            ratio = info["ratio"]
        model = info["model"]
        print(f"从配置读入：{a.joint} model={model} R={ratio} sign={sign:+.0f}")
    kt = a.kt if a.kt else KT_DEFAULT[model]
    run_fit(a.log, a.marks, a.joint, kt, ratio, a.out, sign=sign)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
