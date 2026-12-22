#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""fit_s2_couple.py —— S2 双 P 关节耦合重力拟合

模型（A23 实机验证过的结构，二元）

    τ2 = A·sin(q2) + B·sin(q2+q3) + C2 + 摩擦
    τ3 =              B·sin(q2+q3) + C3 + 摩擦

为什么不能用「每关节 cos(q)+sin(q)」那种基
-------------------------------------------
那是"单关节、另一关节不动"下的等效写法。步态里 q2、q3 同时变，
重力矩实际是 (q2, q3) 的二元函数，用各自角度的 sin/cos 拟合只能得到
沿某条路径的曲线，无法外推（L57）。

估计方法
--------
每个姿态驻留 2 s，正序/逆序各来一遍：
    G_hat = (τ_pass1 + τ_pass2)/2     消掉摩擦的迟滞分量
    Δ     = (τ_pass1 − τ_pass2)/2     该姿态的摩擦/回差量（诊断用）
然后对 30 个姿态做线性最小二乘。B 会被两个关节各估一次，两者之差是很好的自检量。

用法
----
    python3 fit_s2_couple.py --log A23_s2_meas.csv --marks traj/A23_s2.csv.marks.json \
        --kt 7.209 --ratio 2.0 --out A23_s2_fit.json
    python3 fit_s2_couple.py --selftest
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


def load(path):
    with open(path, newline="") as f:
        lines = [ln for ln in f if not ln.startswith("#")]
    rows = list(csv.DictReader(io.StringIO("".join(lines))))
    cols = list(rows[0].keys())
    t = np.array([float(r["time_s"]) for r in rows])

    def pick(pref):
        m = [c for c in cols if c.startswith(pref)]
        if len(m) < 2:
            raise SystemExit(f"需要两个 {pref}* 列，实际 {m}")
        return m[0], m[1]

    c_enc = pick("enc_")
    c_cur = pick("cur_")
    q = [np.array([float(r[c]) for r in rows]) for c in c_enc]
    cur = [np.array([float(r[c]) for r in rows]) for c in c_cur]
    return t, q, cur


def joints_from_config(cfg_path):
    """取出配置里所有关节的 (name, model, ratio, sign)。两个 P 关节的 sign 可能不同
    （A2=+1、A3=−1），逐关节乘，不能统一用一个。"""
    out = {}
    with open(cfg_path) as f:
        for line in f:
            line = line.split('#', 1)[0].strip()
            if not line.startswith('joint '):
                continue
            fld = line.split()
            if len(fld) < 8:
                continue
            out[fld[1]] = dict(model=fld[2], motor_id=int(fld[3]),
                               ratio=float(fld[5]), sign=float(fld[6]))
    return out


def collect_poses(t, tau2, tau3, q2_deg, q3_deg, marks, dwell_min_s=1.2):
    """按姿态标签收集两次驻留的稳态力矩。"""
    buckets = {}
    for kind, t0, t1, info in marks:
        if kind != "pose":
            continue
        if t1 - t0 < dwell_min_s:
            continue
        qd = info["q_deg"]
        key = (round(qd[0], 1), round(qd[1], 1))
        a = t0 + 0.35 * (t1 - t0)
        b = t1 - 0.15 * (t1 - t0)
        m = (t >= a) & (t <= b)
        if m.sum() < 5:
            continue
        buckets.setdefault(key, []).append(
            (float(np.median(q2_deg[m])), float(np.median(q3_deg[m])),
             float(tau2[m].mean()), float(tau3[m].mean()), info.get("pass", 0)))
    recs = []
    for key, lst in buckets.items():
        if len(lst) < 2:
            continue
        lst.sort(key=lambda x: x[4])
        r1, r2 = lst[0], lst[-1]
        recs.append(dict(q2=0.5 * (r1[0] + r2[0]), q3=0.5 * (r1[1] + r2[1]),
                         G2=0.5 * (r1[2] + r2[2]), G3=0.5 * (r1[3] + r2[3]),
                         d2=0.5 * (r1[2] - r2[2]), d3=0.5 * (r1[3] - r2[3])))
    return recs


def fit(recs):
    q2 = np.radians([r["q2"] for r in recs])
    q3 = np.radians([r["q3"] for r in recs])
    s2 = np.sin(q2)
    s23 = np.sin(q2 + q3)
    G2 = np.array([r["G2"] for r in recs])
    G3 = np.array([r["G3"] for r in recs])

    X2 = np.column_stack([s2, s23, np.ones_like(s2)])
    c2, *_ = np.linalg.lstsq(X2, G2, rcond=None)
    r2 = G2 - X2 @ c2
    s2r = float(r2 @ r2 / max(len(G2) - 3, 1))
    se2 = np.sqrt(np.diag(s2r * np.linalg.pinv(X2.T @ X2)))

    X3 = np.column_stack([s23, np.ones_like(s23)])
    c3, *_ = np.linalg.lstsq(X3, G3, rcond=None)
    r3 = G3 - X3 @ c3
    s3r = float(r3 @ r3 / max(len(G3) - 2, 1))
    se3 = np.sqrt(np.diag(s3r * np.linalg.pinv(X3.T @ X3)))

    return dict(A=c2[0], B2=c2[1], C2=c2[2], B3=c3[0], C3=c3[1],
                rms2=math.sqrt(s2r), rms3=math.sqrt(s3r),
                se2=se2, se3=se3, n=len(recs),
                cond2=float(np.linalg.cond(X2)),
                d2rms=float(np.sqrt(np.mean([r["d2"] ** 2 for r in recs]))),
                d3rms=float(np.sqrt(np.mean([r["d3"] ** 2 for r in recs]))))


def run(log, marks_path, kt, ratio, out, signs=(1.0, 1.0)):
    t, q, cur = load(log)
    # ★ 关节端 τ = sign · R · KT · I，两个关节 sign 可能相反，必须各自乘
    tau2 = signs[0] * ratio * kt * cur[0]
    tau3 = signs[1] * ratio * kt * cur[1]
    q2d, q3d = np.degrees(q[0]), np.degrees(q[1])
    marks = json.load(open(marks_path))
    marks = marks["marks"] if "marks" in marks else marks

    recs = collect_poses(t, tau2, tau3, q2d, q3d, marks)
    if len(recs) < 8:
        raise SystemExit(f"可用姿态太少（{len(recs)}），检查 marks 与日志是否配套")
    r = fit(recs)

    print(f"\n耦合重力拟合：{r['n']} 个姿态（正逆各一遍），R={ratio} KT={kt} "
          f"sign=({signs[0]:+.0f},{signs[1]:+.0f})")
    print(f"  A  = {r['A']:+8.4f} ± {1.96*r['se2'][0]:.4f}   （sin q2 系数）")
    print(f"  B  = {r['B2']:+8.4f} ± {1.96*r['se2'][1]:.4f}   （sin(q2+q3) 系数，来自 A2）")
    print(f"  B' = {r['B3']:+8.4f} ± {1.96*r['se3'][0]:.4f}   （同一系数，来自 A3）")
    print(f"  C2 = {r['C2']:+8.4f}   C3 = {r['C3']:+8.4f}")
    print(f"  rms: A2 {r['rms2']:.3f} Nm   A3 {r['rms3']:.3f} Nm   条件数 {r['cond2']:.1f}")
    db = abs(r["B2"] - r["B3"])
    print(f"  B 与 B' 之差 {db:.3f} Nm", end="")
    if db > max(3 * (r["se2"][1] + r["se3"][0]), 0.25):
        print("  ✗ 两路不一致 → 检查 q3 方向/符号、或某一路的编码器零点")
    else:
        print("  ✓ 一致（两路互相验证通过）")
    print(f"  正逆迟滞 rms：A2 {r['d2rms']:.3f} Nm   A3 {r['d3rms']:.3f} Nm"
          f"（应接近摩擦量级；过大说明有回差或未稳定）")

    out_d = dict(A=r["A"], B=0.5 * (r["B2"] + r["B3"]), C2=r["C2"], C3=r["C3"],
                 B_from_A2=r["B2"], B_from_A3=r["B3"],
                 rms2=r["rms2"], rms3=r["rms3"], n=r["n"],
                 cond=r["cond2"], hysteresis2=r["d2rms"], hysteresis3=r["d3rms"])
    if out:
        json.dump(out_d, open(out, "w"), ensure_ascii=False, indent=1)
        print(f"→ {out}")
    print("\n可直接用于前馈（需代码支持二元重力项）：")
    print(f'  G_2 = {out_d["A"]:.6f}·sin(q2) + {out_d["B"]:.6f}·sin(q2+q3) + {out_d["C2"]:.6f}')
    print(f'  G_3 =                         {out_d["B"]:.6f}·sin(q2+q3) + {out_d["C3"]:.6f}')
    return out_d


def selftest():
    """合成耦合网格数据，验证能否还原 A/B/C。"""
    truth = dict(A=6.0662, B=1.2388, C2=0.05, C3=-0.12)
    here = os.path.dirname(os.path.abspath(__file__))
    csv_path = os.path.join(here, "traj", "A23_s2.csv")
    marks_path = csv_path + ".marks.json"
    if not os.path.exists(marks_path):
        raise SystemExit("先跑 gen_s2_couple.py --leg A 生成网格轨迹")
    with open(csv_path, newline="") as f:
        rows = list(csv.DictReader(f))
    cols = list(rows[0].keys())
    t = np.array([float(r["time_s"]) for r in rows])
    q2 = np.array([float(r[cols[1]]) for r in rows])
    q3 = np.array([float(r[cols[2]]) for r in rows])
    marks = json.load(open(marks_path))
    marks = marks["marks"] if "marks" in marks else marks

    G2 = truth["A"] * np.sin(q2) + truth["B"] * np.sin(q2 + q3) + truth["C2"]
    G3 = truth["B"] * np.sin(q2 + q3) + truth["C3"]
    rng = np.random.default_rng(1)
    tau2 = G2 + 2.0 * np.sign(np.gradient(q2, t)) + rng.normal(0, 0.12, len(t))
    tau3 = G3 + 1.5 * np.sign(np.gradient(q3, t)) + rng.normal(0, 0.10, len(t))

    recs = collect_poses(t, tau2, tau3, np.degrees(q2), np.degrees(q3), marks)
    r = fit(recs)
    print("\n=== S2 耦合拟合自检（合成数据）===")
    print(f"{'参数':>3} {'真值':>9} {'拟合':>9} {'误差':>9}")
    ok = True
    for name, tru, got in (("A", truth["A"], r["A"]), ("B", truth["B"], r["B2"]),
                           ("C2", truth["C2"], r["C2"]), ("C3", truth["C3"], r["C3"])):
        rel = abs(got - tru) / max(abs(tru), 1e-6)
        good = abs(got - tru) < 0.06 if name.startswith("C") else rel < 0.05
        ok = ok and good
        print(f"{name:>3} {tru:9.4f} {got:9.4f} {rel*100:7.1f}%  {'✓' if good else '✗'}")
    print(f"  姿态数 {r['n']}，条件数 {r['cond2']:.1f}，rms {r['rms2']:.3f}/{r['rms3']:.3f} Nm")
    print("结论：" + ("耦合拟合链路可用" if ok else "有偏差，需检查"))
    return 0 if ok else 1


def main(argv):
    ap = argparse.ArgumentParser(description="S2 双 P 耦合重力拟合")
    ap.add_argument("--log")
    ap.add_argument("--marks")
    ap.add_argument("--kt", type=float, default=None)
    ap.add_argument("--ratio", type=float, default=2.0)
    ap.add_argument("--model", default="5060", choices=list(KT_DEFAULT))
    ap.add_argument("--out", default=None)
    ap.add_argument("--config", help="关节配置（自动取 R 与两路 sign）")
    ap.add_argument("--selftest", action="store_true")
    a = ap.parse_args(argv)
    if a.selftest:
        return selftest()
    if not a.log or not a.marks:
        ap.error("需要 --log 与 --marks（或 --selftest）")
    kt, ratio, signs = (a.kt or KT_DEFAULT[a.model]), a.ratio, (1.0, 1.0)
    if a.config:
        js = joints_from_config(a.config)
        names = list(js)
        names.sort()
        if len(names) < 2:
            raise SystemExit(f"配置 {a.config} 里关节不足两个")
        n2, n3 = names[0], names[1]
        ratio = js[n2]["ratio"]
        signs = (js[n2]["sign"], js[n3]["sign"])
        kt = a.kt or KT_DEFAULT[js[n2]["model"]]
        print(f"从配置读入：{n2}(sign{signs[0]:+.0f}) / {n3}(sign{signs[1]:+.0f})  R={ratio}")
    run(a.log, a.marks, kt, ratio, a.out, signs)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
