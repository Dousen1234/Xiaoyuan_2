#!/usr/bin/env python3
"""可行域求解：给定手爪交接时间 H，求可达的最大基座速度。

硬约束
  1. IK 可达 + 雅可比条件数 < 12（防近奇异放大）
  2. P1/P2 峰速 ≤ VGATE（°/s）
  3. q3 ∈ [2°, 45°]（软限位 +50 留 5°，下限防过伸）
  4. P1 ∈ [-105°, +105°]
  5. 双支撑窗口 overlap = (Tfix - Tfly)/2 ≥ H（手爪交接必须落在窗口内）
  6. 落地/离地零滑移（世界系端点速度 = 0）

推导要点
  基座速度恒等于 v（支撑腿推动，全程不停）⇒ 基座平均速度 = v = 2S/Tfix。
  飞行相世界位移 W = 2S + v·Tfly；机体系 s(u) = -S + W·g(u) - v·Tfly·u。
"""
import math
import numpy as np

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1)
EPS = math.atan2(D1, L4)


def ik(s, z):
    w = z - L1
    R = math.hypot(s, w)
    cq = (R * R - L2 * L2 - La * La) / (2.0 * L2 * La)
    if cq < -1.0 or cq > 1.0:
        return None
    qp = math.acos(cq)
    return math.atan2(s, w) - math.atan2(La * math.sin(qp), L2 + La * math.cos(qp)), qp - EPS


def jac(q2, q3):
    qp = q3 + EPS
    t = q2 + qp
    a = L2 * math.cos(q2) + La * math.cos(t)
    b = La * math.cos(t)
    c = -(La * math.sin(t) + L2 * math.sin(q2))
    d = -La * math.sin(t)
    return a, b, c, d


def cond(q2, q3):
    a, b, c, d = jac(q2, q3)
    J = np.array([[a, b], [c, d]])
    s = np.linalg.svd(J, compute_uv=False)
    return s[0] / max(s[1], 1e-12)


def s5(u):
    return 0.0 if u <= 0 else (1.0 if u >= 1 else u ** 3 * (10 + u * (-15 + 6 * u)))


def ds5(u):
    return 0.0 if u <= 0 or u >= 1 else 30 * u * u * (1 - u) ** 2


def cycle_curves(S, v, Tfly, z_rail=580.0, lift=5.0, nsup=800, nfly=800):
    Tfix = 2.0 * S / v
    W = 2.0 * S + v * Tfly
    ts = np.linspace(0, 1, nsup, endpoint=False)
    uf = np.linspace(0, 1, nfly)
    s_sup = S - v * ts * Tfix
    sd_sup = np.full(nsup, -v)
    z_sup = np.full(nsup, z_rail)
    zd_sup = np.zeros(nsup)
    s_fly = np.array([-S + W * s5(u) - v * Tfly * u for u in uf])
    sd_fly = np.array([W * ds5(u) / Tfly - v for u in uf])
    z_fly = z_rail - lift * np.sin(np.pi * uf) ** 2
    zd_fly = -lift * np.pi * np.sin(2 * np.pi * uf) / Tfly
    s = np.concatenate([s_sup, s_fly])
    sd = np.concatenate([sd_sup, sd_fly])
    z = np.concatenate([z_sup, z_fly])
    zd = np.concatenate([zd_sup, zd_fly])
    return s, sd, z, zd, Tfix


def evaluate(S, v, Tfly, H, vgate=180.0, condgate=12.0, z_rail=580.0, lift=5.0):
    Tfix = 2.0 * S / v
    if Tfly <= 0.05:
        return None
    ov = (Tfix - Tfly) / 2.0
    if ov < H:
        return None
    s, sd, z, zd, _ = cycle_curves(S, v, Tfly, z_rail, lift)
    n = len(s)
    q2 = np.empty(n); q3 = np.empty(n)
    for i in range(n):
        r = ik(s[i], z[i])
        if r is None:
            return None
        q2[i], q3[i] = r
    q2d = np.degrees(q2); q3d = np.degrees(q3)
    if q3d.min() < 2.0 or q3d.max() > 45.0:
        return None
    if q2d.min() < -105.0 or q2d.max() > 105.0:
        return None
    cmax = 0.0
    dq2 = np.empty(n); dq3 = np.empty(n)
    for i in range(n):
        cc = cond(q2[i], q3[i])
        cmax = max(cmax, cc)
        a, b, c, d = jac(q2[i], q3[i])
        det = a * d - b * c
        dq2[i] = (sd[i] * d - b * zd[i]) / det
        dq3[i] = (a * zd[i] - sd[i] * c) / det
    if cmax > condgate:
        return None
    v2 = np.degrees(np.abs(dq2).max()); v3 = np.degrees(np.abs(dq3).max())
    if v2 > vgate or v3 > vgate:
        return None
    return dict(S=S, v=v, Tfly=Tfly, Tfix=Tfix, Tc=Tfix + Tfly, overlap=ov,
                q2=(q2d.min(), q2d.max()), q3=(q3d.min(), q3d.max()),
                v2=v2, v3=v3, cond=cmax,
                land_err=abs(sd[-1] + v), W=2 * S + v * Tfly)


def best_v(H, S_list, vgrid, Tfly_grid, **kw):
    out = []
    for S in S_list:
        for v in vgrid:
            Tfix = 2.0 * S / v
            for Tf in Tfly_grid:
                if Tf >= Tfix:
                    continue
                r = evaluate(S, v, Tf, H, **kw)
                if r:
                    out.append(r)
                    break
    return out


if __name__ == '__main__':
    print("=" * 108)
    print("手爪交接时间 H vs 可达基座速度（z=580, lift=5, 峰速门 180°/s, 条件数<12）")
    print("=" * 108)
    print("H 含义：双支撑窗口必须容纳【另一爪闭合确认 + 本爪张开完成】的串联时间")
    print("  现状每爪每动作 0.65s（换向静默0.35 + 动作0.30）")
    print("  · 串联安全（先确认再松）：H = 1.30s")
    print("  · 并行（两爪同时动，风险高）：H = 0.65s")
    print()
    Sl = np.arange(150, 220, 5.0)
    vg = np.arange(70, 245, 2.5)
    tg = np.arange(0.30, 2.60, 0.01)
    for H in (1.30, 0.90, 0.65, 0.45, 0.30, 0.20):
        r = best_v(H, Sl, vg, tg)
        if not r:
            print(f"  H={H:.2f}s → 无解")
            continue
        r.sort(key=lambda x: -x['v'])
        b = r[0]
        print(f"  H={H:.2f}s → 最大基座 {b['v']:.0f} mm/s  (S={b['S']:.0f} Tfly={b['Tfly']:.2f} "
              f"Tfix={b['Tfix']:.2f} Tc={b['Tc']:.2f} overlap={b['overlap']:.2f} "
              f"q3[{b['q3'][0]:.1f},{b['q3'][1]:.1f}] P1峰{b['v2']:.0f} P2峰{b['v3']:.0f})")
