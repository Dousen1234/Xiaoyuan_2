#!/usr/bin/env python3
"""快速可行域求解（向量化）。

时序约束（从爪的实际动作反推，不是拍的）：
  A 腿在本周期 t=Tfix 松爪 → 张开 → 换向静默 → 闭合，必须在下一次抓板 t=Tc 前完成。
  张开/闭合各 T_act，静默 T_settle ⇒ 需要 Tfly ≥ T_act + T_settle + T_act。
  双支撑窗 overlap = (Tfix - Tfly)/2 ≥ T_verify（A 抓稳后 B 才许松）。
  基座速度 = v = 2S/Tfix（全程不停，另一腿推着走）。
"""
import math
import numpy as np

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1)
EPS = math.atan2(D1, L4)


def ik_vec(s, z):
    w = z - L1
    R2 = s * s + w * w
    cq = (R2 - L2 * L2 - La * La) / (2.0 * L2 * La)
    bad = (cq < -1.0) | (cq > 1.0)
    cq = np.clip(cq, -1.0, 1.0)
    qp = np.arccos(cq)
    q3 = qp - EPS
    q2 = np.arctan2(s, w) - np.arctan2(La * np.sin(qp), L2 + La * np.cos(qp))
    return q2, q3, bad


def s5v(u):
    u = np.clip(u, 0.0, 1.0)
    return u ** 3 * (10 + u * (-15 + 6 * u))


def ds5v(u):
    u = np.clip(u, 0.0, 1.0)
    return 30 * u * u * (1 - u) ** 2


def evaluate(S, v, Tfly, z_rail=580.0, lift=5.0, nsup=400, nfly=400):
    Tfix = 2.0 * S / v
    if Tfly <= 0.15 or Tfly >= Tfix:
        return None
    W = 2.0 * S + v * Tfly
    ts = np.linspace(0, 1, nsup, endpoint=False)
    uf = np.linspace(0, 1, nfly)
    s = np.concatenate([S - v * ts * Tfix, -S + W * s5v(uf) - v * Tfly * uf])
    sd = np.concatenate([np.full(nsup, -v), W * ds5v(uf) / Tfly - v])
    z = np.concatenate([np.full(nsup, z_rail), z_rail - lift * np.sin(np.pi * uf) ** 2])
    zd = np.concatenate([np.zeros(nsup), -lift * np.pi * np.sin(2 * np.pi * uf) / Tfly])
    q2, q3, bad = ik_vec(s, z)
    if bad.any():
        return None
    qp = q3 + EPS
    t12 = q2 + qp
    a = L2 * np.cos(q2) + La * np.cos(t12)
    b = La * np.cos(t12)
    c = -(La * np.sin(t12) + L2 * np.sin(q2))
    d = -La * np.sin(t12)
    det = a * d - b * c
    if (np.abs(det) < 1e-6).any():
        return None
    dq2 = (sd * d - b * zd) / det
    dq3 = (a * zd - sd * c) / det
    q2d = np.degrees(q2); q3d = np.degrees(q3)
    sv = np.linalg.svd(np.stack([np.stack([a, b]), np.stack([c, d])]).transpose(2, 0, 1),
                       compute_uv=False)
    cond = (sv[:, 0] / np.maximum(sv[:, 1], 1e-12)).max()
    return dict(S=S, v=v, Tfly=Tfly, Tfix=Tfix, Tc=Tfix + Tfly,
                overlap=(Tfix - Tfly) / 2.0,
                q2=(q2d.min(), q2d.max()), q3=(q3d.min(), q3d.max()),
                v2=np.degrees(np.abs(dq2).max()), v3=np.degrees(np.abs(dq3).max()),
                cond=cond, land=(sd[-1] + v), W=W,
                s_min=s.min(), s_max=s.max())


def search(t_claw, t_verify, vgate=180.0, condgate=15.0, z_rail=580.0, lift=5.0):
    """给定手爪节拍，求最大基座速度（零滑移 + 限位 + 限速）。"""
    best = None
    for S in np.arange(140, 215, 1.0):
        if 580.0 - L1 <= 0:
            continue
        smax = math.sqrt((L2 + La) ** 2 - (z_rail - L1) ** 2)
        if S > smax - 2.0:
            continue
        for Tfly in np.arange(t_claw, t_claw + 1.6, 0.01):
            Tfix_min = Tfly + 2.0 * t_verify
            v = 2.0 * S / Tfix_min
            if v > 300 or v < 40:
                continue
            r = evaluate(S, v, Tfly, z_rail, lift)
            if r is None:
                continue
            if r['q3'][0] < 2.0 or r['q3'][1] > 45.0:
                continue
            if r['q2'][0] < -105 or r['q2'][1] > 105:
                continue
            if r['v2'] > vgate or r['v3'] > vgate:
                continue
            if r['cond'] > condgate:
                continue
            if best is None or r['v'] > best['v']:
                best = r
    return best


if __name__ == '__main__':
    print("=" * 116)
    print("手爪节拍 → 最大基座速度（z=580 lift=5 零滑移 峰速门180°/s 条件数<15 q3∈[2,45]）")
    print("=" * 116)
    print(f"{'T_claw':>8}{'T_verify':>9}{'v_max':>8}{'S':>6}{'Tfly':>7}{'Tfix':>7}{'Tc':>6}{'overlap':>8}"
          f"{'q2范围':>16}{'q3范围':>16}{'P1峰':>7}{'P2峰':>7}")
    for t_claw, t_ver in ((1.30, 0.35), (0.95, 0.35), (0.90, 0.30), (0.75, 0.25), (0.65, 0.20)):
        b = search(t_claw, t_ver)
        if not b:
            print(f"{t_claw:8.2f}{t_ver:9.2f}   无解")
            continue
        print(f"{t_claw:8.2f}{t_ver:9.2f}{b['v']:8.1f}{b['S']:6.0f}{b['Tfly']:7.2f}{b['Tfix']:7.3f}"
              f"{b['Tc']:6.2f}{b['overlap']:8.2f}"
              f"{f'[{b[chr(113)+chr(50)][0]:+.0f},{b[chr(113)+chr(50)][1]:+.0f}]':>16}"
              f"{f'[{b[chr(113)+chr(51)][0]:+.0f},{b[chr(113)+chr(51)][1]:+.0f}]':>16}"
              f"{b['v2']:7.0f}{b['v3']:7.0f}")
