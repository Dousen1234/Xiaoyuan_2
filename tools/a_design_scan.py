#!/usr/bin/env python3
"""连贯尺蠖步态设计点扫描（x 轴前进 / -z 重力 / 25mm 立板）。

坐标系（与 URDF base_link 一致）：
  x = 前进方向；z = 上；重力 -z。
  A 腿髋在 x=+225mm（前腿），B 腿髋在 x=-225mm（后腿）。
  P1/P2 轴沿 -y ⇒ 腿在 x-z 矢状面内摆动，手爪沿 y 夹持 25mm 板厚。

输出：每个 (S, v, Tfly) 的 IK 可达性、关节角范围、峰速、峰加速度、
      单腿支撑相有效惯量、力矩（含实测摩擦）。
"""
import math
import sys
import numpy as np
import pinocchio as pin

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1)
EPS = math.atan2(D1, L4)


def ik(s, z):
    """s=前向偏置(mm, +x)，z=Y1 轴下方深度。返回 (q2,q3) rad。"""
    w = z - L1
    R = math.hypot(s, w)
    cq = (R * R - L2 * L2 - La * La) / (2.0 * L2 * La)
    if cq < -1.0 or cq > 1.0:
        return None
    qp = math.acos(cq)
    q3 = qp - EPS
    q2 = math.atan2(s, w) - math.atan2(La * math.sin(qp), L2 + La * math.cos(qp))
    return q2, q3


def s5(u):
    if u <= 0:
        return 0.0
    if u >= 1:
        return 1.0
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def ds5(u):
    if u <= 0 or u >= 1:
        return 0.0
    return 30.0 * u * u * (1.0 - u) * (1.0 - u)


def d2s5(u):
    if u <= 0 or u >= 1:
        return 0.0
    return 60.0 * u * (1.0 - u) * (1.0 - 2.0 * u)


def scan(S, v, Tfly, z_rail, lift, T_hand, dt=0.005):
    Tfix = 2.0 * S / v
    Tc = Tfix + Tfly
    n = int(round(Tc / dt))
    V = v / 1000.0        # m/s
    LIFT = lift / 1000.0
    t = np.arange(n) * dt
    s = np.zeros(n)
    sd = np.zeros(n)
    z = np.zeros(n)
    zd = np.zeros(n)
    for i, ti in enumerate(t):
        if ti < Tfix:
            s[i] = S - v * ti
            sd[i] = -v / 1000.0
            z[i] = z_rail
        else:
            u = (ti - Tfix) / Tfly
            s[i] = -S + 2 * S * s5(u)
            sd[i] = 2 * S / Tfly * ds5(u) / 1000.0
            z[i] = z_rail - lift * math.sin(math.pi * u) ** 2
            zd[i] = -lift * math.pi * math.sin(2 * math.pi * u) / Tfly / 1000.0

    q2 = np.zeros(n); q3 = np.zeros(n)
    bad = 0
    for i in range(n):
        r = ik(s[i], z[i])
        if r is None:
            bad += 1
            q2[i] = q3[i] = float('nan')
        else:
            q2[i], q3[i] = r
    if bad:
        return dict(ok=False, bad=bad, S=S, v=v, Tfly=Tfly)

    # IK 速度/加速度（中心差分，端点单侧）
    def grad(x):
        return np.gradient(x, dt)
    dq2, dq3 = grad(q2), grad(q3)
    ddq2, ddq3 = grad(dq2), grad(dq3)
    return dict(ok=True, S=S, v=v, Tfly=Tfly, Tfix=Tfix, Tc=Tc,
                Thand=Tfix - Tfly, D=Tfix / Tc,
                q2=(math.degrees(q2.min()), math.degrees(q2.max())),
                q3=(math.degrees(q3.min()), math.degrees(q3.max())),
                v2=math.degrees(np.abs(dq2).max()), v3=math.degrees(np.abs(dq3).max()),
                a2=math.degrees(np.abs(ddq2).max()), a3=math.degrees(np.abs(ddq3).max()),
                base_v=v * (Tfix) / Tc / 1000.0,   # 基座平均 = v·Tfix/Tc
                per_cycle_v=v * Tfix)


def qlim_report(S, v, Tfly, z_rail, lift):
    """返回关节限位余量（deg）。软限位 P1 ±110、P2 [-170,+50]。"""
    r = scan(S, v, Tfly, z_rail, lift, 0)
    if not r['ok']:
        return None
    m = {}
    m['P1_lo'] = r['q2'][0] - (-110.0)
    m['P1_hi'] = 110.0 - r['q2'][1]
    m['P2_lo'] = r['q3'][0] - (-170.0)
    m['P2_hi'] = 50.0 - r['q3'][1]
    return m


if __name__ == '__main__':
    print(f"La={La:.3f} eps={math.degrees(EPS):.3f}deg")
    print("\n=== 可达域（z_rail, |s|max, q3@s=0）===")
    for zr in (555, 560, 565, 570, 575, 580):
        smax = math.sqrt((L2 + La) ** 2 - (zr - L1) ** 2)
        q = ik(0, zr)
        print(f"  z={zr}  |s|max={smax:6.1f}  q2={math.degrees(q[0]):+7.2f} q3={math.degrees(q[1]):+7.2f}")

    print("\n=== S/v/Tfly 扫描（z=580, lift=5）===")
    print(f"{'S':>5}{'v':>6}{'Tfly':>7}{'Tfix':>7}{'Tc':>7}{'Thand':>7}{'D':>7}"
          f"{'base':>8}{'q2lo':>8}{'q2hi':>8}{'q3lo':>8}{'q3hi':>8}{'P1v':>7}{'P2v':>7}{'P2a':>8}")
    for v in (170, 190, 210, 225, 240):
        for S in (150, 165, 180, 195, 210):
            for Tfly in (1.20, 1.40, 1.60):
                r = scan(S, v, Tfly, 580.0, 5.0, 0)
                if not r['ok']:
                    continue
                if r['Thand'] < 0.6 or r['D'] <= 0.5:
                    continue
                print(f"{S:5d}{v:6d}{Tfly:7.2f}{r['Tfix']:7.3f}{r['Tc']:7.3f}{r['Thand']:7.3f}"
                      f"{r['D']:7.3f}{r['base_v']:8.3f}"
                      f"{r['q2'][0]:8.1f}{r['q2'][1]:8.1f}{r['q3'][0]:8.1f}{r['q3'][1]:8.1f}"
                      f"{r['v2']:7.1f}{r['v3']:7.1f}{r['a3']:8.0f}")
