#!/usr/bin/env python3
"""连贯尺蠖步态设计点评估（修正版）。

修正两点相对旧版方案：
  (1) 基座平均速度 = v（另一腿全程支撑推着走），不是 v·Tfix/Tc。
  (2) 摆动相必须让足端【世界速度在两端为 0】：离地不跳变、落地不滑移。
      旧 s5 剖面两端机体系速度为 0 ⇒ 世界速度为 +v ⇒ 落地以 v 滑入。

摆动相在世界系中从旧锚点走到新锚点，位移 = 2S + v·Tfly，两端静止。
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


def s5(u):
    return 0.0 if u <= 0 else (1.0 if u >= 1 else u * u * u * (10 + u * (-15 + 6 * u)))


def ds5(u):
    return 0.0 if u <= 0 or u >= 1 else 30 * u * u * (1 - u) ** 2


def profile(S, v, Tfly, z_rail, lift, n=None):
    """返回 t, 机体系 s(t), 机体系 sdot(t), z(t)（全周期 Tc）。"""
    Tfix = 2.0 * S / v
    Tc = Tfix + Tfly
    if n is None:
        n = int(round(Tc / 0.002))
    t = np.linspace(0, Tc, n, endpoint=False)
    s = np.zeros(n); sd = np.zeros(n); zz = np.full(n, z_rail); zd = np.zeros(n)
    for i, ti in enumerate(t):
        if ti < Tfix:
            s[i] = S - v * ti
            sd[i] = -v
        else:
            u = (ti - Tfix) / Tfly
            # 世界系位移走 s5：世界位置 = s + v·t；两端相对速度须为 -v
            # 令 g(u)=世界位移/总位移，总位移 W = 2S + v*Tfly
            W = 2 * S + v * Tfly
            world = W * s5(u)
            s[i] = (-S) + world - v * (u * Tfly)   # 机体系位置
            sd[i] = W * ds5(u) / Tfly - v
            zz[i] = z_rail - lift * math.sin(math.pi * u) ** 2
            zd[i] = -lift * math.pi * math.sin(2 * math.pi * u) / Tfly
    # 端点校正：s5 端点为 0/1，机体系应落在 -S / +S
    return t, s, sd, zz, zd, Tfix, Tc


def joint_curves(S, v, Tfly, z_rail, lift):
    t, s, sd, zz, zd, Tfix, Tc = profile(S, v, Tfly, z_rail, lift)
    n = len(t)
    q2 = np.full(n, np.nan); q3 = np.full(n, np.nan)
    for i in range(n):
        r = ik(s[i], zz[i])
        if r is None:
            return None
        q2[i], q3[i] = r
    dt = t[1] - t[0]
    dq2 = np.gradient(q2, dt); dq3 = np.gradient(q3, dt)
    ddq2 = np.gradient(dq2, dt); ddq3 = np.gradient(dq3, dt)
    return dict(t=t, s=s, sd=sd, q2=q2, q3=q3, dq2=dq2, dq3=dq3,
                ddq2=ddq2, ddq3=ddq3, Tfix=Tfix, Tc=Tc)


def check(S, v, Tfly, z_rail=580.0, lift=5.0, vlim=150.0, a_lim=2000.0,
          q3lo_lim=3.0, q3hi_lim=45.0, s_margin=0.0):
    c = joint_curves(S, v, Tfly, z_rail, lift)
    if c is None:
        return dict(ok=False, why='IK不可达')
    q2, q3 = np.degrees(c['q2']), np.degrees(c['q3'])
    v2, v3 = np.degrees(np.abs(c['dq2']).max()), np.degrees(np.abs(c['dq3']).max())
    a2, a3 = np.degrees(np.abs(c['ddq2']).max()), np.degrees(np.abs(c['ddq3']).max())
    why = []
    if v2 > vlim or v3 > vlim: why.append(f'峰速{v2:.0f}/{v3:.0f}>{vlim:.0f}')
    if q3.min() < q3lo_lim: why.append(f'q3min={q3.min():.1f}<{q3lo_lim}')
    if q3.max() > q3hi_lim: why.append(f'q3max={q3.max():.1f}>{q3hi_lim}')
    if q2.min() < -108 or q2.max() > 108: why.append(f'P1限位{q2.min():.0f}/{q2.max():.0f}')
    return dict(ok=not why, why=';'.join(why), S=S, v=v, Tfly=Tfly,
                Tfix=c['Tfix'], Tc=c['Tc'], Thand=c['Tfix'] - Tfly,
                q2=(q2.min(), q2.max()), q3=(q3.min(), q3.max()),
                v2=v2, v3=v3, a2=a2, a3=a3,
                s_world_peak=c['sd'].max() + v, s_world_min=c['sd'].min() + v)


if __name__ == '__main__':
    print("=" * 100)
    print("问题：Thand（双支撑窗）被手爪换向静默锁死 ⇒ 每个交接点要 0.65s ⇒ Thand ≥ 1.3s")
    print("=" * 100)
    for v, S in ((220, 195), (220, 210), (200, 195)):
        Tfix = 2 * S / v
        print(f"  v={v} S={S}: Tfix={Tfix:.3f}s  Thand=1.3 ⇒ Tfly={Tfix-1.3:.3f}s", end='')
        print("  ✗ 飞行相被挤没" if Tfix - 1.3 < 0.5 else "")

    print()
    print("=" * 100)
    print("反解：给定 v 与 Thand=1.3，求最小可行 S（Tfly 取满足关节限速的最小值）")
    print("=" * 100)
    for v in (150, 170, 190, 200, 210, 220):
        best = None
        for S in np.arange(120, 275, 2.5):
            for Tfly in np.arange(0.60, 2.20, 0.02):
                if abs((2 * S / v) - (Tfly + 1.30)) > 0.01:
                    continue
                r = check(S, v, Tfly, 580.0, 5.0)
                if r['ok']:
                    best = r
                    break
            if best:
                break
        if best:
            print(f"  v={v:3d}: 最小 S={best['S']:.0f} Tfix={best['Tfix']:.2f} Tfly={best['Tfly']:.2f} "
                  f"Tc={best['Tc']:.2f} | q2[{best['q2'][0]:+.0f},{best['q2'][1]:+.0f}] "
                  f"q3[{best['q3'][0]:+.0f},{best['q3'][1]:+.0f}] P1峰{best['v2']:.0f} P2峰{best['v3']:.0f}°/s")
        else:
            print(f"  v={v:3d}: z=580 下无解（S 需求 > 可达 218mm）")
