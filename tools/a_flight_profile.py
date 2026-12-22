#!/usr/bin/env python3
"""摆动相剖面比较：世界系两端必须静止（离地不拖拽、落地不滑移）。

世界系位移 W = 2S + v·Tfly（机体在飞行相又走了 v·Tfly）。
  机体系 s(u) = -S + W·g(u) - v·Tfly·u ，g 为归一化世界位移。
"""
import math
import numpy as np

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1); EPS = math.atan2(D1, L4)


def ik(s, z):
    w = z - L1; R = math.hypot(s, w)
    cq = (R*R - L2*L2 - La*La) / (2*L2*La)
    if cq < -1 or cq > 1: return None
    qp = math.acos(cq)
    return math.atan2(s, w) - math.atan2(La*math.sin(qp), L2+La*math.cos(qp)), qp-EPS


def g_s5(u):
    return u**3*(10+u*(-15+6*u)), 30*u*u*(1-u)**2


def g_trap(u, a=0.25):
    """梯形速度：两端各 a 时间加减速，中间匀速。返回 (g, dg)。"""
    # 峰值速度 Vp 使总面积 1：a/2*Vp*2 + (1-2a)*Vp = Vp(1-a) = 1 ⇒ Vp=1/(1-a)
    Vp = 1.0/(1-a)
    if u < a:
        return Vp*u*u/(2*a), Vp*u/a
    if u > 1-a:
        w = 1-u
        return 1 - Vp*w*w/(2*a), Vp*w/a
    return Vp*(u-a/2), Vp


def g_smooth_trap(u, a=0.3):
    """平滑梯形（余弦过渡），C¹ 连续。"""
    Vp = 1.0/(1-a)
    k = math.pi/(2*a)
    if u < a:
        # v = Vp*sin²(pi u/(2a))? 用 (1-cos)/2 平滑
        g = Vp*(u/2 - a/(2*math.pi)*math.sin(math.pi*u/a))
        dg = Vp*(0.5 - 0.5*math.cos(math.pi*u/a))
        return g, dg
    if u > 1-a:
        w = 1-u
        g = 1 - Vp*(w/2 - a/(2*math.pi)*math.sin(math.pi*w/a))
        dg = Vp*(0.5 - 0.5*math.cos(math.pi*w/a))
        return g, dg
    g0 = Vp*(a/2)
    return g0 + Vp*(u-a), Vp


def scan(S, v, Tfly, kind, z_rail=580.0, lift=5.0, n=1500):
    Tfix = 2*S/v; W = 2*S + v*Tfly
    us = np.linspace(0, 1, n)
    s = np.zeros(n); sd = np.zeros(n); z = np.zeros(n); zd = np.zeros(n)
    for i, u in enumerate(us):
        if kind == 's5':
            g, dg = g_s5(u)
        elif kind == 'trap':
            g, dg = g_trap(u, 0.25)
        else:
            g, dg = g_smooth_trap(u, 0.30)
        s[i] = -S + W*g - v*Tfly*u
        sd[i] = W*dg - v*Tfly          # mm per u
        z[i] = z_rail - lift*math.sin(math.pi*u)**2
        zd[i] = -lift*math.pi*math.sin(2*math.pi*u)
    # 转成 per second
    sd /= Tfly; zd /= Tfly
    mono = np.all(np.diff(s) > -1e-9)
    q2 = np.zeros(n); q3 = np.zeros(n); bad = 0
    for i in range(n):
        r = ik(s[i], z[i])
        if r is None: bad += 1; q2[i]=q3[i]=np.nan
        else: q2[i], q3[i] = r
    if bad: return dict(ok=False, bad=bad)
    # 关节速度：ds → dq 用雅可比
    dq2 = np.zeros(n); dq3 = np.zeros(n)
    for i in range(n):
        qp = q3[i]+EPS; t12 = q2[i]+qp
        ds2 = L2*math.cos(q2[i]) + La*math.cos(t12)
        ds3 = La*math.cos(t12)
        dc2 = -(La*math.sin(t12) + L2*math.sin(q2[i]))
        dc3 = -La*math.sin(t12)
        det = ds2*dc3 - ds3*dc2
        dq2[i] = (sd[i]*dc3 - ds3*zd[i])/det
        dq3[i] = (ds2*zd[i] - sd[i]*dc2)/det
    return dict(ok=True, mono=mono, s=s, sd=sd,
                q2=(math.degrees(q2.min()), math.degrees(q2.max())),
                q3=(math.degrees(q3.min()), math.degrees(q3.max())),
                v2=math.degrees(np.abs(dq2).max()), v3=math.degrees(np.abs(dq3).max()),
                world_peak=sd.max()+v, world_end0=sd[0]+v, world_end1=sd[-1]+v)


if __name__ == '__main__':
    print("=" * 104)
    print("摆动相剖面比较（S=195 v=220 Tfly=1.073 lift=5 z=580）")
    print("=" * 104)
    for kind in ('s5', 'trap', 'smooth'):
        r = scan(195, 220, 1.073, kind)
        print(f"  {kind:7s} 单调={r['mono']} q2[{r['q2'][0]:+.1f},{r['q2'][1]:+.1f}] "
              f"q3[{r['q3'][0]:+.1f},{r['q3'][1]:+.1f}] P1峰{r['v2']:6.1f} P2峰{r['v3']:6.1f}°/s "
              f"世界峰速{r['world_peak']:6.1f} 端点{r['world_end0']:+.1f}/{r['world_end1']:+.1f}")
    print()
    print("对比：若允许落地滑移（旧 s5 机体系剖面，世界速度端点=+v）")
    print("  ⇒ 手爪在 220mm/s 相对滑移下闭合，25mm 板厚 0.11s 内滑出夹持区")
    print()
    print("=" * 104)
    print("用 smooth 剖面重新扫 v（S=195, Thand=0.70, lift=5）")
    print("=" * 104)
    for v in (180, 190, 200, 210, 220, 230):
        S = 195.0; Th = 0.70; Tfix = 2*S/v; Tfly = Tfix-Th
        r = scan(S, v, Tfly, 'smooth')
        print(f"  v={v}: Tfix={Tfix:.3f} Tfly={Tfly:.3f} q2[{r['q2'][0]:+.1f},{r['q2'][1]:+.1f}] "
              f"q3[{r['q3'][0]:+.1f},{r['q3'][1]:+.1f}] P1峰{r['v2']:6.1f} P2峰{r['v3']:6.1f}°/s")
