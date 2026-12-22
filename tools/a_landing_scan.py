#!/usr/bin/env python3
"""落地速度匹配系数 k 的参数化扫描。

k = 落地瞬间足端机体系速度 / (-v)：
  k=1 → 世界速度 0（完全不滑移，但要求关节峰速极高）
  k=0 → 旧剖面（世界速度 +v，滑移最大）

摆动相机体系位移剖面：端点速度 -k·v，总位移 2S，时长 Tfly。
最小峰速 = 2S/Tfly 量级；k 越大，两端负速度越多，中间须更快。
"""
import math
import numpy as np

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1); EPS = math.atan2(D1, L4)


def ik(s, z):
    w = z - L1; R = math.hypot(s, w)
    cq = (R*R - L2*L2 - La*La)/(2*L2*La)
    if cq < -1 or cq > 1: return None
    qp = math.acos(cq)
    return math.atan2(s, w) - math.atan2(La*math.sin(qp), L2+La*math.cos(qp)), qp-EPS


def flight_s(k, S, v, Tfly, lift, z_rail, n=1200):
    """k 参数化：两端机体系速度 -k·v。归一化三次剖面。"""
    a = -k*v*Tfly/(2*S)          # 归一化端点速度（单位 2S/Tfly 的倍数）
    # y(u)=2S*(A u^3+B u^2+C u)，y(0)=0 y(1)=2S y'(0)=y'(1)=2S*a
    C = a
    A = 2*a - 2
    B = 1 - a - A
    us = np.linspace(0, 1, n)
    s = np.array([-S + 2*S*(A*u**3 + B*u**2 + C*u) for u in us])
    sd = np.array([2*S*(3*A*u**2 + 2*B*u + C)/Tfly for u in us])
    z = z_rail - lift*np.sin(np.pi*us)**2
    zd = -lift*np.pi*np.sin(2*np.pi*us)/Tfly
    return s, sd, z, zd


def eval_k(S, v, Thand, k, z_rail=580.0, lift=5.0):
    Tfix = 2*S/v; Tfly = Tfix - Thand
    if Tfly < 0.3: return dict(ok=False, why='Tfly过小')
    s, sd, z, zd = flight_s(k, S, v, Tfly, lift, z_rail)
    Tfix_part = np.linspace(0, 0, 0)
    # 拼接支撑相
    ns = 600
    ts = np.linspace(0, 1, ns, endpoint=False)
    ss = S - v*ts*Tfix
    sds = np.full(ns, -v)
    zs = np.full(ns, z_rail)
    zds = np.zeros(ns)
    A_s = np.concatenate([ss, s]); A_sd = np.concatenate([sds, sd])
    A_z = np.concatenate([zs, z]); A_zd = np.concatenate([zds, zd])
    dt = np.concatenate([np.full(ns, Tfix/ns), np.full(len(s), Tfly/len(s))])
    q2 = np.zeros(len(A_s)); q3 = np.zeros(len(A_s))
    for i in range(len(A_s)):
        r = ik(A_s[i], A_z[i])
        if r is None: return dict(ok=False, why=f'IK不可达 s={A_s[i]:.0f}')
        q2[i], q3[i] = r
    # 关节速度由雅可比解析给出（避免差分误差）
    dq2 = np.zeros(len(A_s)); dq3 = np.zeros(len(A_s))
    for i in range(len(A_s)):
        qp = q3[i]+EPS; t12 = q2[i]+qp
        ds2 = L2*math.cos(q2[i]) + La*math.cos(t12)
        ds3 = La*math.cos(t12)
        dc2 = -(La*math.sin(t12) + L2*math.sin(q2[i]))
        dc3 = -La*math.sin(t12)
        det = ds2*dc3 - ds3*dc2
        dq2[i] = (A_sd[i]*dc3 - ds3*A_zd[i])/det
        dq3[i] = (ds2*A_zd[i] - A_sd[i]*dc2)/det
    q2d = np.degrees(q2); q3d = np.degrees(q3)
    v2 = np.degrees(np.abs(dq2).max()); v3 = np.degrees(np.abs(dq3).max())
    return dict(ok=True, S=S, v=v, k=k, Tfix=Tfix, Tfly=Tfly, Tc=Tfix+Tfly,
                q2=(q2d.min(), q2d.max()), q3=(q3d.min(), q3d.max()),
                v2=v2, v3=v3, land_world=(sd[-1]+v), s_mono=bool(np.all(np.diff(np.concatenate([ss,s]))>-1e-6)))


if __name__ == '__main__':
    print("=" * 112)
    print("k = 落地速度匹配（1=零滑移）。检查关节峰速 150°/s 门与 q3≥3°")
    print("=" * 112)
    print(f"{'S':>4}{'v':>5}{'Th':>5}{'Tfly':>6} | " +
          "".join(f"{'k='+str(kk):>16}" for kk in (0.0, 0.5, 0.8, 1.0)))
    for S in (195, 205):
        for v in (150, 170, 190, 210, 220):
            Tfix = 2*S/v; Th = 0.70; Tfly = Tfix-Th
            if Tfly < 0.5: continue
            line = f"{S:4d}{v:5d}{Th:5.2f}{Tfly:6.2f} | "
            for k in (0.0, 0.5, 0.8, 1.0):
                r = eval_k(S, v, Th, k)
                if not r['ok']:
                    line += f"{'—':>16}"; continue
                ok = r['v2'] <= 150 and r['v3'] <= 150 and r['q3'][0] >= 3.0
                line += f"{r['v2']:6.0f}/{r['v3']:6.0f}{'✓' if ok else '✗':>4}"
            print(line + "   (P1峰/P2峰 °/s)")
