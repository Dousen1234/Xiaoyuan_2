#!/usr/bin/env python3
"""连贯尺蠖步态动力学评估（用实测摩擦 + Pinocchio 真多体惯量）。

摩擦源：A2/A3 实机辨识（电机电流反馈反算，扣重力后双向差分）
  P1(A2) 关节端 Fc=4.236 b=3.621
  P2(A3) 关节端 Fc=1.783 b=2.981
重力/惯量：models/walker_urdf.ctrl.urdf（真多体）
"""
import math
import numpy as np
import pinocchio as pin

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1)
EPS = math.atan2(D1, L4)

# 实测摩擦（关节端 N·m, N·m·s/rad）
FRIC = {'P1': (4.236, 3.621), 'P2': (1.783, 2.981), 'Y1': (0.28, 0.17), 'Y2': (0.34, 0.30)}
CLAMP_JOINT = {'P1': 27.0, 'P2': 27.0, 'Y1': 3.3, 'Y2': 3.3}


def ik(s, z):
    w = z - L1
    R = math.hypot(s, w)
    cq = (R * R - L2 * L2 - La * La) / (2.0 * L2 * La)
    if cq < -1.0 or cq > 1.0:
        return None
    qp = math.acos(cq)
    return math.atan2(s, w) - math.atan2(La * math.sin(qp), L2 + La * math.cos(qp)), qp - EPS


def s5(u):
    return 0.0 if u <= 0 else (1.0 if u >= 1 else u ** 3 * (10 + u * (-15 + 6 * u)))


def ds5(u):
    return 0.0 if u <= 0 or u >= 1 else 30 * u * u * (1 - u) ** 2


def build_cycle(S, v, Thand, z_rail, lift, dt=0.002, flight='body_s5'):
    """返回一个完整周期（腿 A 视角）的 q, dq, ddq（3 关节）。"""
    Tfix = 2.0 * S / v
    Tfly = Tfix - Thand
    Tc = Tfix + Tfly
    if Tfly <= 0.05:
        return None
    n = int(round(Tc / dt))
    t = np.arange(n) * dt
    s = np.zeros(n); sd = np.zeros(n); zz = np.full(n, z_rail); zd = np.zeros(n)
    for i, ti in enumerate(t):
        if ti < Tfix:
            s[i] = S - v * ti
            sd[i] = -v
        else:
            u = (ti - Tfix) / Tfly
            su = math.sin(math.pi * u)
            if flight == 'body_s5':
                s[i] = -S + 2 * S * s5(u)
                sd[i] = 2 * S * ds5(u) / Tfly
            else:   # world-velocity 连续：两端机体系速度 = -v
                W = 2 * S + v * Tfly
                s[i] = -S + W * s5(u) - v * (u * Tfly)
                sd[i] = W * ds5(u) / Tfly - v
            zz[i] = z_rail - lift * su * su
            zd[i] = -lift * math.pi * math.sin(2 * math.pi * u) / Tfly
    q = np.zeros((n, 3)); dq = np.zeros((n, 3))
    for i in range(n):
        r = ik(s[i], zz[i])
        if r is None:
            return None
        q[i, 1], q[i, 2] = r
    q[:, 0] = 0.0
    for k in (1, 2):
        dq[:, k] = np.gradient(q[:, k], dt)
    ddq = np.zeros((n, 3))
    for k in (1, 2):
        ddq[:, k] = np.gradient(dq[:, k], dt)
    return dict(t=t, q=q, dq=dq, ddq=ddq, s=s, sd=sd, z=zz, Tfix=Tfix, Tfly=Tfly, Tc=Tc)


def dyn_torque(cyc):
    """单腿（A）关节端需求力矩：M·ddq + C + g + 摩擦。"""
    model = pin.buildModelFromUrdf('models/walker_urdf.ctrl.urdf')
    data = model.createData()
    nq = model.nq
    n = len(cyc['t'])
    tau = np.zeros((n, 3))
    grav = np.zeros((n, 3))
    for i in range(n):
        qfull = np.zeros(nq)
        qfull[2] = cyc['q'][i, 0]     # J_A_Y1
        qfull[3] = cyc['q'][i, 1]     # J_A_P1
        qfull[4] = cyc['q'][i, 2]     # J_A_P2
        vfull = np.zeros(nq)
        vfull[2] = cyc['dq'][i, 0]
        vfull[3] = cyc['dq'][i, 1]
        vfull[4] = cyc['dq'][i, 2]
        afull = np.zeros(nq)
        afull[2] = cyc['ddq'][i, 0]
        afull[3] = cyc['ddq'][i, 1]
        afull[4] = cyc['ddq'][i, 2]
        M = pin.crba(model, data, qfull)
        g = pin.computeGeneralizedGravity(model, data, qfull)
        nle = pin.nonLinearEffects(model, data, qfull, vfull)
        # 只取 A 腿 3 个 P/Y 关节（Y2 冻结）
        idx = [2, 3, 4]
        Msub = M[np.ix_(idx, idx)]
        tau[i] = Msub @ afull[idx] + nle[idx]
        grav[i] = g[idx]
    # 加摩擦
    for k, name in enumerate(('Y1', 'P1', 'P2')):
        Fc, b = FRIC[name]
        tau[:, k] += Fc * np.tanh(cyc['dq'][:, k] / 0.01) + b * cyc['dq'][:, k]
    return tau, grav


def evaluate(S, v, Thand, z_rail=580.0, lift=5.0, flight='body_s5', verbose=False):
    cyc = build_cycle(S, v, Thand, z_rail, lift, flight=flight)
    if cyc is None:
        return dict(ok=False, why='IK不可达/Tfly<=0')
    tau, grav = dyn_torque(cyc)
    q2 = np.degrees(cyc['q'][:, 1]); q3 = np.degrees(cyc['q'][:, 2])
    v2 = np.degrees(np.abs(cyc['dq'][:, 1]).max())
    v3 = np.degrees(np.abs(cyc['dq'][:, 2]).max())
    a2 = np.degrees(np.abs(cyc['ddq'][:, 1]).max())
    a3 = np.degrees(np.abs(cyc['ddq'][:, 2]).max())
    pk = np.abs(tau).max(axis=0)
    r = dict(ok=True, S=S, v=v, Thand=Thand, Tfix=cyc['Tfix'], Tfly=cyc['Tfly'],
             Tc=cyc['Tc'], q2=(q2.min(), q2.max()), q3=(q3.min(), q3.max()),
             v2=v2, v3=v3, a2=a2, a3=a3,
             tauP1=pk[1], tauP2=pk[2],
             fracP1=pk[1] / CLAMP_JOINT['P1'], fracP2=pk[2] / CLAMP_JOINT['P2'],
             sw_rel_peak=cyc['sd'].max(), sw_rel_min=cyc['sd'].min())
    # 限位/限速判据
    why = []
    if q3.min() < 3.0: why.append(f'q3min={q3.min():.1f}')
    if q3.max() > 45.0: why.append(f'q3max={q3.max():.1f}')
    if q2.min() < -108 or q2.max() > 108: why.append('P1限位')
    if v2 > 150: why.append(f'P1峰速{v2:.0f}')
    if v3 > 150: why.append(f'P2峰速{v3:.0f}')
    if r['fracP1'] > 0.75: why.append(f'P1力矩{r["fracP1"]*100:.0f}%')
    if r['fracP2'] > 0.75: why.append(f'P2力矩{r["fracP2"]*100:.0f}%')
    r['why'] = ';'.join(why); r['ok'] = not why
    return r


if __name__ == '__main__':
    print("=" * 118)
    print("基座速度 = v（全程）；Thand = Tfix-Tfly ≥ 2×T_grip(=0.60s)，取 0.70s 留裕度")
    print("=" * 118)
    hdr = f"{'S':>4}{'v':>5}{'Th':>5}{'Tfix':>6}{'Tfly':>6}{'Tc':>6}{'q2lo':>7}{'q2hi':>7}{'q3lo':>7}{'q3hi':>7}{'P1v':>6}{'P2v':>6}{'P1τ':>7}{'P2τ':>7}{'占位':>13}  判定"
    print(hdr)
    for v in (200, 210, 220, 230):
        for S in (185, 195, 205, 215):
            for Th in (0.60, 0.70, 0.80):
                Tfix = 2 * S / v
                if Tfix - Th < 0.75:
                    continue
                r = evaluate(S, v, Th)
                if not r['ok']:
                    if 'IK' in r['why']:
                        continue
                print(f"{S:4d}{v:5d}{Th:5.2f}{r['Tfix']:6.3f}{r['Tfly']:6.3f}{r['Tc']:6.3f}"
                      f"{r['q2'][0]:7.1f}{r['q2'][1]:7.1f}{r['q3'][0]:7.1f}{r['q3'][1]:7.1f}"
                      f"{r['v2']:6.0f}{r['v3']:6.0f}{r['tauP1']:7.2f}{r['tauP2']:7.2f}"
                      f"{r['fracP1']*100:6.0f}/{r['fracP2']*100:5.0f}%  "
                      f"{'OK' if r['ok'] else '✗ '+r['why']}")
