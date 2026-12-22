#!/usr/bin/env python3
"""推荐设计点力矩账本（实测摩擦 + Pinocchio 真惯量）。单位统一 mm/mm·s⁻¹。"""
import math
import numpy as np
import pinocchio as pin

L1, L2, D1, L4 = 130.0, 257.0, 70.0, 232.91
La = math.hypot(L4, D1)
EPS = math.atan2(D1, L4)
FRIC = {'P1': (4.236, 3.621), 'P2': (1.783, 2.981)}
CLAMP = {'P1': 27.0, 'P2': 27.0}


def s5v(u):
    u = np.clip(u, 0.0, 1.0)
    return u ** 3 * (10 + u * (-15 + 6 * u))


def ds5v(u):
    u = np.clip(u, 0.0, 1.0)
    return 30 * u * u * (1 - u) ** 2


def ik_vec(s, z):
    w = z - L1
    R2 = s * s + w * w
    cq = np.clip((R2 - L2 * L2 - La * La) / (2.0 * L2 * La), -1.0, 1.0)
    qp = np.arccos(cq)
    return (np.arctan2(s, w) - np.arctan2(La * np.sin(qp), L2 + La * np.cos(qp)),
            qp - EPS)


def cycle(S, v, Tfly, z_rail=580.0, lift=5.0, nsup=1000, nfly=1000):
    Tfix = 2.0 * S / v
    W = 2.0 * S + v * Tfly          # mm
    ts = np.linspace(0, 1, nsup, endpoint=False)
    uf = np.linspace(0, 1, nfly)
    s = np.concatenate([S - v * ts * Tfix, -S + W * s5v(uf) - v * Tfly * uf])
    sd = np.concatenate([np.full(nsup, -v), W * ds5v(uf) / Tfly - v])   # mm/s
    z = np.concatenate([np.full(nsup, z_rail), z_rail - lift * np.sin(np.pi * uf) ** 2])
    zd = np.concatenate([np.zeros(nsup), -lift * np.pi * np.sin(2 * np.pi * uf) / Tfly])
    dt = np.concatenate([np.full(nsup, Tfix / nsup), np.full(nfly, Tfly / nfly)])
    return s, sd, z, zd, dt, Tfix, Tfly


def eval_point(S, v, Tfly, z_rail=580.0, lift=5.0):
    s, sd, z, zd, dt, Tfix, Tfly = cycle(S, v, Tfly, z_rail, lift)
    q2, q3 = ik_vec(s, z)
    qp = q3 + EPS
    t12 = q2 + qp
    a = L2 * np.cos(q2) + La * np.cos(t12)
    b = La * np.cos(t12)
    c = -(La * np.sin(t12) + L2 * np.sin(q2))
    d = -La * np.sin(t12)
    det = a * d - b * c
    # J 的单位是 mm/rad，sd/zd 是 mm/s ⇒ dq 直接得 rad/s
    dq2 = (sd * d - b * zd) / det
    dq3 = (a * zd - sd * c) / det
    # 加速度用中心差分（端点用单侧），避免段边界 dt 不等造成的爆值
    ddq2 = (dq2[2:] - dq2[:-2]) / (dt[2:] + dt[:-2])
    ddq3 = (dq3[2:] - dq3[:-2]) / (dt[2:] + dt[:-2])
    dq2 = dq2[1:-1]; dq3 = dq3[1:-1]; q2 = q2[1:-1]; q3 = q3[1:-1]

    model = pin.buildModelFromUrdf('models/walker_urdf.ctrl.urdf')
    data = model.createData()
    n = len(q2)
    tau = np.zeros((n, 2)); gv = np.zeros((n, 2)); idle = np.zeros((n, 2))
    idx = [3, 4]
    for i in range(n):
        qf = np.zeros(model.nq); qf[3] = q2[i]; qf[4] = q3[i]
        M = pin.crba(model, data, qf)
        gg = pin.computeGeneralizedGravity(model, data, qf)
        Msub = M[np.ix_(idx, idx)]
        acc = np.array([ddq2[i], ddq3[i]])
        tau[i] = Msub @ acc + gg[idx]
        gv[i] = gg[idx]
        idle[i] = (Msub @ acc)[0], (Msub @ acc)[1]

    out = {}
    for k, nm in enumerate(('P1', 'P2')):
        Fc, bb = FRIC[nm]
        dq = dq2 if nm == 'P1' else dq3
        fric = Fc * np.tanh(dq / 0.01) + bb * dq
        tot = tau[:, k] + fric
        out[nm] = dict(inert=float(np.abs(idle[:, k]).max()),
                       grav=float(np.abs(gv[:, k]).max()),
                       fric=float(np.abs(fric).max()),
                       tot=float(np.abs(tot).max()),
                       frac=float(np.abs(tot).max() / CLAMP[nm]),
                       dqpk=float(np.degrees(np.abs(dq).max())),
                       ddqpk=float(np.degrees(np.abs(ddq2 if nm == 'P1' else ddq3).max())))
    out['q2'] = (float(np.degrees(q2.min())), float(np.degrees(q2.max())))
    out['q3'] = (float(np.degrees(q3.min())), float(np.degrees(q3.max())))
    out['Tfix'] = Tfix; out['Tfly'] = Tfly; out['Tc'] = Tfix + Tfly
    out['overlap'] = (Tfix - Tfly) / 2
    out['cycle_travel'] = v * (Tfix + Tfly)
    out['ratio'] = out['cycle_travel'] / (2 * S)
    return out


if __name__ == '__main__':
    print("=" * 104)
    print("推荐工作点力矩账本（T_claw=0.95 现状 / T_verify=0.20）")
    print("=" * 104)
    for tag, v, S, Tfly in (("v170", 170, 150, 1.36), ("v190", 190, 154, 1.22),
                            ("v210", 210, 161, 1.13), ("v230", 230, 168, 1.02)):
        r = eval_point(S, v, Tfly)
        print(f"\n[{tag}] S={S} v={v} Tfix={r['Tfix']:.3f} Tfly={r['Tfly']:.2f} "
              f"Tc={r['Tc']:.2f} overlap={r['overlap']:.2f}")
        print(f"      q2[{r['q2'][0]:+.1f},{r['q2'][1]:+.1f}]° q3[{r['q3'][0]:+.1f},{r['q3'][1]:+.1f}]°"
              f"  每周期基座 {r['cycle_travel']:.0f}mm = 4S 的 {r['ratio']*100:.0f}%")
        for nm in ('P1', 'P2'):
            x = r[nm]
            print(f"      {nm}: 惯量{x['inert']:5.2f} 重力{x['grav']:5.2f} 摩擦{x['fric']:5.2f} "
                  f"合计{x['tot']:5.2f} N·m = 钳位 {x['frac']*100:3.0f}%  "
                  f"|v|峰{x['dqpk']:5.0f}°/s |a|峰{x['ddqpk']:6.0f}°/s²")
