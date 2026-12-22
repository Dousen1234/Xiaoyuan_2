#!/usr/bin/env python3
"""步态核心：URDF 正解 + 参数化尺蠖步态生成

与 tools/gait_urdf2.py 同一套公式（FK↔IK 自洽已验到 1e-13），这里抽成可被
工作台复用的模块。单位：mm / rad / s。
"""
from __future__ import annotations

import math

import numpy as np

# ── URDF 几何（mm）──
L_UP = 130.0            # Y1 → P1（固定偏移）
L_THIGH = 257.0         # P1 → P2
Y2_DX, Y2_DZ = 70.0, -103.91
L_SHIN = 129.0          # Y2 → 掌心
HIP_X = {"A": 225.0, "B": -225.0}
HIP_Z = -19.0
LA_ARM = math.hypot(Y2_DX, L_SHIN - Y2_DZ)      # 243.2
EPS_ARM = math.atan2(Y2_DX, L_SHIN - Y2_DZ)     # 16.73°

# ── 板与手爪 ──
Z_PALM = 0.0
BOARD_TOP = Z_PALM - 15.0
BOARD_TH = 25.0
BOARD_BOT = BOARD_TOP - 400.0
BOARD_X0, BOARD_X1 = -1500.0, 4200.0
PALM_W, PALM_T = 80.0, 8.0
FINGER_L, FINGER_W = 100.0, 8.0
FINGER_Y_GRIP = 18.0
FINGER_Y_OPEN = 30.0
SEG_W = 40.0

# ── 步态参数（默认值，UI 可改）──
DEFAULT = dict(
    v=220.0,          # mm/s 基座 x 速度
    L=230.0,          # mm 每支撑相前进
    overlap=0.05,     # s 双支撑重叠
    lift_knee=0.42,   # rad 摆动屈膝量
    kp_sup=180.0, kd_sup=10.0,
    kp_swing=180.0, kd_swing=10.0,
)


def d_of_q2(q2: float) -> float:
    return L_UP + L_THIGH * math.cos(q2) + (L_SHIN - Y2_DZ)


def q2_of_s(s: float) -> float:
    return math.asin(max(-1.0, min(1.0, (s - Y2_DX) / L_THIGH)))


def s5(u: float) -> float:
    if u <= 0.0:
        return 0.0
    if u >= 1.0:
        return 1.0
    return u * u * u * (10.0 + u * (-15.0 + 6.0 * u))


def fk(q2: float, q3: float) -> dict:
    """相对 Y1 的关节点 (x, z)，单位 mm。"""
    p1 = (0.0, -L_UP)
    p2 = (L_THIGH * math.sin(q2), -L_UP - L_THIGH * math.cos(q2))
    a3 = q2 + q3
    y2 = (p2[0] + Y2_DX * math.cos(a3) - Y2_DZ * math.sin(a3),
          p2[1] + Y2_DX * math.sin(a3) + Y2_DZ * math.cos(a3))
    palm = (y2[0] + L_SHIN * math.sin(a3), y2[1] - L_SHIN * math.cos(a3))
    return dict(y1=(0.0, 0.0), p1=p1, p2=p2, y2=y2, palm=palm,
                a2=q2, a3=a3, tilt=q2 + q3)


class Gait:
    """参数化尺蠖步态。"""

    def __init__(self, **kw):
        p = dict(DEFAULT)
        p.update({k: v for k, v in kw.items() if k in DEFAULT})
        self.p = p
        self.rebuild()

    def set(self, **kw):
        for k, v in kw.items():
            if k in self.p:
                self.p[k] = float(v)
        self.rebuild()

    def rebuild(self):
        p = self.p
        self.v = p["v"]
        self.L = p["L"]
        self.tfix = self.L / self.v
        self.tc = 2.0 * (self.tfix - p["overlap"])
        self.tfly = self.tc - self.tfix
        # 抓/放点：让两腿 depth 相等 ⇒ s_A + s_B = 140 ⇒ s_grasp = 70 + v·Tc/4
        self.s_grasp = 70.0 + self.v * self.tc / 4.0
        self.s_release = self.s_grasp - self.L
        self.lift = p["lift_knee"]
        self.duty = self.tfix / self.tc
        self.step_len = self.v * self.tc            # 每周期基座前进
        self.ok = (self.tfly > 0.05 and -126.9 <= self.s_release
                   and self.s_grasp <= 311.5)

    # ── 单腿状态 ──
    def leg(self, t: float, leg: str) -> dict:
        off = 0.0 if leg == "A" else self.tc / 2.0
        tt = t + off
        n = math.floor(tt / self.tc)
        ph = tt - n * self.tc
        if ph < self.tfix:
            u = ph / self.tfix
            s = self.s_grasp + (self.s_release - self.s_grasp) * u
            q2 = q2_of_s(s)
            return dict(phase="support", u=u, s=s, q2=q2, q3=-q2, sup=True,
                        px=self.v * t + HIP_X[leg] + s)
        u = (ph - self.tfix) / self.tfly
        q2r, q2g = q2_of_s(self.s_release), q2_of_s(self.s_grasp)
        q2 = q2r + (q2g - q2r) * s5(u)
        k = self.lift * math.sin(math.pi * u) ** 2
        q3 = -q2 + k
        info = fk(q2, q3)
        return dict(phase="swing", u=u, s=info["palm"][0], q2=q2, q3=q3,
                    sup=False, px=self.v * t + HIP_X[leg] + info["palm"][0])

    # ── 机体高度：由支撑腿的 depth 决定（双支撑取均值）──
    def body_z(self, t: float) -> float:
        ds = [d_of_q2(self.leg(t, lg)["q2"]) for lg in ("A", "B")
              if self.leg(t, lg)["sup"]]
        if not ds:
            ds = [d_of_q2(self.leg(t, "A")["q2"])]
        # base_link 的 z：Y1 相对 base_link 是 HIP_Z，掌心落在 Z_PALM
        return Z_PALM - HIP_Z + sum(ds) / len(ds)

    # ── 生成轨迹（8 关节：A1 A2 A3 A4 B1 B2 B3 B4）──
    def traj(self, n_cycles: int = 2, rate_hz: float = 100.0):
        dt = 1.0 / rate_hz
        n = max(2, int(round(n_cycles * self.tc / dt)))
        q = np.zeros((n, 8), dtype=np.float32)
        vv = np.zeros((n, 8), dtype=np.float32)
        ph = np.zeros((n, 8), dtype=np.uint8)
        for i in range(n):
            t = i * dt
            for leg, base in (("A", 0), ("B", 4)):
                st = self.leg(t, leg)
                q[i, base + 1] = st["q2"]
                q[i, base + 2] = st["q3"]
                ph[i, base + 1] = 0 if st["sup"] else 1
                ph[i, base + 2] = 0 if st["sup"] else 1
        # 速度用中心差分
        if n > 2:
            vv[1:-1, :] = (q[2:, :] - q[:-2, :]) / (2 * dt)
        return dict(q=q, v=vv, ph=ph, dt=dt, n=n)


def world_points(gait: Gait, t: float, leg: str) -> tuple[dict, dict]:
    """世界坐标下的关节点。"""
    st = gait.leg(t, leg)
    X = gait.v * t
    Z = gait.body_z(t)
    info = fk(st["q2"], st["q3"])
    pts = {k: (X + HIP_X[leg] + info[k][0], Z + HIP_Z + info[k][1])
           for k in ("y1", "p1", "p2", "y2", "palm")}
    return pts, st


def selfcheck(gait: Gait, samples: int = 200) -> dict:
    """支撑相掌心世界位置误差 + 关节范围。"""
    errs, q2s, q3s, tilts = [], [], [], []
    for i in range(samples):
        t = gait.tc * i / samples
        for leg in ("A", "B"):
            st = gait.leg(t, leg)
            if not st["sup"]:
                continue
            pts, _ = world_points(gait, t, leg)
            # 锚点：该次支撑开始时的机体位置 + 髋偏置 + 抓点
            off = 0.0 if leg == "A" else gait.tc / 2.0
            n = math.floor((t + off) / gait.tc)
            anchor = gait.v * (n * gait.tc - off) + HIP_X[leg] + gait.s_grasp
            errs.append(abs(pts["palm"][0] - anchor))
            q2s.append(math.degrees(st["q2"]))
            q3s.append(math.degrees(st["q3"]))
            tilts.append(math.degrees(st["q2"] + st["q3"]))
    return dict(err=max(errs) if errs else 0.0,
                q2=(min(q2s), max(q2s)) if q2s else (0, 0),
                q3=(min(q3s), max(q3s)) if q3s else (0, 0),
                tilt=max(abs(v) for v in tilts) if tilts else 0.0)
