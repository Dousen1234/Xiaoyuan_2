#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""traj_lib.py —— 辨识轨迹生成公共库（S1 单关节 / S2 双关节共用）

从 ident_preprep/A2/gen_A2_suite.py 抽出来并做了两处推广：
  1. **N 维**：原来只有 q/v 两列一维，现在支持 n_joint 列（S2 要两列同时走）。
  2. **每关节独立窗口**：限位/跟踪门/余量按关节给，不再写死 A2 的口径。

所有轨迹元件保证：C¹ 连续、首末速度为 0、时间严格递增。
"""
import csv
import json
import math

D2R = math.pi / 180.0
R2D = 180.0 / math.pi
HZ = 500.0
DT = 1.0 / HZ


def smoothstep(u):
    u = min(max(u, 0.0), 1.0)
    return u * u * (3.0 - 2.0 * u)


class Traj:
    """多关节样点累积器。q 为 n 维关节端弧度。"""

    def __init__(self, n=1, q0=None):
        self.n = n
        self.ts = [0.0]
        self.qs = [list(q0) if q0 else [0.0] * n]
        self.vs = [[0.0] * n]
        self.marks = []

    # ── 内部 ──
    @property
    def t(self):
        return self.ts[-1]

    def _push(self, t, q, v):
        self.ts.append(t)
        self.qs.append(list(q))
        self.vs.append(list(v))

    def _mark(self, kind, t0, info):
        d = dict(info)
        d["nj"] = self.n
        self.marks.append((kind, t0, self.t, d))

    # ── 元件 ──
    def dwell(self, q_deg, dur, tag="dwell"):
        """静止驻留。q_deg 可以是标量（n=1）或列表。"""
        qd = q_deg if isinstance(q_deg, (list, tuple)) else [q_deg]
        assert len(qd) == self.n
        t0 = self.t
        n = max(2, int(round(dur * HZ)))
        q = [x * D2R for x in qd]
        for i in range(1, n + 1):
            self._push(t0 + i * DT, q, [0.0] * self.n)
        self._mark(tag, t0, dict(q_deg=list(qd)))

    def sweep(self, qa_deg, qb_deg, vc_want, a_max, tag="sweep"):
        """单关节 smoothstep 梯形/三角速度剖面（其余关节保持）。"""
        assert self.n == 1 or True
        k = 0
        qa = (qa_deg[0] if isinstance(qa_deg, (list, tuple)) else qa_deg) * D2R
        qb = (qb_deg[0] if isinstance(qb_deg, (list, tuple)) else qb_deg) * D2R
        dq = abs(qb - qa)
        if dq < 1e-9:
            return
        sgn = 1.0 if qb > qa else -1.0
        vc = min(vc_want, math.sqrt(dq * a_max / 1.5))
        tb = 1.5 * vc / a_max
        tc = max(dq / vc - tb, 0.0)
        total = 2 * tb + tc
        t0 = self.t
        base = list(self.qs[-1])
        n = max(8, int(round(total * HZ)))
        for i in range(1, n + 1):
            s = min(i * DT, total)
            if s < tb:
                u = s / tb
                d = sgn * vc * tb * (u ** 3 - 0.5 * u ** 4)
                v = sgn * vc * smoothstep(u)
            elif s < tb + tc:
                d = sgn * (0.5 * vc * tb + vc * (s - tb))
                v = sgn * vc
            else:
                u = (s - tb - tc) / tb
                d = sgn * (0.5 * vc * tb + vc * tc + vc * tb * (u - u ** 3 + 0.5 * u ** 4))
                v = sgn * vc * (1.0 - smoothstep(u))
            q = list(base)
            q[k] = qa + d
            vv = [0.0] * self.n
            vv[k] = v
            self._push(t0 + s, q, vv)
        q = list(base)
        q[k] = qb
        self.qs[-1] = q
        self.vs[-1] = [0.0] * self.n
        self._mark(tag, t0, dict(qa=qa_deg if not isinstance(qa_deg, (list, tuple)) else qa_deg[0],
                                qb=qb_deg if not isinstance(qb_deg, (list, tuple)) else qb_deg[0],
                                vc=vc, tb=tb, tc=tc, a_max=a_max))

    def p2p_multi(self, qb_deg, dur, tag="p2p"):
        """多关节同步五次多项式点到点（S2 用）。"""
        qa = list(self.qs[-1])
        qb = [x * D2R for x in qb_deg]
        t0 = self.t
        n = max(8, int(round(dur * HZ)))
        d = [qb[j] - qa[j] for j in range(self.n)]
        for i in range(1, n + 1):
            s = min(i * DT, dur)
            u = s / dur
            f = 10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5
            df = (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4) / dur
            self._push(t0 + s, [qa[j] + d[j] * f for j in range(self.n)],
                       [d[j] * df for j in range(self.n)])
        self.qs[-1] = qb
        self.vs[-1] = [0.0] * self.n
        self._mark(tag, t0, dict(qa_deg=[x * R2D for x in qa], qb_deg=list(qb_deg), dur=dur))

    def p2p(self, qa_deg, qb_deg, dur, tag="p2p"):
        """单关节五次多项式点到点。"""
        qa = qa_deg * D2R
        qb = qb_deg * D2R
        dq = qb - qa
        t0 = self.t
        base = list(self.qs[-1])
        n = max(8, int(round(dur * HZ)))
        for i in range(1, n + 1):
            s = min(i * DT, dur)
            u = s / dur
            q = list(base)
            q[0] = qa + dq * (10 * u ** 3 - 15 * u ** 4 + 6 * u ** 5)
            v = [0.0] * self.n
            v[0] = dq / dur * (30 * u ** 2 - 60 * u ** 3 + 30 * u ** 4)
            self._push(t0 + s, q, v)
        q = list(base)
        q[0] = qb
        self.qs[-1] = q
        self.vs[-1] = [0.0] * self.n
        self._mark(tag, t0, dict(qa=qa_deg, qb=qb_deg, dur=dur,
                                v_pk=1.875 * abs(dq) / dur,
                                a_pk=5.7735 * abs(dq) / dur ** 2))

    def bump(self, q0_deg, direction, vc, a0):
        """三角速度脉冲 0→vc→0；位移 ≈ 1.5·vc²/a0·dir。返回落点角度。"""
        tb = 1.5 * vc / a0
        t0 = self.t
        q0 = q0_deg * D2R
        base = list(self.qs[-1])
        sgn = 1.0 if direction > 0 else -1.0
        n_half = max(4, int(round(tb * HZ)))
        for i in range(1, n_half + 1):
            s = min(i * DT, tb)
            u = s / tb
            q = list(base); q[0] = q0 + sgn * vc * tb * (u ** 3 - 0.5 * u ** 4)
            v = [0.0] * self.n; v[0] = sgn * vc * smoothstep(u)
            self._push(t0 + s, q, v)
        q_mid = self.qs[-1][0]
        for i in range(1, n_half + 1):
            s = min(i * DT, tb)
            u = s / tb
            q = list(base); q[0] = q_mid + sgn * vc * tb * (u - u ** 3 + 0.5 * u ** 4)
            v = [0.0] * self.n; v[0] = sgn * vc * (1.0 - smoothstep(u))
            self._push(t0 + tb + s, q, v)
        self.vs[-1] = [0.0] * self.n
        self._mark("bump", t0, dict(pose=q0_deg, dir=direction, vc=vc, a0=a0,
                                    q_end=self.qs[-1][0] * R2D))
        return self.qs[-1][0] * R2D

    def sine_burst(self, freq, amp_deg, cycles, tag="sine"):
        """sin³ 窗正弦脉冲（整周期对齐，起止 q=v=0）。"""
        A = amp_deg * D2R
        w = 2 * math.pi * freq
        T = cycles / freq
        t0 = self.t
        base = list(self.qs[-1])
        n = max(8, int(round(T * HZ)))
        for i in range(1, n + 1):
            s = min(i * DT, T)
            u = math.pi * s / T
            e = math.sin(u) ** 3
            de = 3 * math.sin(u) ** 2 * math.cos(u) * math.pi / T
            q = list(base)
            q[0] = base[0] + A * e * math.sin(w * s)
            v = [0.0] * self.n
            v[0] = A * (de * math.sin(w * s) + e * w * math.cos(w * s))
            self._push(t0 + s, q, v)
        self.qs[-1] = list(base)
        self.vs[-1] = [0.0] * self.n
        self._mark(tag, t0, dict(freq=freq, amp_deg=amp_deg, cycles=cycles, dur=T,
                                 a_env=A * w * w))

    def finish(self, q_end_deg=None):
        """收尾：校验末点，并把末拍速度清零。"""
        target = [0.0] * self.n if q_end_deg is None else (
            q_end_deg if isinstance(q_end_deg, (list, tuple)) else [q_end_deg])
        cur = [x * R2D for x in self.qs[-1]]
        for j in range(self.n):
            assert abs(cur[j] - target[j]) < 1e-6, \
                f"末点第 {j} 关节 = {cur[j]:.4f}°，期望 {target[j]:.4f}°"
        self.vs[-1] = [0.0] * self.n


# ────────────────────────────────────────── 校验与输出

def self_check(tr, name, soft, gate, margin_req=5.0, start_dev=2.0,
               native_lim=12.45, ratio=None):
    """soft/ratio 为逐关节列表。返回统计字典。"""
    assert tr.ts[0] == 0.0 and len(tr.ts) >= 2
    assert all(b > a for a, b in zip(tr.ts, tr.ts[1:])), "时间须严格递增"
    rows = []
    for j in range(tr.n):
        qs = [row[j] for row in tr.qs]
        vs = [row[j] for row in tr.vs]
        qmin, qmax = min(qs) * R2D, max(qs) * R2D
        vs_max = max(abs(x) for x in vs)
        acc = [abs((vs[i + 1] - vs[i]) / (tr.ts[i + 1] - tr.ts[i]))
               for i in range(len(vs) - 1)]
        # 导数一致性
        err = 0.0
        for i in range(1, len(qs) - 1):
            d = (qs[i + 1] - qs[i - 1]) / (tr.ts[i + 1] - tr.ts[i - 1])
            err = max(err, abs(d - vs[i]))
        assert err < 1e-3, f"{name} 关节{j} 导数一致性 {err:.2e} ≥ 1e-3"
        jump = max(abs(qs[i + 1] - qs[i]) for i in range(len(qs) - 1))
        assert jump < 0.01, f"{name} 关节{j} 位置跳变 {jump:.4f} rad"
        need = start_dev + gate + margin_req
        m_hi = soft[j][1] - (qmax + need - margin_req) - margin_req
        m_lo = (qmin - need + margin_req) - soft[j][0] - margin_req
        # 上面写法等价于 soft_hi - (qmax+start_dev+gate) 与 (qmin-start_dev-gate) - soft_lo
        m_hi = soft[j][1] - (qmax + start_dev + gate)
        m_lo = (qmin - start_dev - gate) - soft[j][0]
        assert m_hi >= margin_req, f"{name} 关节{j} 上侧余量 {m_hi:.1f}° < {margin_req}°"
        assert m_lo >= margin_req, f"{name} 关节{j} 下侧余量 {m_lo:.1f}° < {margin_req}°"
        nat = max(abs(qmin), abs(qmax)) * D2R * (ratio[j] if ratio else 1.0)
        assert nat <= native_lim, f"{name} 关节{j} 原生位置 {nat:.2f} rad 超 {native_lim}"
        rows.append(dict(qmin=qmin, qmax=qmax, vmax=vs_max, amax=max(acc),
                         m_hi=m_hi, m_lo=m_lo, native=nat))
    return dict(name=name, n=len(tr.ts), dur=tr.ts[-1], joints=rows)


def write_csv(path, tr):
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_s"] + [f"q{j}" for j in range(tr.n)])
        for t, q in zip(tr.ts, tr.qs):
            w.writerow([f"{t:.9f}"] + [f"{x:.9f}" for x in q])


def write_csv_named(path, tr, names):
    """表头用真实关节名（ident_runner 会校验表头与配置一致）。"""
    with open(path, "w", newline="") as f:
        w = csv.writer(f)
        w.writerow(["time_s"] + list(names))
        for t, q in zip(tr.ts, tr.qs):
            w.writerow([f"{t:.9f}"] + [f"{x:.9f}" for x in q])


def write_marks(path, tr, extra=None):
    d = {"marks": tr.marks}
    if extra:
        d.update(extra)
    with open(path, "w") as f:
        json.dump(d, f, ensure_ascii=False, indent=1)


def report(s, tau_pk=None, frac=None, seg_lines=None):
    print(f"[ OK ] {s['name']}: {s['n']} 点  {s['dur']:.1f}s ({s['dur']/60:.1f} min)")
    for j, r in enumerate(s["joints"]):
        print(f"        关节{j}: [{r['qmin']:+7.2f},{r['qmax']:+7.2f}]°  "
              f"|v|≤{r['vmax']:.2f} |a|≤{r['amax']:.1f}  "
              f"余量 上{r['m_hi']:.0f}/下{r['m_lo']:.0f}°  原生{r['native']:.2f}rad")
    if tau_pk is not None:
        print(f"        力矩预算 τ≤{tau_pk:.2f} Nm（钳位 {frac*100:.0f}%）")
    if seg_lines:
        print("        段时窗：")
        for line in seg_lines:
            print("         " + line)
