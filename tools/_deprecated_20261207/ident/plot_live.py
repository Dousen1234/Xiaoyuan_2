#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""plot_live.py —— 实时曲线：预期轨迹 vs 实际轨迹（多关节同屏）

设计要点（决定它能不能"高频刷新"）
----------------------------------
1. **增量读取**：只读文件新增的字节，不每次重解析整个 CSV。
   200 s × 100 Hz = 2 万行，全量重读在 20 Hz 刷新下会明显卡顿。
2. **复用图元**：首帧建好 Line2D，之后只 set_data，不 clear 重画。
3. **只画可见窗口**：滚动窗口外的点不送进绘图（再按 --max-points 抽稀）。
4. **自动识别关节**：日志里有几个关节就画几列，不写死 A1~A4。

布局
----
    N=1 ：3 行 × 1 列
    N≥2 ：3 行 × N 列（共用横轴），每列一个关节
    行：位置（指令 vs 实际）/ 跟踪误差 / 力矩（含钳位线）

三种模式
--------
  live（默认）  GUI 实时
  --text        纯文本表格（SSH / 无显示器）
  --once        出静态图并存 PNG

用法
----
  # 单关节（跑 A2 时看 A2）
  python3 plot_live.py --log ../../logs/A2_s1_meas.csv --config configs/legA.conf

  # 多关节（park 或 S2，日志里有 A2/A3 两列就自动画两列）
  python3 plot_live.py --log ../../logs/A23_s2_meas.csv --config configs/legA.conf

  # 只看其中一个 / 刷新率提到 50 Hz
  python3 plot_live.py --log ... --joint A2 --refresh 0.02

  # 无显示器
  python3 plot_live.py --log ... --text
"""
import argparse
import json
import os
import sys
import time

import numpy as np

SUFFIX = dict(qt="target_{}_rad", q="enc_{}_rad", v="vel_{}_rad_s",
              tau="tau_{}_nm", e="err_{}_rad")


# ────────────────────────────────────────── 增量读取

class Tail:
    """只读新增字节的 CSV 跟随器。表头解析一次，之后按列追加。"""

    def __init__(self, path):
        self.path = path
        self.offset = 0
        self.buf = ""
        self.cols = None          # 列名列表
        self.data = {}            # 列名 -> list[float]
        self.rows = 0
        self.truncated = False

    def reset(self):
        self.__init__(self.path)

    def poll(self):
        """返回 True 表示有新数据。文件被截断/重写时自动重置。"""
        try:
            size = os.path.getsize(self.path)
        except OSError:
            return False
        if size < self.offset:                 # 新一次运行覆盖了日志
            self.reset()
            self.truncated = True
            return True
        if size == self.offset:
            return False
        try:
            with open(self.path, "rb") as f:
                f.seek(self.offset)
                chunk = f.read()
        except OSError:
            return False
        self.offset += len(chunk)
        text = self.buf + chunk.decode("utf-8", "replace")
        lines = text.split("\n")
        self.buf = lines.pop()                 # 末尾可能是半行，留到下次
        got = False
        for ln in lines:
            ln = ln.strip()
            if not ln or ln.startswith("#"):
                continue
            if self.cols is None:
                if not ln.startswith("time_s"):
                    continue
                self.cols = ln.split(",")
                self.data = {c: [] for c in self.cols}
                continue
            parts = ln.split(",")
            if len(parts) != len(self.cols):
                continue
            try:
                vals = [float(v) for v in parts]
            except ValueError:
                continue
            for c, v in zip(self.cols, vals):
                self.data[c].append(v)
            self.rows += 1
            got = True
        return got

    # ── 查询 ──
    def joints(self):
        if self.cols is None:
            return []
        out = []
        for c in self.cols:
            if c.startswith("target_") and c.endswith("_rad"):
                out.append(c[len("target_"):-len("_rad")])
        return out

    def arr(self, key, joint):
        c = SUFFIX[key].format(joint)
        if c not in self.data or not self.data[c]:
            return None
        return np.asarray(self.data[c], dtype=float)

    def t(self):
        d = self.data.get("time_s")
        return np.asarray(d, dtype=float) if d else np.asarray([], dtype=float)


# ────────────────────────────────────────── 配置里的钳位

def clamps_from_config(path):
    """返回 {关节名: 关节端钳位 Nm}。配置里的钳位是电机端，需 × R。"""
    out = {}
    if not path or not os.path.exists(path):
        return out
    with open(path) as f:
        for line in f:
            line = line.split("#", 1)[0].strip()
            if not line.startswith("joint "):
                continue
            fld = line.split()
            if len(fld) < 12:
                continue
            try:
                out[fld[1]] = float(fld[10]) * float(fld[5])
            except ValueError:
                pass
    return out


def total_from_marks(path):
    if not path or not os.path.exists(path):
        return None
    try:
        d = json.load(open(path))
        mk = d.get("marks", d)
        return max(m[2] for m in mk)
    except Exception:
        return None


# ────────────────────────────────────────── 绘图

def _setup_font():
    import matplotlib
    matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "Noto Sans CJK JP",
                                              "WenQuanYi Zen Hei", "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False


class Panel:
    """一个关节的三行子图。图元只建一次，之后只 set_data。"""

    def __init__(self, axes, joint, clamp, show_vel=False):
        self.joint = joint
        self.clamp = clamp
        ax1, ax2, ax3 = axes
        self.ax = (ax1, ax2, ax3)

        self.l_qt, = ax1.plot([], [], "-", lw=4.0, color="#9ecae1", alpha=0.95,
                              solid_capstyle="butt", label="指令", zorder=2)
        self.l_q, = ax1.plot([], [], "-", lw=1.3, color="#d62728", label="实际", zorder=3)
        ax1.set_title(joint, fontsize=11)
        ax1.set_ylabel("角度 (°)", fontsize=9)
        ax1.grid(alpha=0.3)
        ax1.legend(loc="upper right", fontsize=7, ncol=2)

        self.l_e, = ax2.plot([], [], lw=1.0, color="#2ca02c")
        ax2.axhline(0, color="k", lw=0.6, alpha=0.4)
        ax2.set_ylabel("误差 (°)", fontsize=9)
        ax2.grid(alpha=0.3)
        self.tx_e = ax2.text(0.02, 0.95, "", transform=ax2.transAxes, fontsize=7.5,
                             va="top", color="#2a7a2a")

        self.l_tau, = ax3.plot([], [], lw=1.0, color="#9467bd")
        ax3.set_ylabel("力矩 (Nm)", fontsize=9)
        ax3.grid(alpha=0.3)
        self.show_vel = show_vel
        self.ax_v = None
        self.l_v = None
        if show_vel:
            self.ax_v = ax3.twinx()
            self.l_v, = self.ax_v.plot([], [], lw=0.7, color="#ff7f0e", alpha=0.55)
            self.ax_v.set_ylabel("速度 (°/s)", color="#ff7f0e", fontsize=8)
            self.ax_v.tick_params(axis="y", labelcolor="#ff7f0e", labelsize=7)
        if clamp and clamp > 0:
            for s in (+1, -1):
                ax3.axhline(s * clamp, color="r", lw=0.8, ls=":", alpha=0.7)
        self.tx_t = ax3.text(0.02, 0.95, "", transform=ax3.transAxes, fontsize=7.5,
                             va="top", color="#6a3d9a")
        for a in self.ax:
            a.tick_params(labelsize=7)
        self.ylim1 = self.ylim2 = self.ylim3 = None
        self._drawn = False

    def update(self, tail, window, max_points):
        t = tail.t()
        if t.size == 0:
            return
        n = t.size
        i0 = int(np.searchsorted(t, max(t[-1] - window, t[0]))) if window > 0 else 0
        step = max(1, (n - i0) // max_points)
        sl = slice(i0, n, step)
        tt = t[sl]

        def g(key, deg=False):
            a = tail.arr(key, self.joint)
            if a is None:
                return None
            a = a[sl]
            return np.degrees(a) if deg else a

        qt, q = g("qt", True), g("q", True)
        e, tau, v = g("e", True), g("tau"), g("v", True)

        if qt is not None:
            self.l_qt.set_data(tt, qt)
        if q is not None:
            self.l_q.set_data(tt, q)
        if e is not None:
            self.l_e.set_data(tt, e)
            self.tx_e.set_text(f"rms {np.sqrt(np.mean(e ** 2)):.3f}°  "
                               f"max {np.abs(e).max():.3f}°")
        if tau is not None:
            self.l_tau.set_data(tt, tau)
            pk = float(np.abs(tau).max())
            if self.clamp and self.clamp > 0:
                self.tx_t.set_text(f"峰 {pk:.2f} / 钳位 {self.clamp:.2f} "
                                   f"({pk / self.clamp * 100:.0f}%)")
            else:
                self.tx_t.set_text(f"峰 {pk:.2f} Nm")
        if v is not None and self.l_v is not None:
            self.l_v.set_data(tt, np.degrees(v))

        def grow(cur, data, pad=0.12, sym=False):
            if data is None or data.size == 0:
                return cur
            lo, hi = float(np.min(data)), float(np.max(data))
            if sym:
                m = max(abs(lo), abs(hi))
                lo, hi = -m, m
            span = max(hi - lo, 1e-6)
            lo -= span * pad
            hi += span * pad
            if cur is None:
                return (lo, hi)
            return (min(cur[0], lo), max(cur[1], hi))

        self.ylim1 = grow(self.ylim1, qt)
        self.ylim1 = grow(self.ylim1, q)
        if self.ylim1:
            self.ax[0].set_ylim(*self.ylim1)
        self.ylim2 = grow(self.ylim2, e, sym=True)
        if self.ylim2:
            self.ax[1].set_ylim(*self.ylim2)
        self.ylim3 = grow(self.ylim3, tau, sym=True)
        if self.ylim3:
            self.ax[2].set_ylim(*self.ylim3)

        x0 = float(tt[0]) if tt.size else 0.0
        x1 = float(tt[-1]) if tt.size else 1.0
        self.ax[0].set_xlim(x0, max(x1, x0 + 1.0))


def build_figure(n):
    import matplotlib.pyplot as plt
    cols = 1 if n == 1 else n
    w = 11.0 if n == 1 else min(4.6 * cols, 22.0)
    fig, axs = plt.subplots(3, cols, sharex=True, figsize=(w, 8.0), squeeze=False)
    return fig, axs


def pick_joints(tail, spec):
    js = tail.joints()
    if not spec:
        return js
    want = [s.strip() for s in spec.split(",")]
    return [j for j in want if j in js]


# ────────────────────────────────────────── 三种模式

def live(args):
    import matplotlib
    import matplotlib.pyplot as plt
    _setup_font()

    tail = Tail(args.log)
    clamps = clamps_from_config(args.config)
    total = total_from_marks(args.marks)
    fig = None
    panels = []
    warned = False

    while True:
        changed = tail.poll()
        if tail.cols is None:
            if not warned and not os.path.exists(args.log):
                print(f"等待日志出现：{args.log}", file=sys.stderr)
                warned = True
            plt.pause(max(args.refresh, 0.1))
            continue
        joints = pick_joints(tail, args.joint)
        if not joints:
            print(f"日志里没有 {args.joint}，可选：{tail.joints()}", file=sys.stderr)
            return 2
        if fig is None:
            fig, axs = build_figure(len(joints))
            for i, j in enumerate(joints):
                cl = args.clamp if args.clamp > 0 else clamps.get(j, 0.0)
                panels.append(Panel([axs[r][i] for r in range(3)], j, cl, args.show_vel))
            fig.tight_layout(rect=(0, 0, 1, 0.955))
            plt.show(block=False)

        if changed or not panels[0]._drawn:
            for p in panels:
                p.update(tail, args.window, args.max_points)
                p._drawn = True
        t = tail.t()
        if t.size:
            msg = f"{os.path.basename(args.log)}   t = {t[-1]:.1f} s   帧 {t.size}"
            if total:
                msg += f" / {total:.1f} s（{100 * t[-1] / total:.0f}%）"
            fig.suptitle(msg, fontsize=11)
        fig.canvas.draw_idle()
        plt.pause(args.refresh)
    return 0


def text(args):
    tail = Tail(args.log)
    clamps = clamps_from_config(args.config)
    total = total_from_marks(args.marks)
    print("实时状态（Ctrl+C 退出）")
    print(f"{'关节':>4}{'t(s)':>9}{'进度':>7}{'err_rms':>9}{'err_max':>9}"
          f"{'tau_pk':>8}{'占位':>7}{'v_pk':>8}")
    last = -1
    while True:
        tail.poll()
        t = tail.t()
        if t.size and (t.size != last or tail.truncated):
            last = t.size
            tail.truncated = False
            for j in pick_joints(tail, args.joint):
                e = tail.arr("e", j)
                tau = tail.arr("tau", j)
                v = tail.arr("v", j)
                cl = args.clamp if args.clamp > 0 else clamps.get(j, 0.0)
                line = f"{j:>4}{t[-1]:9.1f}"
                line += f"{100 * t[-1] / total:6.0f}%" if total else f"{'—':>7}"
                if e is not None:
                    ed = np.degrees(e)
                    line += f"{np.sqrt(np.mean(ed ** 2)):9.3f}{np.abs(ed).max():9.3f}"
                else:
                    line += f"{'':>18}"
                if tau is not None:
                    pk = float(np.abs(tau).max())
                    line += f"{pk:8.2f}"
                    line += f"{100 * pk / cl:6.0f}%" if cl else f"{'—':>7}"
                else:
                    line += f"{'':>15}"
                if v is not None:
                    line += f"{np.degrees(np.abs(v).max()):8.1f}"
                print(line, flush=True)
        if args.once:
            return 0
        time.sleep(args.refresh)


def once(args):
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    _setup_font()
    tail = Tail(args.log)
    for _ in range(5):
        if not tail.poll():
            break
    if tail.cols is None:
        print(f"读不到数据：{args.log}", file=sys.stderr)
        return 1
    joints = pick_joints(tail, args.joint)
    clamps = clamps_from_config(args.config)
    fig, axs = build_figure(len(joints))
    for i, j in enumerate(joints):
        cl = args.clamp if args.clamp > 0 else clamps.get(j, 0.0)
        p = Panel([axs[r][i] for r in range(3)], j, cl, args.show_vel)
        p.update(tail, 0.0, 10 ** 9)
    t = tail.t()
    fig.suptitle(f"{os.path.basename(args.log)}   共 {t.size} 帧 / {t[-1]:.1f} s",
                 fontsize=11)
    fig.tight_layout(rect=(0, 0, 1, 0.955))
    out = args.save or (os.path.splitext(os.path.basename(args.log))[0] + ".png")
    fig.savefig(out, dpi=120)
    print(f"→ {out}（{len(joints)} 个关节：{', '.join(joints)}）")
    return 0


def main(argv):
    ap = argparse.ArgumentParser(description="实时曲线：指令 vs 实际（多关节）")
    ap.add_argument("--log", required=True)
    ap.add_argument("--joint", help="逗号分隔，如 A2 或 A2,A3；缺省=日志里全部关节")
    ap.add_argument("--config", help="关节配置（读各关节钳位，自动画参考线）")
    ap.add_argument("--marks", help="轨迹 marks.json（显示进度）")
    ap.add_argument("--window", type=float, default=10.0, help="滚动窗口秒，0=全程")
    ap.add_argument("--refresh", type=float, default=0.05, help="刷新间隔秒（默认 20 Hz）")
    ap.add_argument("--max-points", type=int, default=4000, help="每帧最多画多少点")
    ap.add_argument("--clamp", type=float, default=0.0, help="统一钳位（覆盖配置）")
    ap.add_argument("--show-vel", action="store_true",
                    help="在力矩面板叠加速度（默认关：速度尖峰会把纵轴压扁）")
    ap.add_argument("--text", action="store_true")
    ap.add_argument("--once", action="store_true")
    ap.add_argument("--save", help="--once 输出 PNG")
    a = ap.parse_args(argv)

    if a.text:
        return text(a)
    if a.once:
        return once(a)
    try:
        return live(a)
    except Exception as exc:
        print(f"图形模式失败（{exc}），改用文本模式", file=sys.stderr)
        return text(a)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
