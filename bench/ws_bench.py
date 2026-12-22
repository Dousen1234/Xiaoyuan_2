#!/usr/bin/env python3
"""ws_bench —— 可视化调试工作台

窗口布局
    左上：x-z 侧视仿真（规划=浅色虚线 / 实际=深色实线，两者叠画＝一眼看出跟没跟上）
    右侧：连接与使能、步态参数、下发控制
    底部：8 关节状态表 + 跟踪误差曲线

数据通路
    ws_bridge（C++，200 Hz）──UDP 状态包──► 本程序（30 fps 画图）
    本程序 ──命令/轨迹分片──► ws_bridge

安全
    · 启动即只读；点“使能”才会解抱闸（bridge 侧也要收到 ENABLE）
    · 每 40 ms 发一次心跳；bridge 200 ms 收不到就自动卸力
    · “急停”发 ESTOP，bridge 立即抱闸并锁存（需重启 bridge 才能清）

用法
    python3 ws_bench.py                       # 开 GUI
    python3 ws_bench.py --headless --save x.png   # 无显示器：只出一帧核对布局
"""
from __future__ import annotations

import argparse
import math
import os
import socket
import struct
import sys
import threading
import time

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import gait_core as GC                                       # noqa: E402

MAGIC = 0x31435357
TRAJ_MARK = 0xFFFFFFFF
CMD = dict(PING=1, ENABLE=2, DISABLE=3, ESTOP=4, START=5, STOP=6,
           CLEAR=7, CLAW_GRIP=8, CLAW_OPEN=9, TRAJ_BEGIN=10, TRAJ_END=12)
STATE_FMT = "<IIdBBHIII"
STATE_HDR = struct.calcsize(STATE_FMT)
JN = ["A1", "A2", "A3", "A4", "B1", "B2", "B3", "B4"]


# ─────────────────────────── 通信 ───────────────────────────
class Link:
    def __init__(self, host="127.0.0.1", port=45690):
        self.host, self.port = host, port
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind(("127.0.0.1", 0))
        self.sock.settimeout(0.05)
        self.state = None
        self.t_last = 0.0
        self.lock = threading.Lock()
        self.running = True
        self.last_cmd = 0.0
        self.th = threading.Thread(target=self._rx, daemon=True)
        self.th.start()

    def _rx(self):
        while self.running:
            try:
                d, _ = self.sock.recvfrom(4096)
            except socket.timeout:
                continue
            except OSError:
                break
            if len(d) >= STATE_HDR:
                try:
                    self._parse(d)
                except struct.error:
                    pass

    def _parse(self, d):
        m, seq, t, st, fl, fa, nj, ti, tt = struct.unpack_from(STATE_FMT, d, 0)
        if m != 0x31425357:
            return
        js = []
        for k in range(min(nj, 8)):
            js.append(struct.unpack_from("<ffff", d, STATE_HDR + k * 16))
        with self.lock:
            self.state = dict(t=t, st=st, flags=fl, fault=fa, nj=nj,
                              idx=ti, total=tt, j=js, seq=seq)
            self.t_last = time.time()

    def cmd(self, c, f=(0.0, 0.0, 0.0, 0.0)):
        p = struct.pack("<IIBBH4f", MAGIC, 0, c, 0, 0, *f)
        try:
            self.sock.sendto(p, (self.host, self.port))
            self.last_cmd = time.time()
        except OSError:
            pass

    def send_traj(self, tr):
        n, dt = tr["n"], tr["dt"]
        self.cmd(CMD["TRAJ_BEGIN"], (float(n), dt, 0.0, 0.0))
        pts = bytearray()
        for i in range(n):
            q = tr["q"][i]
            v = tr["v"][i]
            ph = tr["ph"][i]
            pts += struct.pack("<8f8f8B", *q, *v, *ph)
        CH = 19                                   # 19×72 = 1368 B < 1400 MTU
        for i in range(0, n, CH):
            seg = pts[i * 72:min(i + CH, n) * 72]
            self.sock.sendto(struct.pack("<I", TRAJ_MARK) + seg, (self.host, self.port))
            time.sleep(0.0008)
        self.cmd(CMD["TRAJ_END"])

    def snapshot(self):
        with self.lock:
            s = dict(self.state) if self.state else None
            age = time.time() - self.t_last if self.state else 1e9
        return s, age

    def alive(self):
        _, age = self.snapshot()
        return age < 0.5

    def close(self):
        self.running = False
        try:
            self.sock.close()
        except OSError:
            pass


# ─────────────────────────── 绘图 ───────────────────────────
def fk_tilt(st):
    return st["q2"] + st["q3"]


def setup_mpl(interactive: bool):
    import matplotlib
    matplotlib.rcParams["font.sans-serif"] = ["Noto Sans CJK SC", "WenQuanYi Zen Hei",
                                              "DejaVu Sans"]
    matplotlib.rcParams["axes.unicode_minus"] = False
    if interactive:
        matplotlib.use("TkAgg")
    else:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    return plt


class Canvas:
    """x-z 侧视：画板、两腿（规划+实际）、掌面手指、包络。"""

    def __init__(self, fig, ax, gait: GC.Gait):
        self.fig, self.ax, self.gait = fig, ax, gait

    def draw(self, t_plan: float, t_act, states, show_plan=True):
        import matplotlib.patches as mp
        ax = self.ax
        ax.clear()
        ax.set_aspect("equal", adjustable="box")
        ax.set_facecolor("#FBFAF6")
        ax.grid(color="#EFEBE1", lw=0.6)
        for sp in ax.spines.values():
            sp.set_color("#D8D4C8")
        ax.set_xlabel("")
        ax.set_ylabel("z (mm)", fontsize=8, color="#6B6A64")

        X = self.gait.v * t_plan

        # 板（竖直薄墙）
        ax.add_patch(mp.Rectangle((GC.BOARD_X0, GC.BOARD_BOT),
                                  GC.BOARD_X1 - GC.BOARD_X0,
                                  GC.BOARD_TOP - GC.BOARD_BOT,
                                  facecolor="#F3EEE1", edgecolor="none", alpha=0.9, zorder=1))
        ax.plot([GC.BOARD_X0, GC.BOARD_X1], [GC.BOARD_TOP, GC.BOARD_TOP],
                color="#9A9382", lw=1.6, zorder=2)

        # 历史抓点
        for leg in ("A", "B"):
            off = 0.0 if leg == "A" else self.gait.tc / 2.0
            n = math.floor((t_plan + off) / self.gait.tc)
            for k in range(max(n, 0) + 1):
                gx = self.gait.v * (k * self.gait.tc - off) + GC.HIP_X[leg] + self.gait.s_grasp
                ax.plot([gx], [GC.BOARD_TOP], marker="v", ms=6, color="#2E7D32", zorder=8)

        # 基座横梁（规划位置）
        Zp = self.gait.body_z(t_plan)
        ax.add_patch(mp.FancyBboxPatch((X - 235, Zp + GC.HIP_Z + 2), 470, 46,
                                       boxstyle="round,pad=0,rounding_size=10",
                                       facecolor="#5A5850", edgecolor="none", zorder=4))

        COL = {"A": "#1F6FB2", "B": "#C86A18"}
        lw = GC.SEG_W * 0.42

        if show_plan:
            for leg in ("A", "B"):
                pts, st = GC.world_points(self.gait, t_plan, leg)
                for k1, k2, w in (("y1", "p1", .86), ("p1", "p2", .76),
                                  ("p2", "y2", .62), ("y2", "palm", .55)):
                    ax.plot([pts[k1][0], pts[k2][0]], [pts[k1][1], pts[k2][1]],
                            color=COL[leg], lw=lw * w, alpha=0.22,
                            solid_capstyle="round", zorder=5)
                pm = pts["palm"]
                a3 = fk_tilt(st)
                ax.add_patch(mp.Rectangle((pm[0] - GC.PALM_W / 2, pm[1]), GC.PALM_W,
                                          GC.PALM_T, angle=math.degrees(a3),
                                          rotation_point="xy", facecolor="none",
                                          edgecolor=COL[leg], lw=1.1, ls=(0, (3, 2)),
                                          alpha=0.75, zorder=6))

        # 实际（由回报的关节角驱动）
        if states is not None and len(states) >= 8:
            # 实际基座高度：取支撑腿的 depth（A2/A3 = idx1,2；B2/B3 = idx5,6）
            dA = GC.d_of_q2(states[1])
            dB = GC.d_of_q2(states[5])
            Za = GC.Z_PALM - GC.HIP_Z + 0.5 * (dA + dB)
            ax.add_patch(mp.FancyBboxPatch((X - 235, Za + GC.HIP_Z + 2), 470, 46,
                                           boxstyle="round,pad=0,rounding_size=10",
                                           facecolor="#8A8778", edgecolor="none",
                                           alpha=0.55, zorder=4))
            for leg, base in (("A", 0), ("B", 4)):
                info = GC.fk(states[base + 1], states[base + 2])
                pts = {k: (X + GC.HIP_X[leg] + info[k][0], Za + GC.HIP_Z + info[k][1])
                       for k in ("y1", "p1", "p2", "y2", "palm")}
                for k1, k2, w in (("y1", "p1", .86), ("p1", "p2", .76),
                                  ("p2", "y2", .62), ("y2", "palm", .55)):
                    ax.plot([pts[k1][0], pts[k2][0]], [pts[k1][1], pts[k2][1]],
                            color=COL[leg], lw=lw * w * 0.62,
                            solid_capstyle="round", zorder=7, alpha=0.95)
                pm = pts["palm"]
                a3 = info["a3"]
                ax.add_patch(mp.Rectangle((pm[0] - GC.PALM_W / 2, pm[1]), GC.PALM_W,
                                          GC.PALM_T, angle=math.degrees(a3),
                                          rotation_point="xy", facecolor=COL[leg],
                                          edgecolor="#2A2A26", lw=0.7, zorder=9))
                for dx in (-7.0, 7.0):
                    ax.add_patch(mp.Rectangle((pm[0] + dx - GC.FINGER_W / 2,
                                               pm[1] - GC.FINGER_L),
                                              GC.FINGER_W, GC.FINGER_L,
                                              facecolor="#3A3A34", edgecolor="none",
                                              zorder=9))

        ax.set_xlim(X - 480, X + 520)
        ax.set_ylim(GC.BOARD_TOP - 200, GC.BOARD_TOP + 760)


# ─────────────────────────── 主程序 ───────────────────────────
def run_gui(link: Link, gait: GC.Gait, headless=False, save=None):
    plt = setup_mpl(interactive=not headless)
    import matplotlib
    import tkinter as tk
    from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg

    root = tk.Tk() if not headless else None
    if root:
        root.title("行进系统 · 调试工作台")
        root.geometry("1500x880")
        root.configure(bg="#F4F2EC")

    fig = plt.figure(figsize=(13.5, 7.6), facecolor="#FBFAF6")
    if headless:
        ax = fig.add_axes([0.06, 0.34, 0.46, 0.56])
        ax_err = fig.add_axes([0.06, 0.07, 0.46, 0.17])
    else:
        ax = fig.add_axes([0.05, 0.30, 0.60, 0.63])
        ax_err = fig.add_axes([0.05, 0.06, 0.60, 0.17])
    canvas = Canvas(fig, ax, gait)

    # 误差曲线缓冲
    hist_t, hist_e = [], []
    t_start = time.time()

    def refresh():
        s, age = link.snapshot()
        t_plan = (time.time() - t_start) if s is None or s["st"] != 2 else \
                 (s["idx"] * gait.tc / max(1, int(round(gait.tc * 100))))
        states = [j[0] for j in s["j"]] if s else None
        canvas.draw(t_plan, None, states)

        # 误差曲线
        ax_err.clear()
        ax_err.set_facecolor("#FBFAF6")
        ax_err.grid(color="#EFEBE1", lw=0.5)
        for sp in ax_err.spines.values():
            sp.set_color("#D8D4C8")
        ax_err.set_ylabel("跟踪误差 (°)", fontsize=8, color="#6B6A64")
        ax_err.tick_params(colors="#8A867A", labelsize=7)
        if s:
            now = time.time() - t_start
            hist_t.append(now)
            hist_e.append([math.degrees(j[3]) for j in s["j"]])
            while hist_t and now - hist_t[0] > 8.0:
                hist_t.pop(0)
                hist_e.pop(0)
        if hist_t:
            arr = np.array(hist_e)
            for idx, nm in ((1, "A2"), (2, "A3"), (5, "B2"), (6, "B3")):
                ax_err.plot(hist_t, arr[:, idx], lw=0.9, label=nm)
            ax_err.legend(fontsize=7, loc="upper right", ncol=4, frameon=False)
            ax_err.set_xlim(max(0, hist_t[0]), hist_t[-1] + 0.1)

        fig.canvas.draw_idle()
        if root:
            root.after(33, refresh)

    if headless:
        # 出一帧：用 t=0.35·Tc 的时刻，双腿一支撑一摆动
        t_demo = gait.tc * 0.35
        fake = [0.0] * 8
        for leg, base in (("A", 0), ("B", 4)):
            st = gait.leg(t_demo, leg)
            # 故意加 0.6° 偏差，演示"深色实际 vs 浅色规划"的对比
            fake[base + 1] = st["q2"] + math.radians(0.6 if leg == "A" else -0.6)
            fake[base + 2] = st["q3"]
        canvas.draw(t_demo, None, fake)
        ax_err.clear()
        ax_err.set_title("跟踪误差（运行后实时刷新）", fontsize=7.5, color="#8A867A", pad=1)
        ax_err.set_ylim(-3, 3)
        fig.text(0.05, 0.955, "行进系统 · 调试工作台", fontsize=16, color="#1C1C1A")
        fig.text(0.05, 0.925,
                 f"v={gait.v:.0f} mm/s  L={gait.L:.0f} mm  Tc={gait.tc:.2f} s  "
                 f"duty={gait.duty:.2f}  每周期 {gait.step_len:.0f} mm    "
                 "浅色虚线=规划　深色实线=实际（由回报关节角驱动）",
                 fontsize=9.5, color="#5F5E5A")
        out = save or "/tmp/bench_frame.png"
        fig.savefig(out, facecolor="#FBFAF6", dpi=110)
        print("保存", out)
        return

    # ── GUI 控件 ──
    ctrl = tk.Frame(root, bg="#F4F2EC")
    ctrl.place(relx=0.67, rely=0.04, relwidth=0.31, relheight=0.92)
    fig_w = FigureCanvasTkAgg(fig, master=root)
    fig_w.get_tk_widget().place(relx=0.01, rely=0.02, relwidth=0.65, relheight=0.96)
    canvas_w = fig_w

    def label(txt, size=10, bold=False, fg="#1C1C1A"):
        return tk.Label(ctrl, text=txt, font=("Noto Sans CJK SC", size,
                                              "bold" if bold else "normal"),
                        bg="#F4F2EC", fg=fg, anchor="w", justify="left")

    row = [0]

    def add(txt, size=10, bold=False, fg="#1C1C1A", pady=(0, 2)):
        lb = label(txt, size, bold, fg)
        lb.grid(row=row[0], column=0, columnspan=2, sticky="w", pady=pady)
        row[0] += 1
        return lb

    add("连接", 12, True, pady=(0, 4))
    st_lb = label("● 未连接", 10, False, "#C0392B")
    st_lb.grid(row=row[0], column=0, columnspan=2, sticky="w")
    row[0] += 1

    btn_fr = tk.Frame(ctrl, bg="#F4F2EC")
    btn_fr.grid(row=row[0], column=0, columnspan=2, sticky="w", pady=4)
    row[0] += 1

    def mkbtn(parent, txt, cmd, bg="#E8E4D8"):
        b = tk.Button(parent, text=txt, command=cmd, bg=bg, relief="flat",
                      font=("Noto Sans CJK SC", 9), padx=10, pady=4)
        b.pack(side="left", padx=2)
        return b

    enabled = [False]

    def do_enable():
        link.cmd(CMD["ENABLE"])
        enabled[0] = True

    def do_disable():
        link.cmd(CMD["DISABLE"])
        enabled[0] = False

    def do_estop():
        link.cmd(CMD["ESTOP"])
        enabled[0] = False

    mkbtn(btn_fr, "使能", do_enable, "#DDEBD6")
    mkbtn(btn_fr, "下使能", do_disable)
    mkbtn(btn_fr, "急停", do_estop, "#F3D6D2")

    # 步态参数
    add("步态参数", 12, True, pady=(10, 4))
    params = {}

    def add_slider(key, txt, lo, hi, init, fmt="{:.2f}"):
        f = tk.Frame(ctrl, bg="#F4F2EC")
        f.grid(row=row[0], column=0, columnspan=2, sticky="we", pady=1)
        row[0] += 1
        tk.Label(f, text=txt, width=12, anchor="w", bg="#F4F2EC",
                 font=("Noto Sans CJK SC", 9)).pack(side="left")
        val = tk.StringVar(value=fmt.format(init))
        s = tk.Scale(f, from_=lo, to=hi, resolution=(hi - lo) / 200.0,
                     orient="horizontal", showvalue=False, length=190,
                     bg="#F4F2EC", highlightthickness=0, troughcolor="#E4E0D4")
        s.set(init)
        s.pack(side="left", padx=4)
        lb = tk.Label(f, textvariable=val, width=7, bg="#F4F2EC",
                      font=("Noto Sans CJK SC", 9))
        lb.pack(side="left")
        params[key] = (s, val, fmt)

        def upd(_=None):
            val.set(fmt.format(s.get()))
            gait.set(**{key: s.get()})
            info_lb.config(text=fmt_info())
        s.config(command=upd)
        return s

    add_slider("v", "速度 mm/s", 60, 300, gait.v, "{:.0f}")
    add_slider("L", "步长 mm", 120, 320, gait.L, "{:.0f}")
    add_slider("overlap", "重叠 s", 0.0, 0.20, gait.p["overlap"], "{:.3f}")
    add_slider("lift_knee", "摆动屈膝 rad", 0.0, 0.8, gait.p["lift_knee"], "{:.2f}")
    add_slider("kp_sup", "kp 支撑", 40, 300, gait.p["kp_sup"], "{:.0f}")
    add_slider("kd_sup", "kd 支撑", 2, 30, gait.p["kd_sup"], "{:.0f}")
    add_slider("kp_swing", "kp 摆动", 40, 300, gait.p["kp_swing"], "{:.0f}")
    add_slider("kd_swing", "kd 摆动", 2, 30, gait.p["kd_swing"], "{:.0f}")

    def fmt_info():
        g = gait
        r = GC.selfcheck(g, 120)
        flag = "OK" if g.ok and r["err"] < 1e-6 and r["tilt"] < 1e-6 else "⚠"
        return (f"{flag} Tc={g.tc:.2f}s  Tfix={g.tfix:.2f}  Tfly={g.tfly:.2f}  "
                f"duty={g.duty:.2f}\n    每周期 {g.step_len:.0f} mm  "
                f"q2∈[{r['q2'][0]:+.0f},{r['q2'][1]:+.0f}]°  "
                f"q3∈[{r['q3'][0]:+.0f},{r['q3'][1]:+.0f}]°\n"
                f"    掌心世界误差 {r['err']:.2e} mm  tilt≤{r['tilt']:.2f}°")

    info_lb = tk.Label(ctrl, text=fmt_info(), font=("Noto Sans CJK SC", 8),
                       bg="#F4F2EC", fg="#5F5E5A", anchor="w", justify="left")
    info_lb.grid(row=row[0], column=0, columnspan=2, sticky="w", pady=4)
    row[0] += 1

    # 下发
    add("下发", 12, True, pady=(10, 4))
    f2 = tk.Frame(ctrl, bg="#F4F2EC")
    f2.grid(row=row[0], column=0, columnspan=2, sticky="w", pady=3)
    row[0] += 1

    pre_lb = label("轨迹：未生成", 9, False, "#5F5E5A")
    pre_lb.grid(row=row[0], column=0, columnspan=2, sticky="w", pady=2)
    row[0] += 1

    traj_cache = {}

    def do_preview():
        tr = gait.traj(2)
        traj_cache["tr"] = tr
        pre_lb.config(text=f"轨迹：{tr['n']} 点 @ {1/tr['dt']:.0f} Hz"
                           f"（{tr['n']*tr['dt']:.2f} s，2 周期）", fg="#2E7D32")

    def do_upload():
        if "tr" not in traj_cache:
            do_preview()
        link.send_traj(traj_cache["tr"])
        pre_lb.config(text=f"已下发 {traj_cache['tr']['n']} 点", fg="#1F6FB2")

    def do_start():
        link.cmd(CMD["START"])

    def do_stop():
        link.cmd(CMD["STOP"])

    mkbtn(f2, "预览", do_preview)
    mkbtn(f2, "下发", do_upload, "#DCE6F0")
    mkbtn(f2, "开跑", do_start, "#DDEBD6")
    mkbtn(f2, "停止", do_stop)

    # 状态表
    add("关节状态", 12, True, pady=(10, 4))
    tbl = tk.Text(ctrl, height=10, width=44, font=("DejaVu Sans Mono", 8),
                  bg="#FCFBF7", relief="flat", fg="#2E2D28")
    tbl.grid(row=row[0], column=0, columnspan=2, sticky="we")
    row[0] += 1

    def update_ui():
        s, age = link.snapshot()
        if s is None:
            st_lb.config(text="● 未连接（bridge 未启动？）", fg="#C0392B")
        elif age > 0.5:
            st_lb.config(text=f"● 失联 {age*1000:.0f} ms", fg="#C0392B")
        else:
            mode = "REAL" if (s["flags"] & 8) else "SIM"
            names = {0: "IDLE", 1: "ENABLED", 2: "RUNNING", 3: "FAULT"}
            st_lb.config(text=f"● {mode} / {names.get(s['st'],'?')}  "
                              f"fault=0x{s['fault']:04X}  轨迹 {s['idx']}/{s['total']}",
                         fg="#2E7D32" if s["st"] in (1, 2) else "#C0392B")
            lines = ["关节     q(°)     v(°/s)   tau(Nm)  err(°)",
                     "-" * 44]
            for k in range(min(8, len(s["j"]))):
                q, v, tau, er = s["j"][k]
                lines.append(f"{JN[k]:4s} {math.degrees(q):8.2f} {math.degrees(v):8.1f} "
                             f"{tau:8.2f} {math.degrees(er):7.3f}")
            tbl.delete("1.0", "end")
            tbl.insert("1.0", "\n".join(lines))
        root.after(120, update_ui)

    def heartbeat():
        link.cmd(CMD["PING"])
        root.after(40, heartbeat)

    canvas_w.draw()
    refresh()
    update_ui()
    heartbeat()
    root.protocol("WM_DELETE_WINDOW", lambda: (link.close(), root.destroy()))
    root.mainloop()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=45690)
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--save", default=None)
    a = ap.parse_args()

    gait = GC.Gait()
    r = GC.selfcheck(gait, 200)
    print(f"步态：Tc={gait.tc:.3f}s Tfix={gait.tfix:.3f} Tfly={gait.tfly:.3f} "
          f"duty={gait.duty:.3f} 每周期 {gait.step_len:.0f} mm")
    print(f"      掌心世界误差 {r['err']:.2e} mm，tilt≤{r['tilt']:.2f}°，"
          f"q2∈[{r['q2'][0]:+.1f},{r['q2'][1]:+.1f}]°")

    link = Link(a.host, a.port)
    try:
        run_gui(link, gait, headless=a.headless, save=a.save)
    finally:
        link.close()


if __name__ == "__main__":
    main()
