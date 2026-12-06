#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""标定数据分析工具（阶段 0 骨架，阶段 1b/2/3/4 逐步充实）。

数据源：ws_walk --calib 产出的 CSV（列见 calib_runner.cpp 日志头）。
依赖：仅 numpy（可选 scipy 用于 filtfilt，缺失时退化为滑动平均）。

子命令：
  summary   CSV 总览：项列表 / 时长 / fault / 到位误差（阶段 0 验收用）
  grip      手爪动作时长统计：μ/σ/μ+2σ → 阶段 1b 的 T_action（占位，1b 实现）
  friction  摩擦扫描：const_vel 项双向配对，(τ+ + τ−)/2 消重力 → Fc/b（占位，阶段 2）
  gravity   重力多姿态双向逼近平均 → ff_A/B/C（占位，阶段 2）
  gravity-id 静态姿态回归 Y_grav·π=τ → URDF 参数修正（占位，阶段 3）
  dyn-id    激励轨迹惯量辨识（占位，阶段 4）

用法示例：
  python3 tools/calib_analysis.py summary logs/calib_smoke.csv
"""
import argparse
import csv
import math
import sys

import numpy as np

try:
    from scipy.signal import butter, filtfilt
    HAVE_SCIPY = True
except Exception:
    HAVE_SCIPY = False

DEG = math.pi / 180.0
JOINT_NAMES = ["Y1", "P1", "P2", "Y2", "Y1B", "P1B", "P2B", "Y2B"]


def load_csv(path):
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f"空 CSV：{path}")
    return rows


def col(rows, name):
    return np.array([float(r[name]) for r in rows])


def smooth(x, fs=200.0, fc=10.0):
    """零相位低通：有 scipy 用 filtfilt（2 阶 Butterworth），否则滑动平均。"""
    if len(x) < 8:
        return x
    if HAVE_SCIPY:
        b, a = butter(2, fc / (fs / 2))
        return filtfilt(b, a, x)
    w = max(3, int(fs / fc) | 1)
    k = np.ones(w) / w
    return np.convolve(np.pad(x, w // 2, mode="edge"), k, mode="valid")


def segments(rows):
    """按 item 编号切段，返回 [(item, type, rows_slice), ...]。"""
    out = []
    start = 0
    for i in range(1, len(rows) + 1):
        if i == len(rows) or rows[i]["item"] != rows[start]["item"]:
            out.append((int(rows[start]["item"]), rows[start]["item_type"],
                        rows[start:i]))
            start = i
    return out


def middle(seg, lo=1 / 3, hi=2 / 3):
    """取段中段（避开起停瞬态）。"""
    n = len(seg)
    return seg[int(n * lo):max(int(n * hi), int(n * lo) + 1)]


# ── summary（阶段 0 验收） ──
def cmd_summary(args):
    rows = load_csv(args.csv)
    t = col(rows, "t_s")
    faults = col(rows, "fault")
    print(f"文件：{args.csv}")
    print(f"总拍数 {len(rows)}  时长 {t[-1]:.2f}s  fault {int(faults.sum())}")
    print(f"{'项':>3} {'类型':<10} {'关节':<5} {'拍数':>5} {'时长s':>7}  备注")
    for idx, typ, seg in segments(rows):
        dur = float(seg[-1]["t_s"]) - float(seg[0]["t_s"])
        note = ""
        js = [int(r["active_joint"]) for r in seg if int(r["active_joint"]) >= 0]
        j = js[0] if js else -1
        jname = JOINT_NAMES[j] if j >= 0 else "-"
        if typ in ("hold", "ramp") and j >= 0:
            q_end = float(seg[-1][f"q{j}"]) / DEG
            qr_end = float(seg[-1][f"qr{j}"]) / DEG
            note = f"末拍 q={q_end:.2f}° 参考={qr_end:.2f}° 误差={q_end - qr_end:+.2f}°"
        elif typ == "const_vel" and j >= 0:
            v = col(middle(seg), f"v{j}") / DEG
            note = f"中段均速 {v.mean():+.2f}°/s (σ={v.std():.2f})"
        elif typ == "grip":
            note = f"gripA {seg[0]['gripA']}→{seg[-1]['gripA']}  gripB {seg[0]['gripB']}→{seg[-1]['gripB']}"
        print(f"{idx:>3} {typ:<10} {jname:<5} {len(seg):>5} {dur:>7.2f}  {note}")


# ── 占位子命令（后续阶段实现） ──
def _todo(stage):
    def f(args):
        print(f"[待实现] 本子命令在{stage}实现；当前请先用 summary 检查采集质量。")
    return f


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = p.add_subparsers(dest="cmd", required=True)
    s = sub.add_parser("summary", help="CSV 总览与验收")
    s.add_argument("csv")
    s.set_defaults(func=cmd_summary)
    for name, stage in [("grip", "阶段 1b"), ("friction", "阶段 2"),
                        ("gravity", "阶段 2"), ("gravity-id", "阶段 3"),
                        ("dyn-id", "阶段 4")]:
        s = sub.add_parser(name, help=f"{stage}实现")
        s.add_argument("csv")
        s.set_defaults(func=_todo(stage))
    args = p.parse_args()
    args.func(args)


if __name__ == "__main__":
    main()