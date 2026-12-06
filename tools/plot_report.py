#!/usr/bin/env python3
# plot_report.py —— 从验收日志生成 MuJoCo 验证报告图表
# 用法: python3 tools/plot_report.py   （输出到 information/figures/）
import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.family"] = "AR PL UMing CN"
plt.rcParams["axes.unicode_minus"] = False

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
OUT = os.path.join(ROOT, "information", "figures")
os.makedirs(OUT, exist_ok=True)


def load(name):
    with open(os.path.join(ROOT, "logs", name + ".csv")) as f:
        return list(csv.DictReader(f))


def col(rows, key, scale=1.0):
    return [float(r[key]) * scale for r in rows]


DEG = 57.29577951308232

# ── 图 1：V2 z530 三周期 base_x 前进曲线（B19 基线 vs B25 最终） ──
fig, ax = plt.subplots(figsize=(9, 4.2))
for name, label, c in [("mj_v2_B19", "B19 基线（无门控）", "#999999"),
                       ("mj_v2_B25", "B25 最终（重夹门控+豁免）", "#1f77b4")]:
    rows = load(name)
    ax.plot(col(rows, "t_s"), col(rows, "base_x"), label=label, color=c, lw=1.6)
for b in (4.83, 9.665, 14.80):
    ax.axvline(b, color="k", ls=":", lw=0.8, alpha=0.5)
ax.text(4.83, 0.02, " 周期边界", fontsize=9, alpha=0.7)
rows = load("mj_v2_B25")
fz = col(rows, "frozen")
t = col(rows, "t_s")
spans, s0 = [], None
for i, f in enumerate(fz + [0]):
    if f and s0 is None:
        s0 = t[i]
    elif not f and s0 is not None:
        spans.append((s0, t[i - 1]))
        s0 = None
for a, b in spans:
    ax.axvspan(a, b, color="orange", alpha=0.25)
ax.axvspan(spans[0][0], spans[0][1], color="orange", alpha=0.25, label="相位冻结段")
ax.set_xlabel("t (s)")
ax.set_ylabel("base_x (m)")
ax.set_title("V2 z530 三周期机身前进：B25 = 1.129 m（0.376 m/周期），B19 = 0.632 m")
ax.legend(loc="upper left")
ax.grid(alpha=0.3)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig1_base_x.png"), dpi=140)
plt.close(fig)

# ── 图 2：冻结事件与治理器豁免前后对比（clip 触发源） ──
fig, axes = plt.subplots(2, 1, figsize=(9, 5.2), sharex=True)
for ax, name, title in [(axes[0], "mj_v2_B19", "B19：无豁免 —— 冻结 961 拍，前进 0.632 m"),
                        (axes[1], "mj_v2_B25", "B25：摆动/重叠期豁免 —— 冻结 901 拍，前进 1.129 m")]:
    rows = load(name)
    t = col(rows, "t_s")
    ax.fill_between(t, col(rows, "frozen"), step="mid", color="orange", alpha=0.5, label="frozen")
    ax.fill_between(t, col(rows, "hold_req"), step="mid", color="red", alpha=0.5, label="hold_req")
    ax.plot(t, col(rows, "phase"), color="#1f77b4", lw=1.0, label="phase")
    ax.set_ylabel("phase / 标志")
    ax.set_title(title, fontsize=11)
    ax.legend(loc="upper right", fontsize=8, ncol=3)
    ax.grid(alpha=0.3)
axes[1].set_xlabel("t (s)")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig2_freeze.png"), dpi=140)
plt.close(fig)

# ── 图 3：Sim vs MJ 关节轨迹（q0/q2/q6，V2） ──
rows_m = load("mj_v2_B25")
rows_s = load("sim_v2_B25")
fig, axes = plt.subplots(3, 1, figsize=(9, 6.4), sharex=True)
for ax, j, name in zip(axes, (0, 2, 6), ("A_Y1（摆髋）", "A_P2（膝）", "B_P2（膝）")):
    ax.plot(col(rows_s, "t_s"), col(rows_s, f"q{j}", DEG), color="#2ca02c", lw=1.2,
            label="Sim（单质量+齿隙模型）")
    ax.plot(col(rows_m, "t_s"), col(rows_m, f"q{j}", DEG), color="#1f77b4", lw=1.2,
            label="MuJoCo（全刚体+锚点约束）")
    ax.set_ylabel(f"q{j} (deg)")
    ax.set_title(name, fontsize=11)
    ax.legend(loc="upper right", fontsize=8)
    ax.grid(alpha=0.3)
axes[2].set_xlabel("t (s)")
fig.suptitle("V2 三周期关节轨迹对照：包络一致，MJ 因冻结/锚点拖拽产生细节差异", fontsize=12)
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig3_sim_vs_mj.png"), dpi=140)
plt.close(fig)

# ── 图 4：实发力矩包络 vs 钳位（MJ V2 B25） ──
fig, ax = plt.subplots(figsize=(9, 4.2))
labels = ["A_Y1", "A_P1", "A_P2", "A_Y2", "B_Y1", "B_P1", "B_P2", "B_Y2"]
clamp = [3.3, 13.5, 13.5, 3.3, 3.3, 13.5, 13.5, 3.3]
mx = [max(abs(float(r[f"tm{j}"])) for r in rows_m) for j in range(8)]
xs = range(8)
ax.bar(xs, mx, color=["#1f77b4" if m < c * 0.999 else "#d62728" for m, c in zip(mx, clamp)],
       alpha=0.8, label="max |tm_sent|")
ax.plot(xs, clamp, "k_", ms=22, mew=2, label="PT 钳位 T_clamp")
for j, (m, c) in enumerate(zip(mx, clamp)):
    sat = sum(r[f"sat{j}"] == "1" for r in rows_m)
    if sat:
        ax.text(j, m + 0.3, f"{sat}拍钳位", ha="center", fontsize=8, color="#d62728")
ax.set_xticks(list(xs), labels)
ax.set_ylabel("电机端力矩 (Nm)")
ax.set_title("MJ V2 z530 三周期：实发力矩全部 ≤ T_clamp（安全门有效），指令尖峰被钳位吸收")
ax.legend()
ax.grid(alpha=0.3, axis="y")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig4_torque.png"), dpi=140)
plt.close(fig)

# ── 图 5：三配置前进距离汇总 ──
fig, ax = plt.subplots(figsize=(8, 4))
cfgs = ["V1 z520\n(Tc=6.6s)", "V2 z520\n(Tc=3.933s)", "V2 z530\n(Tc=3.933s)"]
b19 = [1.5636, 0.6376, 0.6324]
b25 = [1.5512, 1.1208, 1.1292]
w = 0.35
ax.bar([i - w / 2 for i in range(3)], b19, w, color="#999999", label="B19 基线")
ax.bar([i + w / 2 for i in range(3)], b25, w, color="#1f77b4", label="B25 最终")
for i, (a, b) in enumerate(zip(b19, b25)):
    ax.text(i - w / 2, a + 0.02, f"{a:.3f}", ha="center", fontsize=9)
    ax.text(i + w / 2, b + 0.02, f"{b:.3f}", ha="center", fontsize=9)
ax.set_xticks(range(3), cfgs)
ax.set_ylabel("3 周期机身前进 (m)")
ax.set_title("三配置 0 fault 验收：V2 前进 +77%，V1 仅 -0.8%（门控良性代价）")
ax.legend()
ax.grid(alpha=0.3, axis="y")
fig.tight_layout()
fig.savefig(os.path.join(OUT, "fig5_summary.png"), dpi=140)
plt.close(fig)

print("图表已生成：", sorted(os.listdir(OUT)))