#!/usr/bin/env python3
# =============================================================================
#  plot_claw.py —— 把 claw_logger 记录的 CSV 画成曲线图
#
#  用法：
#    python3 tools/plot_claw.py Data_logger/logs/claw_xxx.csv
#    python3 tools/plot_claw.py xxx.csv -o out.png --no-show
#    python3 tools/plot_claw.py xxx.csv --fields angles,duty
#
#  CSV 列（claw_logger 固定 16 列）：
#    t_s,
#    m1_deg,m2_deg,m3_deg,
#    m1_hall,m2_hall,m3_hall,
#    m1_duty,m2_duty,m3_duty,
#    state,fault_mask,sync_deg,result,reached,base_id
#
#  只读文件、只画图，不接触任何硬件。
# =============================================================================
import argparse
import csv
import sys
from pathlib import Path

FIELDSETS = {
    "angles": ["m1_deg", "m2_deg", "m3_deg"],
    "hall": ["m1_hall", "m2_hall", "m3_hall"],
    "duty": ["m1_duty", "m2_duty", "m3_duty"],
    "misc": ["fault_mask", "sync_deg", "result"],
}

STATE_NAMES = {0: "Idle", 1: "Moving", 2: "Hold", 3: "Fault"}

# ★ 图里一律用英文标签。
#   matplotlib 3.6 没有逐字符字体回退，而本机可用的 CJK 字体
#   （Droid Sans Fallback）又缺 Latin 字形，中英混排必然出豆腐块。
#   中文提示全部走终端 stderr / stdout，图面保持纯 ASCII。

def load(path):
    with open(path, newline="", encoding="utf-8") as f:
        rows = list(csv.DictReader(f))
    if not rows:
        sys.exit(f"错误：{path} 是空文件")
    return rows


def as_float(rows, key):
    out = []
    for r in rows:
        try:
            out.append(float(r[key]))
        except (KeyError, ValueError):
            out.append(float("nan"))
    return out


def main():
    ap = argparse.ArgumentParser(description="把 claw_logger 的 CSV 画成曲线图")
    ap.add_argument("csv", help="日志 CSV 路径")
    ap.add_argument("-o", "--out", help="输出 PNG 路径（默认与 CSV 同名 .png）")
    ap.add_argument("--fields", default="angles,duty",
                    help=f"要画的组，逗号分隔，可选：{','.join(FIELDSETS)}（默认 angles,duty）")
    ap.add_argument("--start", type=float, default=None, help="只画 t >= START 的区间（秒）")
    ap.add_argument("--end", type=float, default=None, help="只画 t <= END 的区间（秒）")
    ap.add_argument("--title", default=None, help="图标题")
    ap.add_argument("--no-show", action="store_true", help="只存文件，不弹窗口")
    args = ap.parse_args()

    path = Path(args.csv)
    if not path.is_file():
        sys.exit(f"错误：找不到 {path}")

    try:
        import matplotlib
        if args.no_show:
            matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        sys.exit(
            "错误：缺少 matplotlib。\n"
            "  允许系统包的环境：pip install --break-system-packages matplotlib\n"
            "  或使用仓库里已有的依赖目录：\n"
            "    PYTHONPATH=/data/workspaces/Xiaoyuan_2/HANDS/Hands_ctl/claws_control_1/.pydeps \\\n"
            "      python3 tools/plot_claw.py <csv>"
        )

    rows = load(path)
    t = as_float(rows, "t_s")

    if args.start is not None or args.end is not None:
        lo = args.start if args.start is not None else float("-inf")
        hi = args.end if args.end is not None else float("inf")
        keep = [i for i, x in enumerate(t) if lo <= x <= hi]
        if not keep:
            sys.exit("错误：指定时间区间内没有数据点")
        rows = [rows[i] for i in keep]
        t = [t[i] for i in keep]

    groups = [g.strip() for g in args.fields.split(",") if g.strip()]
    bad = [g for g in groups if g not in FIELDSETS]
    if bad:
        sys.exit(f"错误：未知的组 {bad}，可选：{list(FIELDSETS)}")

    fig, axes = plt.subplots(len(groups), 1, figsize=(11, 3.2 * len(groups)),
                             sharex=True, squeeze=False)
    axes = [a[0] for a in axes]

    for ax, group in zip(axes, groups):
        for key in FIELDSETS[group]:
            ax.plot(t, as_float(rows, key), linewidth=1.0, label=key)
        ax.set_ylabel(group)
        ax.grid(True, alpha=0.3)
        ax.legend(loc="best", fontsize=8)

    # 在最后一张图上标出状态切换（Moving/Hold/Fault）。
    states = as_float(rows, "state")
    prev = None
    for i, s in enumerate(states):
        if prev is not None and s != prev:
            axes[-1].axvline(t[i], color="0.6", linestyle=":", linewidth=0.8)
            axes[-1].annotate(STATE_NAMES.get(int(s), str(int(s))), (t[i], 0.02),
                              xycoords=("data", "axes fraction"), fontsize=7, color="0.35")
        prev = s

    title = args.title or path.name
    reached = sum(1 for r in rows if r.get("reached") == "1")
    faults = sorted({r.get("fault_mask") for r in rows if r.get("fault_mask") not in (None, "0")})
    tail = f"   faults={','.join(faults)}" if faults else "   no fault"
    fig.suptitle(
        f"{title}   t={t[0]:.2f}..{t[-1]:.2f}s   n={len(rows)}   reached={reached}{tail}",
        fontsize=10,
    )
    fig.tight_layout(rect=(0, 0, 1, 0.98))

    out = Path(args.out) if args.out else path.with_suffix(".png")
    fig.savefig(out, dpi=130)
    print(f"已保存：{out}")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
