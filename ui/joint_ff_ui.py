#!/usr/bin/env python3
"""关节前馈力辨识流程 UI（PyQt5）。

把「单个关节前馈参数测定」的整条流程收进一个窗口，每步一个按钮，
按钮背后直接调用仓库里已有的程序，不重写任何算法：

    步骤 1  生成辨识轨迹     -> trajectory/gen/gen_friction_traj_<关节>.py
    步骤 2  跑辨识轨迹       -> build/bin/<关节程序> --execute
    步骤 3  参数计算         -> trajectory/gen/compute_feedforward.py --json
    步骤 4  写入参数文档     -> 本脚本生成 json 参数库 + Markdown 记录
    步骤 5  生成对照组轨迹   -> trajectory/gen/gen_p2p_traj_<关节>.py
    步骤 6  跑对照组         -> build/bin/<关节程序> --execute

P1 / P2 / Y1 / Y2 四个关节档案
------------------------------
四个关节走的是同一套辨识流程（0 前馈跑 A 组 -> 拟合 5 个常数 -> 加前馈跑
B 组对照），差别只有电机型号、CAN ID、机械量程、传动比、前馈常数与文件名，
所以各有自己的一套源码 / 轨迹脚本 / 可执行文件。界面顶部「关节档案」单选
切换，切换后本文件里所有路径常量（源码、轨迹、日志、两个脚本、二进制、
画图脚本、力矩上限、前馈常数行号）一次性重绑到该档案，并且把步骤①的角度
参数与步骤⑤的落点输入一起切过去。

P 系列 / Y 系列的本质差异（决定了两处界面差异）
    P1/P2  电机 5060 + 关节端 MPT 编码器闭环，减速比 162，
           实机前必须确认是否重新标零（ZERO=写编码器 Flash / SKIP）。
    Y1/Y2  电机 3040 直驱（减速比 101，motor_output_per_joint=1），
           反馈取电机内部 MIT 帧，无外挂编码器，程序里连 --zero-only /
           --no-zero 都没有，所以预检对话框里不出现标零单选。

为什么轨迹文件名不能选
----------------------
每份关节源码里 trajectory_name / log_name 都是编译期常量，程序固定读
    data_logger/trajectories/<trajectory_name>.csv
固定写
    data_logger/measurements/<log_name>.csv
名字带关节后缀，是为了让各关节的数据互不覆盖。而各轨迹生成器的默认
输出路径恰好就是前者，所以「生成 -> 跑」天然衔接。

但日志是**每次运行覆盖**（experiment::overwrite）。所以本 UI 在每次实机
运行结束后自动把日志归档到
    data_logger/archive/<时间戳>_<通道>_<ID>_<用途>/
否则换第二个关节一跑，上一个关节的数据就没了。

参数怎么进源码
--------------
ff_A/B/C/Fc/b 是 constexpr（P1 在 :157-161，P2 在 :169-173，Y1/Y2 在 :121-125），
程序没有 --params 参数，行号由 apply_joint_profile() 扫描实际源码后填写。
步骤 4 只负责算出、存档、生成可粘贴的代码块；真正落盘由
「源码参数小工具」完成（改 kp/kd、把 5 个常数一键清零、整批写入）。
写入是逐行精确匹配 + 写前写后双重校验，匹配不到或有歧义就整批拒绝，
一个字节都不写。写完必须点「编译」重新生成该关节的可执行文件，
否则实机跑的还是旧二进制。

安全约束（硬件禁动令）
----------------------
实机按钮（步骤 2 / 6）会解抱闸动电机。UI 把它们设计成：
  1. 先弹预检对话框：列出 通道 / ID / 轨迹 / 时长 / 目标范围 / 力矩上限，
     P 系列还要选标零方式（ZERO 或 SKIP，默认 SKIP，不写 Flash）；
     Y 系列直驱无外挂编码器，对话框里不出现这一项；
  2. 必须手工键入大写 RUN 才能武装；
  3. 运行中出现清错提示会再弹一次对话框，不会自动发 CLEAR；
  4. 顶部常驻「急停（SIGINT）」按钮，随时可停；
  5. 每个实机按钮旁边都有「离线校验」——不加 --execute，只查轨迹，
     不开串口、不开 CAN、不标零、不运动。

用法:
    python3 ui/joint_ff_ui.py              # 启动图形界面
    python3 ui/joint_ff_ui.py --self-test  # 只做离线自检，不开窗口
"""

from __future__ import annotations

import csv
import json
import math
import os
import re
import shutil
import subprocess
import sys
import tempfile
import datetime

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

PARAM_DIR = os.path.join(REPO_ROOT, "params", "joint")
PARAM_DB = os.path.join(PARAM_DIR, "joint_ff_db.json")
DOC_DIR = PARAM_DIR
ARCHIVE_DIR = os.path.join(REPO_ROOT, "data_logger", "archive")
PICS_DIR = os.path.join(REPO_ROOT, "draw", "pics")

TOOL_COMPUTE = os.path.join(REPO_ROOT, "trajectory", "gen",
                            "compute_feedforward.py")

DEG = 180.0 / math.pi

# 外挂编码器（P1/P2 才有，Y1/Y2 直驱无外挂编码器）
ENCODER_ADDR_DEFAULT = 31   # 出厂默认 0x1F
ENCODER_DEVICE = "/dev/ttyUSB0"


# ======================================================================
# 关节档案：P1 / P2 / Y1 / Y2 共用同一套辨识流程，只是路径与量程不同
# ======================================================================
# 每个档案给出：
#   src        主程序源码（编译目标名 = 去掉 .cpp）
#   traj       主程序固定读取的轨迹 CSV（名字由 C++ 编译期常量决定）
#   log        主程序写出的日志 CSV
#   friction   辨识轨迹生成脚本
#   p2p        对照轨迹生成脚本
#   plot       该关节的日志画图脚本
#   motor_id   该关节的电机 CAN ID（切换档案时用作界面默认值）
#   joint_min/max  关节端软限位（度），界面提示+轨迹范围校验（2026-12-06 用户统一：
#                  Y1/Y2 ±130、P1 ±110、P2 -170~+50；机械 Y1/Y2 ±180、P1 ±120、P2 -180~+60）
#   torque_limit_nm 主程序 settings 里 max_command_motor_torque_nm 的值
#   has_encoder_zero 实机前是否需要选「是否重新标零外挂编码器」
#   scale_flag/range/tip  步骤①的角度输入如何映射到脚本参数
#   p2p_mode   步骤⑤落点输入形态："amp" / "hi_lo" / "pos_ab"
JOINT_PROFILES = {
    "P1": {
        "src": os.path.join(REPO_ROOT, "tools", "leg", "p_joint_mit_test_P1.cpp"),
        "traj": os.path.join(REPO_ROOT, "data_logger", "trajectories",
                             "p_joint_trajectory_P1.csv"),
        "log": os.path.join(REPO_ROOT, "data_logger", "measurements",
                            "p_joint_mit_test_log_P1.csv"),
        "friction": os.path.join(REPO_ROOT, "trajectory", "gen",
                                 "gen_friction_traj_P1.py"),
        "p2p": os.path.join(REPO_ROOT, "trajectory", "gen",
                            "gen_p2p_traj_P1.py"),
        "plot": os.path.join(REPO_ROOT, "draw", "make_pics",
                             "plot_p_joint_test.py"),
        "motor_id": 2,
        "joint_min": -110.0,
        "joint_max": +110.0,
        "torque_limit_nm": 10.56,
        "has_encoder_zero": True,
        # P1 脚本用 --amp（围绕 0° 对称缩放）与 --amp（p2p 对称幅值）
        "scale_flag": "--amp",
        "scale_range": (0.05, 1.10),
        "scale_tip": "角度缩放：1.0 = ±72°，1.10 = ±79.2°（上限）",
        "p2p_mode": "amp",
        # 生成器 gen_p2p_traj_P1.py 硬校验 amp<=70°（保守辨识上限），UI 不放宽
        "p2p_range": (5.0, 70.0),
        "p2p_default": 60.0,
        "p2p_lo_range": None,
        "p2p_lo_default": None,
        # P1 四段等长，只用一个「每段」时长
        "p2p_dur_default": 5.0,
        "p2p_dur_lo_default": None,
    },
    "P2": {
        "src": os.path.join(REPO_ROOT, "tools", "leg", "p_joint_mit_test_P2.cpp"),
        "traj": os.path.join(REPO_ROOT, "data_logger", "trajectories",
                             "p_joint_trajectory_P2.csv"),
        "log": os.path.join(REPO_ROOT, "data_logger", "measurements",
                            "p_joint_mit_test_log_P2.csv"),
        "friction": os.path.join(REPO_ROOT, "trajectory", "gen",
                                 "gen_friction_traj_P2.py"),
        "p2p": os.path.join(REPO_ROOT, "trajectory", "gen",
                            "gen_p2p_traj_P2.py"),
        "plot": os.path.join(REPO_ROOT, "draw", "make_pics",
                             "plot_p_joint_test.py"),
        "motor_id": 3,
        "joint_min": -170.0,
        "joint_max": +50.0,
        "torque_limit_nm": 10.56,
        "has_encoder_zero": True,
        # P2 关节范围不对称（-180~+60），脚本改用 --scale（向 0° 收缩，上限 1.0）
        "scale_flag": "--scale",
        "scale_range": (0.05, 1.00),
        "scale_tip": "向 0° 收缩：1.0 = 全幅 -114°~+30°（辨识区间，上限 1.0）",
        "p2p_mode": "hi_lo",
        # 软限位上界 +50（机械 +60），正向落点必须留在软限位内
        "p2p_range": (1.0, 49.0),
        "p2p_default": 30.0,
        # 软限位下界 -170（机械 -180）
        "p2p_lo_range": (-169.0, -1.0),
        "p2p_lo_default": -90.0,
        # P2 的 P2P 四段不等长：负向大行程 8 s，正向小行程 5 s
        "p2p_dur_default": 5.0,
        "p2p_dur_lo_default": 8.0,
    },
    # ------------------------------------------------------------------
    # Y1 / Y2：3040 直驱（减速比 101，motor_output_per_joint = 1.0），
    # 反馈取电机内部 MIT 帧，没有外挂编码器，因此 has_encoder_zero = False。
    # 力矩量程只有 ±3.3 Nm，80% 钳位 = 2.64 Nm。
    # ------------------------------------------------------------------
    "Y1": {
        "src": os.path.join(REPO_ROOT, "tools", "leg", "y_joint_mit_test_Y1.cpp"),
        "traj": os.path.join(REPO_ROOT, "data_logger", "trajectories",
                             "y_joint_trajectory_Y1.csv"),
        "log": os.path.join(REPO_ROOT, "data_logger", "measurements",
                            "y_joint_mit_test_log_Y1.csv"),
        "friction": os.path.join(REPO_ROOT, "trajectory", "gen",
                                 "gen_friction_traj_Y1.py"),
        "p2p": os.path.join(REPO_ROOT, "trajectory", "gen",
                            "gen_p2p_traj_Y1.py"),
        "plot": os.path.join(REPO_ROOT, "draw", "make_pics",
                             "plot_y_joint_test.py"),
        "motor_id": 1,
        "joint_min": -130.0,
        "joint_max": +130.0,
        "torque_limit_nm": 2.64,
        "has_encoder_zero": False,
        # gen_friction_traj_Y1.py 与 P1 同构：--amp，1.0 = ±60°（50% 幅度）
        "scale_flag": "--amp",
        "scale_range": (0.05, 1.00),
        "scale_tip": "角度缩放：1.0 = ±60°（50% 幅度辨识区间，上限 1.0）",
        # gen_p2p_traj_Y1.py 没有 --amp，只有 --pos-a / --pos-b / --dur-a / --dur-b
        "p2p_mode": "pos_ab",
        # 落点上限 = 软限位 130° - 15° = 115°（机械 ±180°）
        "p2p_range": (5.0, 115.0),
        "p2p_default": 72.0,
        "p2p_lo_range": None,
        "p2p_lo_default": None,
        "p2p_dur_default": 6.0,
        "p2p_dur_lo_default": None,
    },
    "Y2": {
        "src": os.path.join(REPO_ROOT, "tools", "leg", "y_joint_mit_test_Y2.cpp"),
        "traj": os.path.join(REPO_ROOT, "data_logger", "trajectories",
                             "y_joint_trajectory_Y2.csv"),
        "log": os.path.join(REPO_ROOT, "data_logger", "measurements",
                            "y_joint_mit_test_log_Y2.csv"),
        "friction": os.path.join(REPO_ROOT, "trajectory", "gen",
                                 "gen_friction_traj_Y2.py"),
        "p2p": os.path.join(REPO_ROOT, "trajectory", "gen",
                            "gen_p2p_traj_Y2.py"),
        "plot": os.path.join(REPO_ROOT, "draw", "make_pics",
                             "plot_y_joint_test.py"),
        "motor_id": 4,
        "joint_min": -130.0,
        "joint_max": +130.0,
        "torque_limit_nm": 2.64,
        "has_encoder_zero": False,
        # 1.0 = ±45°（Y2 软限位 ±130°/机械 ±180°；±45 为既有保守辨识幅度，保留）
        "scale_flag": "--amp",
        "scale_range": (0.05, 1.00),
        "scale_tip": "角度缩放：1.0 = ±45°（50% 幅度辨识区间，上限 1.0）",
        "p2p_mode": "pos_ab",
        # 落点上限 = 软限位 130° - 15° = 115°（机械 ±180°）
        "p2p_range": (5.0, 115.0),
        "p2p_default": 54.0,
        "p2p_lo_range": None,
        "p2p_lo_default": None,
        "p2p_dur_default": 5.0,
        "p2p_dur_lo_default": None,
    },
}

CURRENT_JOINT = "P1"

# 下面这些名字由 apply_joint_profile() 按当前档案重新赋值。
# 其余代码一律通过模块级名字访问，因此切换档案后自动生效。
SRC_CPP = JOINT_PROFILES["P1"]["src"]
TRAJ_PATH = JOINT_PROFILES["P1"]["traj"]
LOG_PATH = JOINT_PROFILES["P1"]["log"]
TOOL_FRICTION = JOINT_PROFILES["P1"]["friction"]
TOOL_P2P = JOINT_PROFILES["P1"]["p2p"]
TOOL_PLOT = JOINT_PROFILES["P1"]["plot"]
MAX_COMMAND_MOTOR_TORQUE_NM = JOINT_PROFILES["P1"]["torque_limit_nm"]
BUILD_DIR = os.path.join(REPO_ROOT, "build", "bin")
BIN_MIT = os.path.join(BUILD_DIR, "p_joint_mit_test_P1")

# 源码里 5 个前馈常数的行号区间（只用于在文档里告诉人「改这里」）。
# 由 apply_joint_profile() 按实际源码扫描后填入，不再写死。
FF_LINE_RANGE = (157, 161)


def apply_joint_profile(name):
    """切换当前关节档案，重新绑定全部模块级路径常量。

    返回该档案的 dict。名字非法时抛 ValueError。
    """
    global CURRENT_JOINT, SRC_CPP, TRAJ_PATH, LOG_PATH
    global TOOL_FRICTION, TOOL_P2P, TOOL_PLOT, BIN_MIT, FF_LINE_RANGE
    global MAX_COMMAND_MOTOR_TORQUE_NM
    if name not in JOINT_PROFILES:
        raise ValueError("未知关节档案：%r" % (name,))
    p = JOINT_PROFILES[name]
    CURRENT_JOINT = name
    SRC_CPP = p["src"]
    TRAJ_PATH = p["traj"]
    LOG_PATH = p["log"]
    TOOL_FRICTION = p["friction"]
    TOOL_P2P = p["p2p"]
    TOOL_PLOT = p["plot"]
    MAX_COMMAND_MOTOR_TORQUE_NM = p["torque_limit_nm"]
    BIN_MIT = os.path.join(BUILD_DIR,
                           os.path.splitext(os.path.basename(p["src"]))[0])
    FF_LINE_RANGE = _ff_line_range(SRC_CPP)
    return p


def _ff_line_range(path):
    """按实际源码扫描 5 个 ff_* 的行号，取首尾组成区间。

    源码里插入注释/常量都会让行号漂移，所以不能写死。
    扫描失败时退回 (0, 0)，界面会显示「—」而不是错误行号。
    """
    ln = source_line_numbers(path)
    got = [ln[n] for n in FF_NAMES if n in ln]
    return (min(got), max(got)) if len(got) == len(FF_NAMES) else (0, 0)


# ======================================================================
# 源码常量读取
# ======================================================================
_CONST_RE = re.compile(
    r"^\s*constexpr\s+double\s+(ff_[A-Za-z]+|kp_joint|kd_joint)\s*=\s*"
    r"([-+]?[0-9.]+(?:[eE][-+]?\d+)?)\s*;",
    re.MULTILINE)


def read_source_constants(path=None):
    """从当前关节档案的主程序源码读出 kp/kd 与 5 个前馈常数。

    只读不改。文件不存在或解析失败时返回空字典，UI 会给出黄色警告。
    """
    path = path or SRC_CPP
    out = {}
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError:
        return out
    for m in _CONST_RE.finditer(text):
        try:
            out[m.group(1)] = float(m.group(2))
        except ValueError:
            pass
    return out


def source_line_numbers(path=None):
    """返回 {常数名: 行号}，用于在文档里指明「改第几行」。"""
    path = path or SRC_CPP
    out = {}
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            for i, line in enumerate(f, 1):
                m = _CONST_RE.match(line)
                if m:
                    out[m.group(1)] = i
    except OSError:
        pass
    return out


# ======================================================================
# 源码常量写回
# ======================================================================
# 5 个前馈常数（顺序与源码 :148-152 一致）
FF_NAMES = ("ff_A", "ff_B", "ff_C", "ff_Fc", "ff_b")

# 小工具允许写入的常数及安全范围（防止手滑写成离谱值把关节搞坏）
WRITABLE_RANGES = {
    "kp_joint": (0.0, 600.0),
    "kd_joint": (0.0, 30.0),
    "ff_A": (-50.0, 50.0),
    "ff_B": (-50.0, 50.0),
    "ff_C": (-50.0, 50.0),
    "ff_Fc": (-100.0, 100.0),
    "ff_b": (-100.0, 100.0),
}


def _write_line_re(name):
    """只匹配「整行就是 constexpr double NAME = <字面量>;…」的单行声明。

    分组 pre/post 分别锁住数值字面量左边和右边的原文，替换时只动 val，
    缩进、对齐空格、行尾注释全部原样保留。
    """
    return re.compile(
        r"^(?P<pre>[ \t]*constexpr[ \t]+double[ \t]+" + re.escape(name)
        + r"[ \t]*=[ \t]*)(?P<val>[-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?)"
        r"(?P<post>[ \t]*;.*)$")


def _new_literal(value, old_literal):
    """生成新字面量：沿用原来的正号写法，并保证带小数点（仍是 double）。"""
    s = repr(float(value))
    if "." not in s and "e" not in s and "E" not in s:
        s += ".0"
    if s[0] in "+-":
        return s
    return ("+" + s) if old_literal.startswith("+") else s


def write_source_constants(updates, path=None):
    """把 {常数名: 新值} 精确写回 C++ 源码，返回 (ok, message)。

    任何一条不满足就整批拒绝，一个字节都不写：
      1. 名字必须在 WRITABLE_RANGES 内，值必须在范围内；
      2. 每个名字在文件里必须**恰好**有 1 处 constexpr 声明（0 处或 ≥2 处
         都拒绝 —— 宁可报错也不猜）；
      3. 只替换那个数值字面量，其余字符原样保留；
      4. 先写同目录临时文件再 os.replace 原子替换，写完回读校验。
    """
    if not updates:
        return False, "没有要写入的常数"

    for name in sorted(updates):
        if name not in WRITABLE_RANGES:
            return False, "不允许写入的常数：%s" % name
        lo, hi = WRITABLE_RANGES[name]
        try:
            v = float(updates[name])
        except (TypeError, ValueError):
            return False, "%s 的值不是数字：%r" % (name, updates[name])
        if not (v == v):
            return False, "%s 的值是 NaN" % name
        if not (lo <= v <= hi):
            return False, "%s = %.10g 超出允许范围 [%g, %g]" % (name, v, lo, hi)

    path = path or SRC_CPP
    try:
        with open(path, "r", encoding="utf-8", errors="replace", newline="") as f:
            lines = f.readlines()
    except OSError as exc:
        return False, "读取源码失败：%r" % (exc,)

    parsed = read_source_constants(path)

    plan = []   # [(行索引, 新行(不含换行), 常数名, 旧值, 新值)]
    for name in sorted(updates):
        rx = _write_line_re(name)
        hits = []
        for i, line in enumerate(lines):
            m = rx.match(line.rstrip("\r\n"))
            if m:
                hits.append((i, m))
        if len(hits) != 1:
            return False, ("%s 在源码里找到 %d 处 constexpr 声明，规定必须恰好 1 处，"
                           "已放弃写入（未改动任何内容）" % (name, len(hits)))
        i, m = hits[0]
        old_val = float(m.group("val"))
        if abs(parsed.get(name, float("nan")) - old_val) > 0:
            return False, ("%s 的字面量(%r)与解析值(%r)不一致，已放弃写入"
                           % (name, old_val, parsed.get(name)))
        new_val = float(updates[name])
        new_line = m.group("pre") + _new_literal(new_val, m.group("val")) + m.group("post")
        plan.append((i, new_line, name, old_val, new_val))

    for i, new_line, _, _, _ in plan:
        ending = "\r\n" if lines[i].endswith("\r\n") else "\n"
        lines[i] = new_line + ending

    tmp = None
    try:
        st = os.stat(path)
        fd, tmp = tempfile.mkstemp(prefix=".srcwrite_", suffix=".tmp",
                                   dir=os.path.dirname(os.path.abspath(path)))
        with os.fdopen(fd, "w", encoding="utf-8", newline="") as f:
            f.write("".join(lines))
        os.chmod(tmp, st.st_mode & 0o7777)
        os.replace(tmp, path)
        tmp = None
    except OSError as exc:
        return False, "写入源码失败：%r" % (exc,)
    finally:
        if tmp is not None:
            try:
                os.remove(tmp)
            except OSError:
                pass

    after = read_source_constants(path)
    bad = [name for _, _, name, _, new_val in plan
           if not (abs(after.get(name, float("nan")) - new_val)
                   <= 1e-12 * max(1.0, abs(new_val)))]
    if bad:
        return False, "写入后回读校验失败（文件可能处于半改状态，请立刻检查）：%s" % ", ".join(bad)

    return True, "；".join("%s: %.12g → %.12g" % (name, old, new)
                           for _, _, name, old, new in plan)


# ======================================================================
# 参数文档解析（params/joint/*.md）
# ======================================================================
# 「测定结果」表格里的行：| ff_A | +0.1428113156 | Nm | 重力 cos 分量 |
_DOC_FF_ROW_RE = re.compile(
    r"^\s*\|\s*(ff_[A-Za-z]+)\s*\|\s*"
    r"([-+]?(?:\d+\.\d*|\.\d+|\d+)(?:[eE][-+]?\d+)?)\s*\|",
    re.MULTILINE)
_DOC_CHAN_RE = re.compile(
    r"通道\s*/\s*电机\s*ID\s*[：:]\s*`?\s*([A-Za-z0-9_]+)\s*`?\s*/"
    r"\s*`?\s*(\d+)\s*`?")
_DOC_KP_RE = re.compile(r"\bkp\s*=\s*([-+]?(?:\d+\.\d*|\.\d+|\d+))")
_DOC_KD_RE = re.compile(r"\bkd\s*=\s*([-+]?(?:\d+\.\d*|\.\d+|\d+))")
_DOC_TIME_RE = re.compile(r"测定时间\s*[：:]\s*(.+?)\s*$", re.MULTILINE)


def parse_param_doc(path):
    """从参数文档里取出 5 个前馈常数与附带的元信息。

    返回 (constants, meta)：

    - `constants` 只在**完整**解析出 5 个常数时才非空；
      解析不全时返回 `{}`，绝不返回「半个」结果去写源码。
    - `meta` 键：`source` / `can` / `motor_id` / `kp` / `kd` / `time` /
      `note` / `missing` / `warn`

    取值优先级：文档里那段 `constexpr` 代码块（全精度）→ 「测定结果」表格
    （只有 10 位小数，精度略低）。两种来源都在时会交叉比对，
    差异超过 1e-6 记进 `meta["warn"]`（表格被人手改过时会触发）。
    """
    meta = {"source": None, "can": None, "motor_id": None, "kp": None,
            "kd": None, "time": None, "note": "", "missing": [], "warn": []}
    try:
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            text = f.read()
    except OSError as exc:
        meta["note"] = "读取失败：%r" % (exc,)
        return {}, meta

    # 1) constexpr 代码块（全精度）
    block = {}
    for m in _CONST_RE.finditer(text):
        name = m.group(1)
        if name in FF_NAMES:
            try:
                block[name] = float(m.group(2))
            except ValueError:
                pass

    # 2) 「测定结果」表格
    table = {}
    for m in _DOC_FF_ROW_RE.finditer(text):
        name = m.group(1)
        if name in FF_NAMES:
            try:
                table[name] = float(m.group(2))
            except ValueError:
                pass

    picked = None
    if len(block) == len(FF_NAMES):
        picked, meta["source"] = block, "constexpr 代码块"
    elif len(table) == len(FF_NAMES):
        picked, meta["source"] = table, "测定结果表格"
    else:
        meta["missing"] = [n for n in FF_NAMES
                           if n not in block and n not in table]
        meta["note"] = ("文档里没有完整的 5 个常数"
                        "（`constexpr` 代码块 %d/5，结果表格 %d/5）"
                        % (len(block), len(table)))
        return {}, meta

    # 交叉校验：两种来源都在时比一比
    if len(block) == len(FF_NAMES) and len(table) == len(FF_NAMES):
        for n in FF_NAMES:
            if abs(block[n] - table[n]) > 1e-6:
                meta["warn"].append(
                    "%s：代码块 %+.12g 与表格 %+.12g 不一致"
                    % (n, block[n], table[n]))

    m = _DOC_CHAN_RE.search(text)
    if m:
        meta["can"] = m.group(1)
        try:
            meta["motor_id"] = int(m.group(2))
        except ValueError:
            pass
    m = _DOC_KP_RE.search(text)
    if m:
        meta["kp"] = float(m.group(1))
    m = _DOC_KD_RE.search(text)
    if m:
        meta["kd"] = float(m.group(1))
    m = _DOC_TIME_RE.search(text)
    if m:
        meta["time"] = m.group(1)

    return dict(picked), meta


# ======================================================================
# 轨迹文件分析
# ======================================================================
class _VelocityPlateau(object):
    """流式统计「最长的一段常值非零速度」。

    辨识轨迹靠常值速度平台分离库仑项，点到点五次多项式轨迹速度处处不同，
    因此这个值能可靠区分两种轨迹（实测：辨识 1707 样点 / p2p 1 样点）。
    """

    def __init__(self):
        self._prev = None
        self._run = 0
        self.best = 0

    def feed(self, v):
        if self._prev is not None and v == self._prev and abs(v) > 1e-9:
            self._run += 1
        else:
            if self._run > self.best:
                self.best = self._run
            self._run = 1 if abs(v) > 1e-9 else 0
        self._prev = v

    def flush(self):
        if self._run > self.best:
            self.best = self._run
        return self.best


def analyze_trajectory(path):
    """读轨迹 csv，返回界面要显示的摘要。失败返回 {'error': ...}。"""
    if not os.path.isfile(path):
        return {"error": "轨迹文件不存在：%s" % path}
    try:
        with open(path, "r", encoding="utf-8", errors="replace", newline="") as f:
            rd = csv.DictReader(f)
            need = ("time_s", "target_pos_rad", "target_vel_rad_s", "target_torque_nm")
            for k in need:
                if k not in (rd.fieldnames or []):
                    return {"error": "轨迹缺少列 %s（现有列：%s）"
                                     % (k, ",".join(rd.fieldnames or []))}
            n = 0
            t_last = 0.0
            n_zero = 0
            plateau = _VelocityPlateau()   # 最长常值速度段（辨识轨迹的判据）
            pmin = pmax = vmin = vmax = tmin = tmax = None
            for row in rd:
                try:
                    t = float(row["time_s"])
                    p = float(row["target_pos_rad"])
                    v = float(row["target_vel_rad_s"])
                    q = float(row["target_torque_nm"])
                except (TypeError, ValueError):
                    return {"error": "轨迹第 %d 行有非数值" % (n + 2)}
                n += 1
                t_last = t
                if abs(v) < 1e-9:
                    n_zero += 1
                plateau.feed(v)
                pmin = p if pmin is None else min(pmin, p)
                pmax = p if pmax is None else max(pmax, p)
                vmin = v if vmin is None else min(vmin, v)
                vmax = v if vmax is None else max(vmax, v)
                tmin = q if tmin is None else min(tmin, q)
                tmax = q if tmax is None else max(tmax, q)
    except OSError as exc:
        return {"error": "读轨迹失败：%s" % exc}
    if n < 2:
        return {"error": "轨迹样点不足（%d）" % n}
    return {
        "samples": n,
        "duration_s": t_last,
        "dt_ms": t_last / (n - 1) * 1000.0,
        "pos_deg": (pmin * DEG, pmax * DEG),
        "vel": (vmin, vmax),
        "torque": (tmin, tmax),
        "zero_frac": n_zero / float(n),
        "plateau_samples": plateau.flush(),
        "mtime": datetime.datetime.fromtimestamp(os.path.getmtime(path)),
    }


def analyze_log(path):
    """读实机日志的行数与时长，用于归档前确认没跑空。

    同时统计常值速度平台，用于判断这份日志是不是「辨识轨迹」跑出来的
    （p2p 对照组日志速度处处在变，平台长度为 1）。
    """
    if not os.path.isfile(path):
        return {"error": "日志不存在：%s" % path}
    try:
        with open(path, "r", encoding="utf-8", errors="replace", newline="") as f:
            rd = csv.reader(f)
            header = next(rd, None)
            if not header:
                return {"error": "日志为空"}
            vi = (header.index("target_joint_vel_rad_s")
                  if "target_joint_vel_rad_s" in header else None)
            plateau = _VelocityPlateau()
            n = 1
            n_zero = 0
            last_t = 0.0
            for row in rd:
                n += 1
                if not row:
                    continue
                try:
                    last_t = float(row[0])
                except ValueError:
                    pass
                if vi is not None and vi < len(row):
                    try:
                        v = float(row[vi])
                    except ValueError:
                        continue
                    if abs(v) < 1e-9:
                        n_zero += 1
                    plateau.feed(v)
    except OSError as exc:
        return {"error": "读日志失败：%s" % exc}
    return {
        "columns": len(header),
        "samples": n,
        "duration_s": last_t,
        "zero_frac": n_zero / float(max(n - 1, 1)),
        "plateau_samples": plateau.flush(),
        "has_ff_column": "feedforward_joint_cmd_nm" in header,
        "mtime": datetime.datetime.fromtimestamp(os.path.getmtime(path)),
    }


def looks_like_identify(info):
    """粗判一份轨迹/日志是不是「辨识轨迹」跑出来的。

    辨识轨迹由 trajectory/gen/gen_friction_traj.py 生成：含大量常值速度驻留平台与
    零速驻留；对照组轨迹由 trajectory/gen/gen_p2p_traj.py 生成：五次多项式，速度
    处处不同。两者特征差别极大，用「最长常值速度段 + 零速占比」就够区分。
    """
    if not info or "error" in info:
        return False
    return (info.get("plateau_samples", 0) >= 200
            and info.get("zero_frac", 0.0) >= 0.05)


# ======================================================================
# 参数库（params/joint/joint_ff_db.json）
# ======================================================================
def param_key(can, motor_id):
    return "%s_id%d" % (can, int(motor_id))


def load_param_db():
    try:
        with open(PARAM_DB, "r", encoding="utf-8") as f:
            data = json.load(f)
        if isinstance(data, dict):
            return data
    except (OSError, ValueError):
        pass
    return {}


def save_param_db(db):
    os.makedirs(os.path.dirname(PARAM_DB), exist_ok=True)
    with open(PARAM_DB, "w", encoding="utf-8") as f:
        json.dump(db, f, indent=2, ensure_ascii=False)


def cpp_snippet(const):
    """生成可直接粘贴进主程序源码（5 个 ff_* 声明处）的代码块。"""
    names = (("ff_A", "重力 cos 分量 (Nm)"),
             ("ff_B", "重力 sin 分量 (Nm)"),
             ("ff_C", "重力常数分量 (Nm)"),
             ("ff_Fc", "库仑摩擦 (Nm)"),
             ("ff_b", "粘滞阻尼 (Nm·s/rad)"))
    lines = []
    for k, desc in names:
        v = const.get(k)
        if v is None:
            continue
        sign = "+" if v >= 0 else "-"
        lines.append("    constexpr double %-6s= %s%.16g;  // %s"
                     % (k, sign, abs(v) if v != 0 else 0.0, desc))
    return "\n".join(lines)


# ======================================================================
# 图形界面
# ======================================================================
def build_ui():  # 延迟导入 Qt，--self-test 时不依赖显示环境
    from PyQt5 import QtCore, QtGui, QtWidgets

    class ProcessRunner(QtCore.QObject):
        """包一层 QProcess：流式回显 + 支持自动应答 stdin。"""

        output = QtCore.pyqtSignal(str)
        finished = QtCore.pyqtSignal(int, str)

        def __init__(self, parent=None):
            super().__init__(parent)
            self.proc = QtCore.QProcess(self)
            self.proc.setProcessChannelMode(QtCore.QProcess.MergedChannels)
            self.proc.setWorkingDirectory(REPO_ROOT)
            self.proc.readyReadStandardOutput.connect(self._drain)
            self.proc.finished.connect(self._on_finished)
            self._buf = ""
            self._answers = []       # [(marker, reply_text, label)]
            self._answered = set()
            self._on_prompt = None   # 回调：遇到需要人工决策的提示
            self._tail = []

        def busy(self):
            return self.proc.state() != QtCore.QProcess.NotRunning

        def start(self, program, args, answers=None, on_prompt=None):
            self._buf = ""
            self._answered = set()
            self._answers = list(answers or [])
            self._on_prompt = on_prompt
            self._tail = []
            self.output.emit("$ %s %s\n" % (program, " ".join(args)))
            self.proc.start(program, args)

        def send(self, text):
            self.output.emit("» stdin: %r\n" % text)
            self.proc.write((text + "\n").encode())

        def interrupt(self):
            """等价于终端 Ctrl+C。主程序装了 SIGINT 处理器，
            会补发停止帧再退出，比直接 kill 安全。"""
            if not self.busy():
                return False
            self.output.emit("» 发送 SIGINT（程序将发停止帧后退出）\n")
            self.proc.terminate()
            return True

        def _drain(self):
            data = bytes(self.proc.readAllStandardOutput()).decode("utf-8", "replace")
            if not data:
                return
            self._tail.append(data)
            if len(self._tail) > 400:
                self._tail = self._tail[-200:]
            self.output.emit(data)
            self._buf += data
            self._scan_prompts()

        def _scan_prompts(self):
            for marker, reply, label in self._answers:
                if marker in self._buf and marker not in self._answered:
                    self._answered.add(marker)
                    if reply is None:
                        # 需要人工决策：交给 UI 弹框
                        if self._on_prompt:
                            self._on_prompt(label, marker)
                    else:
                        self.send(reply)
            if "请清错后重试" in self._buf and "CLEAR_PROMPT" not in self._answered:
                self._answered.add("CLEAR_PROMPT")
                if self._on_prompt:
                    self._on_prompt("驱动器报错，是否发送 0x0B 清错？", "CLEAR")

        def _on_finished(self, code, status):
            tail = "".join(self._tail)[-4000:]
            self.finished.emit(code, tail)

    class MainWindow(QtWidgets.QMainWindow):
        def __init__(self):
            super().__init__()
            self.setWindowTitle("关节前馈力辨识流程")
            self.resize(1180, 860)
            self.runner = ProcessRunner(self)
            self.runner.output.connect(self.append_log)
            self.runner.finished.connect(self._on_proc_finished)
            self._pending = None        # 当前进程跑完后要做的动作
            self._last_json = None
            # 启动时强制回到 P1 档案，避免上一轮切到 P2 后残留的模块级路径
            apply_joint_profile(CURRENT_JOINT)
            self._build()
            self._adapt_widgets_to_profile(JOINT_PROFILES[CURRENT_JOINT])
            self.refresh_source()
            self.refresh_traj()
            self.refresh_db()

        # ---------------- 布局 ----------------
        def _build(self):
            central = QtWidgets.QWidget()
            self.setCentralWidget(central)
            outer = QtWidgets.QVBoxLayout(central)

            outer.addWidget(self._build_target_box())
            outer.addWidget(self._build_source_tool_box())
            outer.addWidget(self._build_steps_box(), 0)
            outer.addWidget(self._build_result_box(), 1)
            outer.addWidget(self._build_log_box(), 2)
            self.statusBar().showMessage("就绪")

        def _build_target_box(self):
            box = QtWidgets.QGroupBox("测量对象")
            lay = QtWidgets.QGridLayout(box)

            lay.addWidget(QtWidgets.QLabel("CAN 通道"), 0, 0)
            self.cmb_can = QtWidgets.QComboBox()
            self.cmb_can.addItems(["can%d" % i for i in range(6)])
            lay.addWidget(self.cmb_can, 0, 1)

            lay.addWidget(QtWidgets.QLabel("电机 ID"), 0, 2)
            self.spin_id = QtWidgets.QSpinBox()
            self.spin_id.setRange(1, 127)
            self.spin_id.setValue(2)
            lay.addWidget(self.spin_id, 0, 3)

            lay.addWidget(QtWidgets.QLabel("关节备注"), 0, 4)
            self.edt_label = QtWidgets.QLineEdit("P1")
            self.edt_label.setPlaceholderText("例如 P1 / 左膝 / 右肩，仅用于存档命名")
            lay.addWidget(self.edt_label, 0, 5)

            lay.addWidget(QtWidgets.QLabel("关节档案"), 1, 0)
            hb_j = QtWidgets.QHBoxLayout()
            hb_j.setContentsMargins(0, 0, 0, 0)
            hb_j.setSpacing(8)
            self.rad_joint = {}
            grp_joint = QtWidgets.QButtonGroup(self)
            for nm in JOINT_PROFILES:
                pf = JOINT_PROFILES[nm]
                if pf["has_encoder_zero"]:
                    fb = "关节端编码器闭环"
                else:
                    fb = "直驱，读电机内部 MIT 帧"
                tip = ("%s 关节：电机 ID %d，软限位 %+.0f°~%+.0f°，%s，\n"
                       "角度参数 %s，发送力矩上限 ±%.2f Nm，\n"
                       "画图脚本 %s"
                       % (nm, pf["motor_id"], pf["joint_min"], pf["joint_max"],
                          fb, pf["scale_flag"], pf["torque_limit_nm"],
                          os.path.basename(pf["plot"])))
                if nm == "Y1":
                    sep = QtWidgets.QFrame()
                    sep.setFrameShape(QtWidgets.QFrame.VLine)
                    sep.setFrameShadow(QtWidgets.QFrame.Sunken)
                    hb_j.addWidget(sep)
                rb = QtWidgets.QRadioButton(nm)
                rb.setToolTip(tip)
                rb.setChecked(nm == CURRENT_JOINT)
                grp_joint.addButton(rb)
                self.rad_joint[nm] = rb
                hb_j.addWidget(rb)
            grp_joint.buttonClicked.connect(
                lambda _b: self.on_joint_switch())
            lay.addLayout(hb_j, 1, 1, 1, 2)

            lay.addWidget(QtWidgets.QLabel("当前源码前馈"), 1, 3)
            self.lbl_ffsrc = QtWidgets.QLabel("—")
            self.lbl_ffsrc.setStyleSheet("font-family:monospace;")
            self.lbl_ffsrc.setWordWrap(True)
            lay.addWidget(self.lbl_ffsrc, 1, 4, 1, 2)

            lay.addWidget(QtWidgets.QLabel("kp / kd"), 2, 0)
            self.lbl_kpkd = QtWidgets.QLabel("—")
            self.lbl_kpkd.setStyleSheet("font-family:monospace;")
            lay.addWidget(self.lbl_kpkd, 2, 1, 1, 5)

            # 编码器 BUS 地址：换腿标定时不同腿的地址不同，用 --addr 运行时覆盖，
            # 不必改源码重编译。Y 关节直驱无外挂编码器，该控件禁用。
            lay.addWidget(QtWidgets.QLabel("编码器地址"), 3, 0)
            self.spin_addr = QtWidgets.QSpinBox()
            self.spin_addr.setRange(0, 31)
            self.spin_addr.setValue(ENCODER_ADDR_DEFAULT)
            self.spin_addr.setToolTip(
                "外挂编码器的 RS485 BUS 地址（0~31，出厂默认 31 = 0x1F）。\n"
                "换腿标定时按需修改，启动程序时以 --addr 传入，\n"
                "不需要改源码，也不需要重新编译。")
            lay.addWidget(self.spin_addr, 3, 1)
            self.lbl_addr_hint = QtWidgets.QLabel(
                "串口 %s，0~31（默认 31）" % ENCODER_DEVICE)
            self.lbl_addr_hint.setStyleSheet("color:#7f8c8d;")
            self.lbl_addr_hint.setWordWrap(True)
            lay.addWidget(self.lbl_addr_hint, 3, 2, 1, 4)

            self.btn_estop = QtWidgets.QPushButton("急停 / 中断")
            self.btn_estop.setToolTip(
                "向当前进程发 SIGINT（等同 Ctrl+C）。\n"
                "主程序收到 SIGINT 后会补发停止帧并退出。\n"
                "仅在实机运行期间可用。")
            self.btn_estop.setStyleSheet(
                "QPushButton{background:#c0392b;color:white;font-weight:bold;"
                "padding:8px 16px;border-radius:4px;}"
                "QPushButton:disabled{background:#95a5a6;}")
            self.btn_estop.clicked.connect(self.on_estop)
            self.btn_estop.setEnabled(False)
            lay.addWidget(self.btn_estop, 0, 6)

            btn_refresh = QtWidgets.QPushButton("刷新状态")
            btn_refresh.clicked.connect(self.refresh_all)
            lay.addWidget(btn_refresh, 1, 6)

            lay.setColumnStretch(5, 1)
            return box

        def _build_source_tool_box(self):
            box = QtWidgets.QGroupBox("源码参数小工具")
            box.setToolTip(
                "改 kp_joint / kd_joint、把 5 个前馈常数清零或从参数库恢复，然后点「编译」。\n"
                "三个写入按钮必须先勾选右边的复选框才可点。")
            lay = QtWidgets.QGridLayout(box)
            lay.setContentsMargins(8, 2, 8, 2)
            lay.setHorizontalSpacing(6)
            lay.setVerticalSpacing(3)
            self._bin_state = "—"

            self.spin_kp = QtWidgets.QDoubleSpinBox()
            self.spin_kp.setRange(*WRITABLE_RANGES["kp_joint"])
            self.spin_kp.setDecimals(1)
            self.spin_kp.setSingleStep(10.0)
            self.spin_kp.setPrefix("kp ")
            self.spin_kp.setSuffix(" Nm/rad")
            self.spin_kp.setToolTip(
                "关节端外环 kp_joint，源码 :120。范围 %g~%g。\n"
                "改完必须点「编译」，否则实机跑的还是旧二进制。"
                % WRITABLE_RANGES["kp_joint"])
            lay.addWidget(self.spin_kp, 0, 0)

            self.spin_kd = QtWidgets.QDoubleSpinBox()
            self.spin_kd.setRange(*WRITABLE_RANGES["kd_joint"])
            self.spin_kd.setDecimals(1)
            self.spin_kd.setSingleStep(1.0)
            self.spin_kd.setPrefix("kd ")
            self.spin_kd.setSuffix(" Nm·s/rad")
            self.spin_kd.setToolTip(
                "关节端外环 kd_joint，源码 :121。范围 %g~%g。\n"
                "改完必须点「编译」，否则实机跑的还是旧二进制。"
                % WRITABLE_RANGES["kd_joint"])
            lay.addWidget(self.spin_kd, 0, 1)

            self.btn_write_kpkd = QtWidgets.QPushButton("写入 kp / kd")
            self.btn_write_kpkd.setToolTip(
                "把左边两个值精确写回 %s。\n"
                "写入前会弹确认框显示「改前 → 改后」。"
                % os.path.relpath(SRC_CPP, REPO_ROOT))
            self.btn_write_kpkd.clicked.connect(self.write_kpkd)
            lay.addWidget(self.btn_write_kpkd, 0, 2)

            self.btn_zero_ff = QtWidgets.QPushButton("前馈常数清零")
            self.btn_zero_ff.setToolTip(
                "把 ff_A / ff_B / ff_C / ff_Fc / ff_b 全部写成 0（源码 :148-152）。\n"
                "辨识时前馈必须为 0，否则测出来的常数会把自己的补偿算进物理量里。\n"
                "测完记得从参数库恢复真值。")
            self.btn_zero_ff.clicked.connect(self.zero_ff_constants)
            lay.addWidget(self.btn_zero_ff, 0, 3)

            self.btn_restore_ff = QtWidgets.QPushButton("恢复前馈")
            self.btn_restore_ff.setToolTip(
                "按当前「通道 + ID」从 params/joint/joint_ff_db.json 取出\n"
                "已存档的 5 个常数写回源码。参数库里没这个关节时会提示。")
            self.btn_restore_ff.clicked.connect(self.restore_ff_constants)
            lay.addWidget(self.btn_restore_ff, 0, 4)

            self.btn_build = QtWidgets.QPushButton("编译")
            self.btn_build.setToolTip(
                "cmake --build build -j\n"
                "源码改完必须重编，否则当前关节的 build/ 可执行文件还是旧的。\n"
                "不会碰硬件，也不会上机。")
            self.btn_build.setStyleSheet("QPushButton{font-weight:bold;}")
            self.btn_build.clicked.connect(self.run_build)
            lay.addWidget(self.btn_build, 0, 5)

            self.chk_arm_source = QtWidgets.QCheckBox("允许改源码")
            self.chk_arm_source.setToolTip(
                "勾选后「写入 kp / kd」「前馈常数清零」「恢复前馈」三个按钮才可点。\n"
                "每次写入结束会自动取消勾选。\n"
                "注意：%s 未纳入 git 版本控制，改坏了 git 恢复不了。"
                % os.path.relpath(SRC_CPP, REPO_ROOT))
            self.chk_arm_source.toggled.connect(self._sync_source_buttons)
            lay.addWidget(self.chk_arm_source, 1, 0, 1, 2)

            self.lbl_src_state = QtWidgets.QLabel("—")
            self.lbl_src_state.setStyleSheet("color:#7f8c8d;")
            lay.addWidget(self.lbl_src_state, 1, 2, 1, 2)

            self.btn_from_doc = QtWidgets.QPushButton("从文档写入")
            self.btn_from_doc.setToolTip(
                "打开参数文档目录，选一份 params/joint/*.md，\n"
                "读出里面的 5 个前馈常数并写回源码（不写 kp / kd）。\n"
                "写入后需要手动点「编译」才会生成新二进制。")
            self.btn_from_doc.clicked.connect(self.load_ff_from_doc)
            lay.addWidget(self.btn_from_doc, 1, 4, 1, 2)

            lay.setColumnStretch(5, 1)
            self._sync_source_buttons()
            return box

        def _sync_source_buttons(self):
            armed = self.chk_arm_source.isChecked()
            for b in (self.btn_write_kpkd, self.btn_zero_ff,
                      self.btn_restore_ff, self.btn_from_doc):
                b.setEnabled(armed)
            self._update_src_label()

        def _update_src_label(self):
            armed = self.chk_arm_source.isChecked()
            self.lbl_src_state.setText(
                ("已武装 ｜ " if armed else "未武装，写入已锁定 ｜ ")
                + getattr(self, "_bin_state", "—"))

        def _build_steps_box(self):
            box = QtWidgets.QGroupBox("测量流程（按顺序执行）")
            lay = QtWidgets.QGridLayout(box)

            def row(r, no, title, desc, buttons):
                lab = QtWidgets.QLabel("<b>%s</b> %s" % (no, title))
                lab.setTextFormat(QtCore.Qt.RichText)
                lab.setToolTip(desc)
                lab.setCursor(QtCore.Qt.WhatsThisCursor)
                lay.addWidget(lab, r, 0)
                hb = QtWidgets.QHBoxLayout()
                for text, slot, tip, primary in buttons:
                    b = QtWidgets.QPushButton(text)
                    b.setToolTip(tip)
                    b.setMinimumWidth(112)
                    if primary:
                        b.setStyleSheet("QPushButton{font-weight:bold;}")
                    b.clicked.connect(slot)
                    hb.addWidget(b)
                lay.addLayout(hb, r, 1)
                return lab

            # ---- 步骤 1
            hb1 = QtWidgets.QHBoxLayout()
            self.spin_amp = QtWidgets.QDoubleSpinBox()
            self.spin_amp.setRange(0.05, 1.10)
            self.spin_amp.setSingleStep(0.05)
            self.spin_amp.setValue(1.0)
            self.spin_amp.setToolTip("角度缩放：1.0 = ±72°，1.10 = ±79.2°（上限）")
            self.spin_speed = QtWidgets.QDoubleSpinBox()
            self.spin_speed.setRange(0.05, 1.20)
            self.spin_speed.setSingleStep(0.05)
            self.spin_speed.setValue(1.0)
            self.spin_speed.setToolTip("速度/加速度缩放，1.0 = 与现有轨迹相当")
            # 标签文字随档案变化（P1 是 amp，P2 是 scale），故存引用
            self.lbl_amp_name = QtWidgets.QLabel("amp")
            hb1.addWidget(self.lbl_amp_name)
            hb1.addWidget(self.spin_amp)
            hb1.addWidget(QtWidgets.QLabel("speed"))
            hb1.addWidget(self.spin_speed)
            lay.addLayout(hb1, 0, 2)

            row(0, "①", "生成辨识轨迹",
                "gen_friction_traj_<关节>.py，阶梯驻留 + 双向到访 + 粘滞辨识，"
                "输出到主程序固定读取的 p_joint_trajectory_<关节>.csv",
                [("离线校验", lambda: self.run_friction(check=True),
                  "只校验不写文件（--check）", False),
                 ("生成轨迹", lambda: self.run_friction(check=False),
                  "生成并覆盖该关节的 p_joint_trajectory_<关节>.csv", True)])

            # ---- 步骤 2
            row(1, "②", "跑辨识轨迹（实机）",
                "解抱闸动电机。必须先离线校验，再实机运行；实机需手工键入 RUN",
                [("离线校验", lambda: self.run_mit(execute=False, tag="identify"),
                  "不加 --execute：不打开串口/CAN、不标零、不运动", False),
                 ("实机运行", lambda: self.run_mit(execute=True, tag="identify"),
                  "会解抱闸动电机，需二次确认", True)])

            # ---- 步骤 3
            row(2, "③", "参数计算",
                "trajectory/gen/compute_feedforward.py，读刚跑完的日志，联合拟合出 5 个常数",
                [("开始计算", self.run_compute,
                  "只读日志做拟合，不碰硬件", True)])

            # ---- 步骤 4
            row(3, "④", "写入参数文档",
                "按「通道+ID」存进参数库，并生成一份可粘贴的 Markdown 记录；"
                "落盘源码请用上方「源码参数小工具」",
                [("写入文档", self.run_write_doc,
                  "写 params/joint/joint_ff_db.json 与 params/joint/*.md", True)])

            # ---- 步骤 5
            hb5 = QtWidgets.QHBoxLayout()
            self.spin_p2p_amp = QtWidgets.QDoubleSpinBox()
            self.spin_p2p_amp.setRange(5.0, 80.0)
            self.spin_p2p_amp.setValue(60.0)
            self.spin_p2p_amp.setSuffix(" °")
            self.lbl_p2p_amp_name = QtWidgets.QLabel("幅度")
            # P2 的对照轨迹非对称（0→+30→0→-90→0），需要额外的下落点输入
            self.lbl_p2p_lo = QtWidgets.QLabel("下落点")
            self.spin_p2p_lo = QtWidgets.QDoubleSpinBox()
            self.spin_p2p_lo.setRange(-179.0, -1.0)
            self.spin_p2p_lo.setValue(-90.0)
            self.spin_p2p_lo.setSuffix(" °")
            self.spin_p2p_lo.setToolTip(
                "仅 P2 使用：0° → 上落点 → 0° → 下落点 → 0° 的第三段目标角度")
            self.spin_p2p_dur = QtWidgets.QDoubleSpinBox()
            self.spin_p2p_dur.setRange(1.0, 30.0)
            self.spin_p2p_dur.setValue(5.0)
            self.spin_p2p_dur.setSuffix(" s")
            # 仅 P2 使用：负向大行程段的独立时长（P2 四段为 8/8/5/5）
            self.lbl_p2p_dur_lo = QtWidgets.QLabel("负向段")
            self.spin_p2p_dur_lo = QtWidgets.QDoubleSpinBox()
            self.spin_p2p_dur_lo.setRange(1.0, 30.0)
            self.spin_p2p_dur_lo.setValue(8.0)
            self.spin_p2p_dur_lo.setSuffix(" s")
            self.spin_p2p_dur_lo.setToolTip(
                "仅 P2 使用：0°→下落点→0° 这两段的时长，正向两段仍用「每段」")
            # 周期数：单周期是一个完整来回（首末回到 mid 且 vel=0），
            # 多周期直接把这个来回连续重复，接缝处天然 C2 连续
            self.lbl_p2p_cycles = QtWidgets.QLabel("周期数")
            self.spin_p2p_cycles = QtWidgets.QSpinBox()
            self.spin_p2p_cycles.setRange(1, 20)
            self.spin_p2p_cycles.setValue(1)
            self.spin_p2p_cycles.setSuffix(" 周期")
            self.spin_p2p_cycles.setToolTip(
                "连续重复同一组对照轨迹的遍数，默认 1（与旧行为一致）。\n"
                "单周期时长：P1 20 s / P2 26 s / Y1 24 s / Y2 20 s，"
                "20 周期最长约 520 s。")
            hb5.addWidget(self.lbl_p2p_amp_name)
            hb5.addWidget(self.spin_p2p_amp)
            hb5.addWidget(self.lbl_p2p_lo)
            hb5.addWidget(self.spin_p2p_lo)
            hb5.addWidget(self.lbl_p2p_dur_lo)
            hb5.addWidget(self.spin_p2p_dur_lo)
            hb5.addWidget(QtWidgets.QLabel("每段"))
            hb5.addWidget(self.spin_p2p_dur)
            hb5.addWidget(self.lbl_p2p_cycles)
            hb5.addWidget(self.spin_p2p_cycles)
            lay.addLayout(hb5, 4, 2)
            # 默认档案是 P1（对称），P2 独有的控件先藏起来
            for w in (self.spin_p2p_lo, self.lbl_p2p_lo,
                      self.spin_p2p_dur_lo, self.lbl_p2p_dur_lo):
                w.setVisible(False)

            row(4, "⑤", "生成对照组轨迹",
                "gen_p2p_traj_<关节>.py，五次多项式点到点。P1 对称 "
                "0→+A→0→−A→0，四段等长；P2 非对称 0→lo→0→hi→0，"
                "负向 8 s、正向 5 s。用于验证前馈参数是否真的减小跟踪误差",
                [("离线校验", lambda: self.run_p2p(check=True),
                  "只校验不写文件（--check）", False),
                 ("生成轨迹", lambda: self.run_p2p(check=False),
                  "生成并覆盖该关节的 p_joint_trajectory_<关节>.csv", True)])

            # ---- 步骤 6
            row(5, "⑥", "跑对照组（实机）",
                "同一套轨迹跑两次做 A/B：先在源码里把 5 个常数改成 0，"
                "再改回真值，各跑一次对比",
                [("离线校验", lambda: self.run_mit(execute=False, tag="ab"),
                  "不加 --execute：不碰硬件", False),
                 ("实机运行", lambda: self.run_mit(execute=True, tag="ab"),
                  "会解抱闸动电机，需二次确认", True)])

            for r in range(6):
                lay.setRowMinimumHeight(r, 28)
            lay.setColumnStretch(0, 3)
            lay.setColumnStretch(1, 0)
            lay.setColumnStretch(2, 0)

            extra = QtWidgets.QHBoxLayout()
            self.btn_plot = QtWidgets.QPushButton("出图（最新日志）")
            self.btn_plot.clicked.connect(self.run_plot)
            self.btn_plot.setToolTip(
                "%s，输出 PNG 到 draw/pics/" % os.path.basename(TOOL_PLOT))
            extra.addWidget(self.btn_plot)

            self.btn_open_archive = QtWidgets.QPushButton("打开归档目录")
            self.btn_open_archive.clicked.connect(self.open_archive_dir)
            extra.addWidget(self.btn_open_archive)

            self.btn_open_docs = QtWidgets.QPushButton("打开参数文档目录")
            self.btn_open_docs.clicked.connect(self.open_doc_dir)
            extra.addWidget(self.btn_open_docs)

            extra.addStretch(1)
            lay.addLayout(extra, 6, 0, 1, 3)
            return box

        def _build_result_box(self):
            box = QtWidgets.QGroupBox("结果")
            lay = QtWidgets.QVBoxLayout(box)
            split = QtWidgets.QSplitter(QtCore.Qt.Vertical)

            self.txt_result = QtWidgets.QPlainTextEdit()
            self.txt_result.setReadOnly(True)
            self.txt_result.setPlaceholderText(
                "步骤 ① 之后这里显示轨迹摘要；步骤 ③ 之后显示拟合出的 5 个常数")
            f = QtGui.QFont("monospace")
            f.setStyleHint(QtGui.QFont.TypeWriter)
            self.txt_result.setFont(f)
            split.addWidget(self.txt_result)

            self.tbl_db = QtWidgets.QTableWidget(0, 8)
            self.tbl_db.setHorizontalHeaderLabels(
                ["关节", "通道", "ID", "ff_A", "ff_B", "ff_C", "ff_Fc", "ff_b"])
            self.tbl_db.horizontalHeader().setStretchLastSection(True)
            self.tbl_db.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
            split.addWidget(self.tbl_db)

            split.setSizes([260, 140])
            lay.addWidget(split)
            self.txt_result.setMinimumHeight(60)
            self.tbl_db.setMinimumHeight(42)
            box.setMinimumHeight(122)
            return box

        def _build_log_box(self):
            box = QtWidgets.QGroupBox("运行日志")
            lay = QtWidgets.QVBoxLayout(box)
            self.txt_log = QtWidgets.QPlainTextEdit()
            self.txt_log.setReadOnly(True)
            self.txt_log.setMaximumBlockCount(20000)
            self.txt_log.setMinimumHeight(56)
            f = QtGui.QFont("monospace")
            f.setStyleHint(QtGui.QFont.TypeWriter)
            self.txt_log.setFont(f)
            lay.addWidget(self.txt_log)
            hb = QtWidgets.QHBoxLayout()
            b = QtWidgets.QPushButton("清空日志")
            b.clicked.connect(self.txt_log.clear)
            hb.addWidget(b)
            hb.addStretch(1)
            self.lbl_proc = QtWidgets.QLabel("空闲")
            hb.addWidget(self.lbl_proc)
            lay.addLayout(hb)
            box.setMinimumHeight(110)
            return box

        # ---------------- 状态刷新 ----------------
        def append_log(self, text):
            self.txt_log.moveCursor(QtGui.QTextCursor.End)
            self.txt_log.insertPlainText(text)
            self.txt_log.moveCursor(QtGui.QTextCursor.End)

        def refresh_all(self):
            self.refresh_source()
            self.refresh_traj()
            self.refresh_db()

        # ---------------- 关节档案切换 ----------------
        def on_joint_switch(self):
            """关节档案单选切换：重绑全部路径、调 spinbox 范围、刷新界面。"""
            if self._busy():
                QtWidgets.QMessageBox.warning(
                    self, "有进程在跑",
                    "当前有进程正在运行，等它结束（或点「急停 / 中断」）"
                    "之后再切换关节档案。")
                # 回滚单选状态，避免界面与实际档案不一致
                self.rad_joint[CURRENT_JOINT].setChecked(True)
                return
            name = CURRENT_JOINT
            for nm, rb in self.rad_joint.items():
                if rb.isChecked():
                    name = nm
                    break
            if name == CURRENT_JOINT:
                return
            prof = apply_joint_profile(name)
            self.append_log("\n===== 切换到关节档案 %s =====\n  源码 %s\n  轨迹 %s\n"
                            "  日志 %s\n"
                            % (name,
                               os.path.relpath(prof["src"], REPO_ROOT),
                               os.path.relpath(prof["traj"], REPO_ROOT),
                               os.path.relpath(prof["log"], REPO_ROOT)))
            self._adapt_widgets_to_profile(prof)
            self.refresh_all()

        def _adapt_widgets_to_profile(self, prof):
            """把 spinbox 范围/默认值、电机 ID、备注名改成该档案的约定。"""
            # 步骤①：P1/Y1/Y2 用 --amp（对称缩放），P2 用 --scale（向 0° 收缩）
            self.spin_amp.setRange(*prof["scale_range"])
            self.spin_amp.setValue(prof["scale_range"][1])
            self.spin_amp.setToolTip(prof["scale_tip"])
            self.lbl_amp_name.setText(prof["scale_flag"].lstrip("-"))

            # 步骤⑤：P1 传 --amp 单个对称幅值，P2 传 --hi/--lo 两个落点，
            #        Y 传 --pos-a/--pos-b（正负对称，各一段时长）
            lo, hi = prof["p2p_range"]
            self.spin_p2p_amp.setRange(lo, hi)
            self.spin_p2p_amp.setValue(prof["p2p_default"])
            is_p2 = prof["p2p_mode"] == "hi_lo"
            if prof.get("p2p_lo_range"):
                self.spin_p2p_lo.setRange(*prof["p2p_lo_range"])
                self.spin_p2p_lo.setValue(prof["p2p_lo_default"])
            self.spin_p2p_lo.setVisible(is_p2)
            self.lbl_p2p_lo.setVisible(is_p2)
            self.lbl_p2p_amp_name.setText("上落点" if is_p2 else "幅度")
            # 段时长：P2 的负向两段单独一个输入框（8 s），正向仍用「每段」
            self.spin_p2p_dur.setValue(prof["p2p_dur_default"])
            has_dur_lo = prof.get("p2p_dur_lo_default") is not None
            if has_dur_lo:
                self.spin_p2p_dur_lo.setValue(prof["p2p_dur_lo_default"])
            self.spin_p2p_dur_lo.setVisible(has_dur_lo)
            self.lbl_p2p_dur_lo.setVisible(has_dur_lo)

            self.spin_id.setValue(prof["motor_id"])
            self.edt_label.setText(CURRENT_JOINT)

            # 编码器地址：仅 P 关节有外挂编码器，Y 关节直驱时禁用并提示
            has_enc = prof["has_encoder_zero"]
            self.spin_addr.setEnabled(has_enc)
            self.lbl_addr_hint.setEnabled(has_enc)
            if has_enc:
                self.spin_addr.setToolTip(
                    "外挂编码器的 RS485 BUS 地址（0~31，出厂默认 31 = 0x1F）。\n"
                    "换腿标定时按需修改，启动程序时以 --addr 传入，\n"
                    "不需要改源码，也不需要重新编译。")
                self.lbl_addr_hint.setText(
                    "串口 %s，0~31（默认 31）" % ENCODER_DEVICE)
            else:
                self.spin_addr.setToolTip(
                    "本关节为直驱，反馈取自电机内部 MIT 帧，\n"
                    "没有外挂编码器，地址对运行没有影响。")
                self.lbl_addr_hint.setText("该关节为直驱，无外挂编码器")

            self.btn_plot.setToolTip(
                "%s，输出 PNG 到 draw/pics/" % os.path.basename(prof["plot"]))

        def _busy(self):
            return self.runner.busy()

        def refresh_source(self):
            c = read_source_constants()
            if not c:
                self.lbl_kpkd.setText("读取源码失败")
                self.lbl_ffsrc.setText("—")
                return
            self.lbl_kpkd.setText("kp=%.1f Nm/rad   kd=%.1f Nm·s/rad"
                                  % (c.get("kp_joint", float("nan")),
                                     c.get("kd_joint", float("nan"))))
            self.lbl_ffsrc.setText(
                "A=%+.4f  B=%+.4f  C=%+.4f  Fc=%+.4f  b=%+.4f"
                % (c.get("ff_A", 0), c.get("ff_B", 0), c.get("ff_C", 0),
                   c.get("ff_Fc", 0), c.get("ff_b", 0)))

            # 把源码现值同步进小工具的输入框（用 blockSignals 避免触发编辑事件）
            for spin, name in ((self.spin_kp, "kp_joint"), (self.spin_kd, "kd_joint")):
                if name in c:
                    spin.blockSignals(True)
                    spin.setValue(c[name])
                    spin.blockSignals(False)
            self._sync_binary_state()

        def _sync_binary_state(self):
            """比较源码与二进制的修改时间，提示是否需要重新编译。"""
            try:
                src_m = os.path.getmtime(SRC_CPP)
            except OSError:
                src_m = None
            try:
                bin_m = os.path.getmtime(BIN_MIT)
            except OSError:
                bin_m = None
            if src_m is None:
                self._bin_state = "源码不可读"
            elif bin_m is None:
                self._bin_state = "二进制缺失 → 点「编译」"
            elif src_m > bin_m + 0.5:
                self._bin_state = "源码比二进制新 → 点「编译」"
            else:
                self._bin_state = "二进制已是最新"
            self._update_src_label()

        # ---------------- 源码参数小工具 ----------------
        def _source_guard(self):
            """写入前的三道闸：武装、没有进程在跑、文件存在。"""
            if not self.chk_arm_source.isChecked():
                QtWidgets.QMessageBox.warning(
                    self, "未武装",
                    "请先勾选「允许修改源码文件」。\n"
                    "这是故意加的一步，避免误点按钮改坏源码。")
                return False
            if not self._guard_busy():
                return False
            if not os.path.isfile(SRC_CPP):
                QtWidgets.QMessageBox.critical(
                    self, "找不到源码", "找不到 %s" % SRC_CPP)
                return False
            return True

        def _apply_source_updates(self, updates, title, extra=""):
            """统一入口：确认 → 写入（精确匹配校验）→ 回读 → 刷新界面。"""
            cur = read_source_constants()
            rows = []
            for name, val in updates:
                old = cur.get(name, float("nan"))
                rows.append("%-10s %+.12g  →  %+.12g" % (name, old, float(val)))
            body = ("即将修改文件：\n  %s\n\n改前 → 改后：\n%s\n\n"
                    "注意：该文件未纳入 git 版本控制，写错无法用 git 恢复。\n"
                    "写入后必须点「编译」才会生效。\n\n确定写入吗？"
                    % (os.path.relpath(SRC_CPP, REPO_ROOT), "\n".join(rows)))
            if extra:
                body = extra + "\n" + body
            r = QtWidgets.QMessageBox.question(
                self, title, body,
                QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                QtWidgets.QMessageBox.No)
            if r != QtWidgets.QMessageBox.Yes:
                self.append_log("[%s] 已取消\n" % title)
                return False

            ok, msg = write_source_constants(dict(updates))
            if ok:
                self.append_log("[%s] 成功：%s\n" % (title, msg))
                self.statusBar().showMessage("%s 成功，请点「编译」" % title)
                self.chk_arm_source.setChecked(False)
                self.refresh_source()
                QtWidgets.QMessageBox.information(
                    self, "已写入",
                    "%s 成功。\n\n%s\n\n下一步：点「编译」重新生成 "
                    "当前关节的 build/ 可执行文件，"
                    "否则实机跑的还是旧二进制。" % (title, msg))
                return True

            self.append_log("[%s] 失败：%s\n" % (title, msg))
            QtWidgets.QMessageBox.critical(
                self, "写入失败（源码未改动）", msg)
            self.refresh_source()
            return False

        def write_kpkd(self):
            if not self._source_guard():
                return
            self._apply_source_updates(
                [("kp_joint", self.spin_kp.value()),
                 ("kd_joint", self.spin_kd.value())],
                "写入 kp / kd")

        def zero_ff_constants(self):
            if not self._source_guard():
                return
            if self._apply_source_updates(
                    [(n, 0.0) for n in FF_NAMES], "前馈常数清零"):
                self.statusBar().showMessage(
                    "5 个前馈常数已清零，编译后可做辨识；测完请从参数库恢复真值")

        def restore_ff_constants(self):
            if not self._source_guard():
                return
            key = param_key(self.cmb_can.currentText(), self.spin_id.value())
            rec = load_param_db().get(key)
            if not isinstance(rec, dict):
                QtWidgets.QMessageBox.information(
                    self, "参数库没有这个关节",
                    "参数库 %s 里没有 %s 的记录。\n\n"
                    "请先跑完步骤 ③④，把测出的常数存档，再用本按钮恢复。"
                    % (os.path.relpath(PARAM_DB, REPO_ROOT), key))
                return
            const = rec.get("constants") or {}
            missing = [n for n in FF_NAMES if n not in const]
            if missing:
                QtWidgets.QMessageBox.critical(
                    self, "记录不完整",
                    "参数库里 %s 缺少常数：%s" % (key, ", ".join(missing)))
                return
            if rec.get("label"):
                self.edt_label.setText(str(rec["label"]))
            self._apply_source_updates(
                [(n, float(const[n])) for n in FF_NAMES],
                "从参数库恢复前馈（%s）" % key)

        def load_ff_from_doc(self):
            """打开参数文档目录 → 选一份 .md → 读出 5 个前馈常数写回源码。"""
            if not self._source_guard():
                return
            os.makedirs(DOC_DIR, exist_ok=True)
            path, _ = QtWidgets.QFileDialog.getOpenFileName(
                self, "选择参数文档", DOC_DIR, "参数文档 (*.md);;所有文件 (*)")
            if not path:
                self.append_log("[从文档写入] 已取消\n")
                return

            const, meta = parse_param_doc(path)
            rel = os.path.relpath(path, REPO_ROOT)
            if not const:
                QtWidgets.QMessageBox.critical(
                    self, "文档解析失败",
                    "在 %s 里没读全 5 个前馈常数。\n\n%s\n\n缺少：%s\n\n"
                    "源码未改动。文档里应该有一段 `constexpr double ff_…` 代码块，"
                    "或者一张「测定结果」表。"
                    % (rel, meta.get("note") or "（无进一步信息）",
                       "、".join(meta.get("missing") or FF_NAMES)))
                self.append_log("[从文档写入] 解析失败：%s\n" % rel)
                return

            # 把文档里的「通道 / ID」填进界面，方便核对是不是要测的那个关节
            doc_can, doc_id = meta.get("can"), meta.get("motor_id")
            ui_can = self.cmb_can.currentText()
            ui_id = self.spin_id.value()
            mismatch = []
            if doc_can and doc_can != ui_can:
                mismatch.append("通道：文档 %s ≠ 界面 %s" % (doc_can, ui_can))
            if doc_id is not None and doc_id != ui_id:
                mismatch.append("电机 ID：文档 %d ≠ 界面 %d" % (doc_id, ui_id))
            if doc_can and doc_id is not None and not mismatch:
                self.cmb_can.setCurrentText(doc_can)
                self.spin_id.setValue(doc_id)

            lines = ["来源文档：%s" % rel]
            if meta.get("time"):
                lines.append("测定时间：%s" % meta["time"])
            if doc_can or doc_id is not None:
                lines.append("文档记录：通道 %s / ID %s"
                             % (doc_can or "?", doc_id if doc_id is not None else "?"))
            if meta.get("kp") is not None or meta.get("kd") is not None:
                lines.append("文档记录：kp=%s  kd=%s（本次不改 kp / kd）"
                             % (meta.get("kp"), meta.get("kd")))
            lines.append("常数来源：%s" % meta.get("source"))
            if mismatch:
                lines.append("⚠ " + "；".join(mismatch))
            for w in meta.get("warn") or []:
                lines.append("⚠ " + w)

            extra = "\n".join(lines) + "\n"
            ok = self._apply_source_updates(
                [(n, const[n]) for n in FF_NAMES],
                "从文档写入前馈（%s）" % os.path.basename(path),
                extra=extra)
            if ok:
                if meta.get("kp") is not None:
                    self.spin_kp.blockSignals(True)
                    self.spin_kp.setValue(float(meta["kp"]))
                    self.spin_kp.blockSignals(False)
                if meta.get("kd") is not None:
                    self.spin_kd.blockSignals(True)
                    self.spin_kd.setValue(float(meta["kd"]))
                    self.spin_kd.blockSignals(False)
                self.statusBar().showMessage(
                    "5 个前馈常数已从文档写入，请手动点「编译」")

        def run_build(self):
            if not self._guard_busy():
                return
            if not os.path.isdir(os.path.join(REPO_ROOT, "build")):
                QtWidgets.QMessageBox.critical(
                    self, "缺少 build 目录",
                    "没找到 build/ 目录。先手动执行一次：\n\n"
                    "cmake -B build -DCMAKE_BUILD_TYPE=Release\n"
                    "cmake --build build -j")
                return
            self.append_log("[编译] cmake --build build -j\n")
            self._begin("cmake", ["--build", "build", "-j"], pending=self._after_build)

        def _after_build(self, code, tail):
            self.refresh_source()
            if code == 0:
                self.statusBar().showMessage("编译成功")
                self.append_log("[编译] 成功，二进制已更新\n")
            else:
                self.statusBar().showMessage("编译失败（退出码 %d）" % code)
                self.append_log("[编译] 失败（退出码 %d），请看上方日志\n" % code)

        def refresh_traj(self):
            info = analyze_trajectory(TRAJ_PATH)
            if "error" in info:
                self.txt_result.setPlainText("[轨迹] " + info["error"])
                return
            p0, p1 = info["pos_deg"]
            v0, v1 = info["vel"]
            q0, q1 = info["torque"]
            kind = ("辨识轨迹（有常值速度平台）" if looks_like_identify(info)
                    else "对照组轨迹（五次多项式，无平台）")
            self.txt_result.setPlainText(
                "[当前轨迹] %s\n"
                "  类型：%s\n"
                "  样点 %d，时长 %.3f s，dt %.2f ms\n"
                "  目标范围 %.2f° ~ %.2f°（|max| = %.2f°，软限位 %+.0f°~%+.0f°）\n"
                "  目标速度 %.4f ~ %.4f rad/s，零速占比 %.1f%%，最长常值速度段 %d 样点\n"
                "  轨迹力矩 %.4f ~ %.4f Nm\n"
                "  文件时间 %s"
                % (os.path.relpath(TRAJ_PATH, REPO_ROOT), kind, info["samples"],
                   info["duration_s"], info["dt_ms"], p0, p1,
                   max(abs(p0), abs(p1)),
                   JOINT_PROFILES[CURRENT_JOINT]["joint_min"],
                   JOINT_PROFILES[CURRENT_JOINT]["joint_max"],
                   v0, v1,
                   100.0 * info["zero_frac"], info["plateau_samples"],
                   q0, q1, info["mtime"].strftime("%Y-%m-%d %H:%M:%S")))

        def refresh_db(self):
            db = load_param_db()
            self.tbl_db.setRowCount(0)
            for key in sorted(db):
                rec = db[key]
                if not isinstance(rec, dict):
                    continue
                c = rec.get("constants", {})
                r = self.tbl_db.rowCount()
                self.tbl_db.insertRow(r)
                vals = [rec.get("label", ""), rec.get("can", ""),
                        str(rec.get("motor_id", "")),
                        "%+.6f" % c.get("ff_A", 0), "%+.6f" % c.get("ff_B", 0),
                        "%+.6f" % c.get("ff_C", 0), "%+.6f" % c.get("ff_Fc", 0),
                        "%+.6f" % c.get("ff_b", 0)]
                for i, v in enumerate(vals):
                    self.tbl_db.setItem(r, i, QtWidgets.QTableWidgetItem(v))
            self.tbl_db.resizeColumnsToContents()

        # ---------------- 通用执行 ----------------
        def _guard_busy(self):
            if self.runner.busy():
                QtWidgets.QMessageBox.warning(self, "忙", "有进程正在运行，请等它结束或按急停。")
                return False
            return True

        def _begin(self, program, args, pending=None, answers=None, on_prompt=None):
            self._pending = pending
            self.btn_estop.setEnabled(True)
            self.lbl_proc.setText("运行中…")
            self.runner.start(program, args, answers=answers, on_prompt=on_prompt)

        def _on_proc_finished(self, code, tail):
            self.btn_estop.setEnabled(False)
            self.lbl_proc.setText("退出码 %d" % code)
            self.append_log("\n[进程结束] 退出码 %d\n" % code)
            if self._pending:
                fn, self._pending = self._pending, None
                try:
                    fn(code, tail)
                except Exception as exc:  # 不让后处理异常炸掉 UI
                    self.append_log("[后处理失败] %r\n" % (exc,))

        def on_estop(self):
            if not self.runner.interrupt():
                self.append_log("[急停] 当前没有运行中的进程\n")
            self._pending = None

        # ---------------- 步骤 1：辨识轨迹 ----------------
        def _friction_tmp(self):
            return os.path.join(tempfile.gettempdir(),
                                "ff_check_friction_%d.csv" % os.getpid())

        def run_friction(self, check):
            if not self._guard_busy():
                return
            amp = "%.3f" % self.spin_amp.value()
            spd = "%.3f" % self.spin_speed.value()
            # P1 的脚本用 --amp（围绕 0° 对称缩放），P2 用 --scale（向 0° 收缩）
            flag = JOINT_PROFILES[CURRENT_JOINT]["scale_flag"]
            base = [TOOL_FRICTION, flag, amp, "--speed", spd]
            if not check:
                self._begin(sys.executable, base,
                            pending=lambda code, tail: self.refresh_traj())
                return
            # --check 只校验已有文件且不生成，直接校验 TRAJ_PATH 会误读旧轨迹
            # （例如残留的 p2p 轨迹），所以先写临时文件，成功后再校验它。
            tmp = self._friction_tmp()
            self.append_log(
                "\n===== 离线校验（生成到临时文件后校验，不碰正式轨迹）=====\n")

            def after_gen(code, tail):
                if code != 0:
                    self.append_log("[离线校验] 生成阶段失败，退出码 %d\n" % code)
                    return
                self.runner.start(sys.executable,
                                  [TOOL_FRICTION, "--check", tmp],
                                  on_prompt=None)
                self._pending = after_chk

            def after_chk(code, tail):
                if os.path.isfile(tmp):
                    try:
                        os.remove(tmp)
                    except OSError:
                        pass
                self.append_log("[离线校验] %s\n"
                                % ("通过" if code == 0 else "失败，退出码 %d" % code))

            self.btn_estop.setEnabled(True)
            self.lbl_proc.setText("离线校验中…")
            self.runner.start(sys.executable,
                              base + ["-o", tmp],
                              on_prompt=None)
            self._pending = after_gen

        # ---------------- 步骤 5：对照组轨迹 ----------------
        def run_p2p(self, check):
            if not self._guard_busy():
                return
            dur = "%.3f" % self.spin_p2p_dur.value()
            if JOINT_PROFILES[CURRENT_JOINT]["p2p_mode"] == "hi_lo":
                # P2 落点非对称且四段不等长：0 -> lo -> 0 -> hi -> 0
                # 负向大行程段用 --dur-lo（8 s），正向小行程段用 --dur-hi（5 s）
                args = [TOOL_P2P,
                        "--hi", "%.3f" % self.spin_p2p_amp.value(),
                        "--lo", "%.3f" % self.spin_p2p_lo.value(),
                        "--dur-lo", "%.3f" % self.spin_p2p_dur_lo.value(),
                        "--dur-hi", "%.3f" % self.spin_p2p_dur.value()]
                if self.spin_p2p_amp.value() <= self.spin_p2p_lo.value():
                    QtWidgets.QMessageBox.critical(
                        self, "落点不合理",
                        "上落点 %.1f° 必须大于下落点 %.1f°。"
                        % (self.spin_p2p_amp.value(),
                           self.spin_p2p_lo.value()))
                    return
            elif JOINT_PROFILES[CURRENT_JOINT]["p2p_mode"] == "pos_ab":
                # Y 的对照轨迹脚本没有 --amp，只认两个显式落点 + 各自段时长：
                # 0 -> +A -> 0 -> -A -> 0（正负对称，四段等长）
                amp = self.spin_p2p_amp.value()
                args = [TOOL_P2P,
                        "--pos-a", "%.3f" % amp,
                        "--pos-b", "%.3f" % -amp,
                        "--dur-a", dur,
                        "--dur-b", dur]
            else:
                args = [TOOL_P2P,
                        "--amp", "%.3f" % self.spin_p2p_amp.value(),
                        "--dur", dur]
            # 周期数：单周期为一个完整来回；>1 时连续重复，接缝天然 C2 连续
            args += ["--cycles", str(self.spin_p2p_cycles.value())]
            if check:
                # gen_p2p_traj_<关节>.py 的 --check 在内存里构造后校验，不写文件
                args += ["--check"]
            self._begin(sys.executable, args,
                        pending=None if check
                        else (lambda code, tail: self.refresh_traj()))

        # ---------------- 步骤 2 / 6：实机 ----------------
        def run_mit(self, execute, tag):
            if not self._guard_busy():
                return
            can = self.cmb_can.currentText()
            mid = self.spin_id.value()

            if not os.path.isfile(BIN_MIT):
                QtWidgets.QMessageBox.critical(
                    self, "缺少可执行文件",
                    "找不到 %s\n\n请先编译：\n    cmake --build build -j"
                    % os.path.relpath(BIN_MIT, REPO_ROOT))
                return

            traj = analyze_trajectory(TRAJ_PATH)
            if "error" in traj:
                QtWidgets.QMessageBox.critical(
                    self, "轨迹不可用",
                    "先执行步骤 ①（或步骤 ⑤）生成轨迹。\n\n%s" % traj["error"])
                return

            ident = looks_like_identify(traj)
            if tag == "identify" and not ident:
                r = QtWidgets.QMessageBox.warning(
                    self, "轨迹与步骤不匹配",
                    "当前轨迹是**对照组轨迹**（%d 样点 / %.1f s），"
                    "不是辨识轨迹。\n\n辨识需要常值速度驻留平台，用这条轨迹跑出来的"
                    "日志无法辨识摩擦参数。\n\n仍要继续吗？" % (traj["samples"],
                                                              traj["duration_s"]),
                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                    QtWidgets.QMessageBox.No)
                if r != QtWidgets.QMessageBox.Yes:
                    self.append_log("[取消] 先执行步骤 ① 生成辨识轨迹\n")
                    return
            elif tag == "ab" and ident:
                r = QtWidgets.QMessageBox.warning(
                    self, "轨迹与步骤不匹配",
                    "当前轨迹是**辨识轨迹**（%d 样点 / %.1f s），"
                    "不是对照组轨迹。\n\nA/B 对照要用步骤 ⑤ 生成的"
                    "五次多项式点到点轨迹。\n\n仍要继续吗？" % (traj["samples"],
                                                              traj["duration_s"]),
                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                    QtWidgets.QMessageBox.No)
                if r != QtWidgets.QMessageBox.Yes:
                    self.append_log("[取消] 先执行步骤 ⑤ 生成对照组轨迹\n")
                    return

            args = ["--can", can, "--id", str(mid)]
            # P 关节有外挂编码器，把界面上的 BUS 地址传给 --addr；
            # Y 关节直驱没有编码器，不传（程序也不认这个参数）。
            prof_now = JOINT_PROFILES[CURRENT_JOINT]
            addr = self.spin_addr.value()
            if prof_now["has_encoder_zero"]:
                args += ["--addr", str(addr)]
            answers = []
            on_prompt = None

            if execute:
                zero_mode = self._confirm_arm(can, mid, traj, addr)
                if zero_mode is None:
                    self.append_log("[取消] 未进入实机运行\n")
                    return
                args.insert(0, "--execute")
                answers = [("输入 RUN 开始", "RUN", "run")]
                if JOINT_PROFILES[CURRENT_JOINT]["has_encoder_zero"]:
                    # P 关节的程序会先问 ZERO / SKIP；Y 关节直驱没有这一步，
                    # 不排这条应答，否则永远不会被匹配上。
                    answers.insert(0, ("输入 ZERO=重新标零", zero_mode, "zero"))
                on_prompt = self._on_hw_prompt
            else:
                self.append_log("[离线校验] 不加 --execute，不打开串口/CAN\n")

            self.append_log("\n===== %s =====\n" % (
                "实机运行" if execute else "离线校验"))
            self._last_tag = tag
            self._begin(BIN_MIT, args,
                        pending=(lambda code, tail: self._after_run(code, tag))
                        if execute else None,
                        answers=answers, on_prompt=on_prompt)

        def _confirm_arm(self, can, mid, traj, addr=None):
            """实机预检对话框：返回 'SKIP' / 'ZERO'，取消返回 None。

            Y 关节（has_encoder_zero = False）没有外挂编码器，对话框里不出现
            标零单选，直接按 'SKIP' 返回。addr 为本次使用的编码器 BUS 地址。
            """
            prof = JOINT_PROFILES[CURRENT_JOINT]
            has_zero = prof["has_encoder_zero"]
            p0, p1 = traj["pos_deg"]
            dlg = QtWidgets.QDialog(self)
            dlg.setWindowTitle("实机运行确认")
            dlg.setMinimumWidth(640)
            lay = QtWidgets.QVBoxLayout(dlg)

            info = (
                "<b style='color:#c0392b'>即将解抱闸、驱动电机运动。</b><br><br>"
                "通道：<b>%s</b>　　电机 ID：<b>%d</b><br>"
                "%s"
                "轨迹：%s<br>"
                "时长：<b>%.2f s</b>　　目标范围：<b>%.1f° ~ %.1f°</b><br>"
                "轨迹力矩范围：%.3f ~ %.3f Nm<br>"
                "发送力矩上限：±%.2f Nm（源文件 settings）<br><br>"
                "请确认运动范围内无人员、无工装干涉，急停回路可用。"
                % (can, mid,
                   ("编码器地址：<b>%d（0x%02X）</b>　　串口：%s<br>"
                    % (addr, addr, ENCODER_DEVICE)) if has_zero and addr is not None
                   else "",
                   os.path.relpath(TRAJ_PATH, REPO_ROOT),
                   traj["duration_s"], p0, p1,
                   traj["torque"][0], traj["torque"][1],
                   prof["torque_limit_nm"]))
            lab = QtWidgets.QLabel(info)
            lab.setTextFormat(QtCore.Qt.RichText)
            lab.setWordWrap(True)
            lay.addWidget(lab)

            if has_zero:
                gb = QtWidgets.QGroupBox("编码器零点")
                gl = QtWidgets.QVBoxLayout(gb)
                rb_skip = QtWidgets.QRadioButton(
                    "SKIP —— 沿用已有零点（不写 Flash，推荐）")
                rb_zero = QtWidgets.QRadioButton(
                    "ZERO —— 重新标零（会写入编码器 Flash）")
                rb_skip.setChecked(True)
                gl.addWidget(rb_skip)
                gl.addWidget(rb_zero)
                lay.addWidget(gb)
            else:
                rb_skip = rb_zero = None
                hint = QtWidgets.QLabel(
                    "编码器零点：本关节为直驱，反馈取自电机内部 MIT 帧，"
                    "不经过外挂编码器，实机前无需标零。")
                hint.setWordWrap(True)
                hint.setStyleSheet("color:#7f8c8d;")
                lay.addWidget(hint)

            gb2 = QtWidgets.QGroupBox("确认")
            gl2 = QtWidgets.QVBoxLayout(gb2)
            gl2.addWidget(QtWidgets.QLabel(
                "请在下面手工键入大写 <b>RUN</b> 才能开始；留空或输入其他内容即取消。"
                "（程序本身也会再问一次 RUN）"))
            edt = QtWidgets.QLineEdit()
            edt.setPlaceholderText("输入 RUN")
            gl2.addWidget(edt)
            lay.addWidget(gb2)

            bb = QtWidgets.QDialogButtonBox(
                QtWidgets.QDialogButtonBox.Ok | QtWidgets.QDialogButtonBox.Cancel)
            bb.button(QtWidgets.QDialogButtonBox.Ok).setText("开始")
            bb.accepted.connect(dlg.accept)
            bb.rejected.connect(dlg.reject)
            lay.addWidget(bb)

            if dlg.exec_() != QtWidgets.QDialog.Accepted:
                return None
            if edt.text().strip() != "RUN":
                QtWidgets.QMessageBox.information(
                    self, "已取消", "未键入 RUN，本次不发任何帧。")
                return None
            if not has_zero:
                return "SKIP"
            return "ZERO" if rb_zero.isChecked() else "SKIP"

        def _on_hw_prompt(self, label, marker):
            """运行中出现需要人工决策的提示。"""
            if marker == "CLEAR":
                r = QtWidgets.QMessageBox.warning(
                    self, "驱动器异常",
                    "%s\n\n发送 0x0B 清错并继续？\n（不确定请选 Cancel，然后按急停检查现场）"
                    % label,
                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                    QtWidgets.QMessageBox.No)
                if r == QtWidgets.QMessageBox.Yes:
                    self.runner.send("CLEAR")
                else:
                    self.runner.interrupt()
            else:
                self.append_log("[提示] %s\n" % label)

        def _after_run(self, code, tail):
            """实机跑完：先把日志归档，再刷新摘要。"""
            info = analyze_log(LOG_PATH)
            if "error" in info:
                self.append_log("[归档] 跳过：%s\n" % info["error"])
                return
            if info["samples"] < 10:
                self.append_log("[归档] 日志只有 %d 行，疑似未真正运动，未归档\n"
                                % info["samples"])
                return
            can = self.cmb_can.currentText()
            mid = self.spin_id.value()
            label = self.edt_label.text().strip() or "joint"
            stamp = datetime.datetime.now().strftime("%Y%m%d-%H%M%S")
            tag = getattr(self, "_last_tag", "run")
            name = "%s_%s_id%d_%s" % (stamp, can, mid, label)
            dst_dir = os.path.join(ARCHIVE_DIR, name)
            try:
                os.makedirs(dst_dir, exist_ok=True)
                shutil.copy2(LOG_PATH, os.path.join(
                    dst_dir, os.path.basename(LOG_PATH)))
                shutil.copy2(TRAJ_PATH, os.path.join(
                    dst_dir, os.path.basename(TRAJ_PATH)))
                self.append_log("[归档] %s（%d 行 / %.2f s）\n"
                                % (dst_dir, info["samples"], info["duration_s"]))
            except OSError as exc:
                self.append_log("[归档失败] %s\n" % exc)
            self.txt_result.appendPlainText(
                "\n[最新日志] %d 行 / %.2f s / %d 列 / 前馈列=%s\n归档：%s"
                % (info["samples"], info["duration_s"], info["columns"],
                   "有" if info["has_ff_column"] else "无", dst_dir))

        # ---------------- 步骤 3：参数计算 ----------------
        def run_compute(self):
            if not self._guard_busy():
                return
            if not os.path.isfile(LOG_PATH):
                QtWidgets.QMessageBox.critical(
                    self, "缺少日志",
                    "找不到 %s\n\n请先执行步骤 ② 跑一次辨识轨迹。"
                    % os.path.relpath(LOG_PATH, REPO_ROOT))
                return
            info = analyze_log(LOG_PATH)
            if "error" not in info and info["samples"] < 100:
                QtWidgets.QMessageBox.warning(
                    self, "日志过短",
                    "日志只有 %d 行，辨识需要完整的阶梯驻留轨迹。\n"
                    "确认跑的是步骤 ① 生成的轨迹。" % info["samples"])
                return
            if "error" not in info and not looks_like_identify(info):
                r = QtWidgets.QMessageBox.warning(
                    self, "日志不像辨识轨迹",
                    "%s 里没有常值速度长平台（最长 %d 样点，零速占比 %.1f%%），"
                    "看起来是对照组轨迹跑出来的日志。\n\n"
                    "库仑项 Fc 与粘滞项 b 必须靠常值速度平台分离，用这种日志"
                    "会算失败（典型报错：长平台太少（0 个））。\n\n仍要尝试吗？"
                    % (os.path.relpath(LOG_PATH, REPO_ROOT),
                       info.get("plateau_samples", 0),
                       100.0 * info.get("zero_frac", 0.0)),
                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                    QtWidgets.QMessageBox.No)
                if r != QtWidgets.QMessageBox.Yes:
                    self.append_log("[取消] 先跑一次步骤 ① 的辨识轨迹再计算\n")
                    return
            c = read_source_constants()
            os.makedirs(PARAM_DIR, exist_ok=True)
            out_json = os.path.join(PARAM_DIR,
                                    "compute_result_%s_%s.json"
                                    % (param_key(self.cmb_can.currentText(),
                                                 self.spin_id.value()),
                                       datetime.datetime.now().strftime("%Y%m%d-%H%M%S")))
            os.makedirs(os.path.dirname(out_json), exist_ok=True)
            self._last_json = out_json
            args = [TOOL_COMPUTE, LOG_PATH,
                    "--kp", "%.3f" % c.get("kp_joint", 320.0),
                    "--kd", "%.3f" % c.get("kd_joint", 15.0),
                    "--json", out_json]
            self._begin(sys.executable, args,
                        pending=lambda code, tail: self._after_compute(code))

        def _after_compute(self, code):
            if code != 0:
                self.txt_result.appendPlainText(
                    "\n[参数计算失败] 退出码 %d，详见下方运行日志。\n"
                    "常见原因：跑的不是辨识轨迹（没有常值速度长平台），"
                    "或日志被后续运行覆盖了。\n" % code)
                return
            if not self._last_json or not os.path.isfile(self._last_json):
                return
            try:
                with open(self._last_json, "r", encoding="utf-8") as f:
                    res = json.load(f)
            except (OSError, ValueError) as exc:
                self.txt_result.appendPlainText("\n[读结果失败] %r\n" % (exc,))
                return
            g = res.get("gravity", {})
            const = {"ff_A": g.get("A", 0.0), "ff_B": g.get("B", 0.0),
                     "ff_C": g.get("C", 0.0),
                     "ff_Fc": res.get("coulomb_nm", 0.0),
                     "ff_b": res.get("viscous_nm_s_per_rad", 0.0)}
            self._last_const = const
            self._last_meta = res
            lines = [
                "",
                "=" * 66,
                "辨识结果（日志 %d 样点 / %.2f s）"
                % (res.get("samples", 0), res.get("duration_s", 0.0)),
                "=" * 66,
                "  G(q) = %+.6f*cos(q) %+.6f*sin(q) %+.6f   [Nm]"
                % (const["ff_A"], const["ff_B"], const["ff_C"]),
                "  Fc0  = %+.6f Nm        （库仑摩擦）" % const["ff_Fc"],
                "  b    = %+.6f Nm·s/rad  （粘滞阻尼）" % const["ff_b"],
                "",
                "  拟合残差：rms_G = %.4f Nm，rms_F = %.4f Nm"
                % (res.get("rms_G_nm", 0.0), res.get("rms_F_nm", 0.0)),
                "  分箱 %d 个 / 平台 %d 个" % (res.get("bins", 0),
                                              res.get("plateaus", 0)),
                "",
                "  —— 可直接粘贴进 %s（第 %d~%d 行）——"
                % (os.path.relpath(SRC_CPP, REPO_ROOT), *FF_LINE_RANGE),
                cpp_snippet(const),
            ]
            self.txt_result.setPlainText("\n".join(lines))
            self.append_log("\n[参数计算完成] 5 个常数已算出，可执行步骤 ④ 存档\n")

        # ---------------- 步骤 4：写文档 ----------------
        def run_write_doc(self):
            const = getattr(self, "_last_const", None)
            if not const:
                QtWidgets.QMessageBox.information(
                    self, "还没有结果",
                    "请先执行步骤 ③ 参数计算。\n"
                    "（若之前算过，重新点一次步骤 ③ 即可，几秒钟）")
                return
            self.save_document(const)

        def save_document(self, const):
            can = self.cmb_can.currentText()
            mid = self.spin_id.value()
            label = self.edt_label.text().strip() or "joint"
            key = param_key(can, mid)
            now = datetime.datetime.now()
            meta = getattr(self, "_last_meta", {}) or {}
            c = read_source_constants()

            rec = {
                "label": label,
                "can": can,
                "motor_id": mid,
                "measured_at": now.strftime("%Y-%m-%d %H:%M:%S"),
                "constants": const,
                "kp_joint": c.get("kp_joint"),
                "kd_joint": c.get("kd_joint"),
                "fit_quality": {
                    "rms_G_nm": meta.get("rms_G_nm"),
                    "rms_F_nm": meta.get("rms_F_nm"),
                    "bins": meta.get("bins"),
                    "plateaus": meta.get("plateaus"),
                    "samples": meta.get("samples"),
                    "duration_s": meta.get("duration_s"),
                    "pd_check_rms_nm": meta.get("pd_check_rms_nm"),
                },
                "sources": {
                    "log": os.path.relpath(LOG_PATH, REPO_ROOT),
                    "trajectory": os.path.relpath(TRAJ_PATH, REPO_ROOT),
                    "compute_json": os.path.relpath(self._last_json, REPO_ROOT)
                    if self._last_json else None,
                },
            }

            db = load_param_db()
            db[key] = rec
            save_param_db(db)
            self.refresh_db()

            os.makedirs(DOC_DIR, exist_ok=True)
            doc_path = os.path.join(DOC_DIR, "%s_%s.md" % (key, label))
            lineno = source_line_numbers()
            lines_of = ", ".join("%s→L%d" % (k, lineno.get(k, FF_LINE_RANGE[0] + i))
                                 for i, k in enumerate(
                                     ("ff_A", "ff_B", "ff_C", "ff_Fc", "ff_b")))
            md = []
            md.append("# %s（%s / ID %d）前馈参数记录\n" % (label, can, mid))
            md.append("- 测定时间：%s\n" % rec["measured_at"])
            md.append("- 通道 / 电机 ID：`%s` / `%d`\n" % (can, mid))
            md.append("- 关节端外环：kp = %s Nm/rad，kd = %s Nm·s/rad\n"
                      % (rec["kp_joint"], rec["kd_joint"]))
            md.append("- 数据来源：`%s`，轨迹 `%s`\n"
                      % (rec["sources"]["log"], rec["sources"]["trajectory"]))
            md.append("\n## 测定结果\n\n")
            md.append("| 常数 | 值 | 单位 | 含义 |\n|---|---|---|---|\n")
            md.append("| ff_A | %+.10f | Nm | 重力 cos 分量 |\n" % const["ff_A"])
            md.append("| ff_B | %+.10f | Nm | 重力 sin 分量 |\n" % const["ff_B"])
            md.append("| ff_C | %+.10f | Nm | 重力常数分量 |\n" % const["ff_C"])
            md.append("| ff_Fc | %+.10f | Nm | 库仑摩擦 |\n" % const["ff_Fc"])
            md.append("| ff_b | %+.10f | Nm·s/rad | 粘滞阻尼 |\n" % const["ff_b"])
            md.append("\n前馈模型：\n\n```\n"
                      "tau_ff(q, v) = ff_A*cos(q) + ff_B*sin(q) + ff_C"
                      " + ff_Fc*sign(v) + ff_b*v\n"
                      "（|v| < ff_velocity_deadband(0.005 rad/s) 时 sign(v) 取 0）\n"
                      "```\n")
            md.append("\n## 拟合质量\n\n")
            q = rec["fit_quality"]
            md.append("| 指标 | 值 |\n|---|---|\n")
            md.append("| rms_G | %s Nm |\n" % q.get("rms_G_nm"))
            md.append("| rms_F | %s Nm |\n" % q.get("rms_F_nm"))
            md.append("| 分箱 / 平台 | %s / %s |\n" % (q.get("bins"), q.get("plateaus")))
            md.append("| 样点 / 时长 | %s / %s s |\n"
                      % (q.get("samples"), q.get("duration_s")))
            md.append("| PD 律校验残差 | %s Nm（应接近 0） |\n"
                      % q.get("pd_check_rms_nm"))
            md.append("\n## 怎么填进源码\n\n")
            md.append("打开 `%s`，把第 **%d~%d** 行整段替换为下面 5 行"
                      "（也可以直接用 UI 上方「源码参数小工具」一键写入）：\n\n"
                      % (os.path.relpath(SRC_CPP, REPO_ROOT), *FF_LINE_RANGE))
            md.append("```cpp\n%s\n```\n" % cpp_snippet(const))
            md.append("\n行号对照：%s\n" % lines_of)
            md.append("\n替换后重新编译：\n\n```bash\ncmake --build build -j\n```\n")
            md.append("\n## 注意事项\n\n")
            md.append("1. 这 5 个常数是**关节本体的物理量**，与轨迹无关；"
                      "同一台关节重复测定应在误差范围内一致。\n")
            md.append("2. 更换关节、重新装配、更换减速箱或编码器零点后必须重测。\n")
            md.append("3. `ff_velocity_deadband`（默认 0.005 rad/s）需与本表的 "
                      "`ff_Fc` 配套使用；死区太大在换向点会丢库仑补偿。\n")
            md.append("4. 前馈不改变速度环特性，速度超调仍需单独调 `kd_joint`。\n")

            with open(doc_path, "w", encoding="utf-8") as f:
                f.write("".join(md))

            self.txt_result.appendPlainText(
                "\n[已写入]\n  参数库：%s\n  记录文档：%s\n\n%s\n"
                % (os.path.relpath(PARAM_DB, REPO_ROOT),
                   os.path.relpath(doc_path, REPO_ROOT),
                   cpp_snippet(const)))
            self.append_log("[写文档] %s\n" % os.path.relpath(doc_path, REPO_ROOT))
            QtWidgets.QMessageBox.information(
                self, "已保存",
                "已写入：\n  %s\n  %s\n\n下一步二选一：\n"
                "  · 用上方「源码参数小工具 → 从参数库恢复前馈」一键写回源码；\n"
                "  · 按文档手工替换第 %d~%d 行。\n\n"
                "改完记得点「编译」。"
                % (os.path.relpath(PARAM_DB, REPO_ROOT),
                   os.path.relpath(doc_path, REPO_ROOT), *FF_LINE_RANGE))

        # ---------------- 出图 ----------------
        def run_plot(self):
            if not self._guard_busy():
                return
            if not os.path.isfile(LOG_PATH):
                QtWidgets.QMessageBox.critical(
                    self, "缺少日志", "找不到 %s" % os.path.relpath(LOG_PATH, REPO_ROOT))
                return
            try:
                os.makedirs(PICS_DIR, exist_ok=True)
            except OSError:
                pass
            self._begin(sys.executable,
                        [JOINT_PROFILES[CURRENT_JOINT]["plot"], LOG_PATH,
                         "-o", PICS_DIR])

        def open_archive_dir(self):
            os.makedirs(ARCHIVE_DIR, exist_ok=True)
            QtGui.QDesktopServices.openUrl(
                QtCore.QUrl.fromLocalFile(ARCHIVE_DIR))

        def open_doc_dir(self):
            os.makedirs(DOC_DIR, exist_ok=True)
            QtGui.QDesktopServices.openUrl(QtCore.QUrl.fromLocalFile(DOC_DIR))

        def closeEvent(self, ev):
            if self.runner.busy():
                r = QtWidgets.QMessageBox.question(
                    self, "有进程在运行",
                    "当前有进程正在运行（可能是实机运动）。\n确定退出并中断它吗？",
                    QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No,
                    QtWidgets.QMessageBox.No)
                if r != QtWidgets.QMessageBox.Yes:
                    ev.ignore()
                    return
                self.runner.interrupt()
            ev.accept()

    return MainWindow, QtWidgets


# ======================================================================
# 离线自检
# ======================================================================
def _self_test_write():
    """write_source_constants 的离线验证：全部在临时副本上做，真源码只见 read。"""
    ok = True

    def chk(cond, msg):
        nonlocal ok
        print(("  [OK]   " if cond else "  [FAIL] ") + msg)
        if not cond:
            ok = False

    base = read_source_constants()
    if not base:
        chk(False, "读不到真源码常量，跳过写回测试")
        return ok

    tmpdir = tempfile.mkdtemp(prefix="ffui_wtest_")
    try:
        copy = os.path.join(tmpdir, os.path.basename(SRC_CPP))
        shutil.copy2(SRC_CPP, copy)
        with open(copy, "rb") as f:
            orig = f.read()

        # --- 1. 写 kp/kd，值与格式都应正确落盘
        ok1, msg1 = write_source_constants({"kp_joint": 280.0, "kd_joint": 12.5}, copy)
        chk(ok1, "写 kp/kd -> %s" % msg1)
        cc = read_source_constants(copy)
        chk(abs(cc.get("kp_joint", -1) - 280.0) < 1e-9
            and abs(cc.get("kd_joint", -1) - 12.5) < 1e-9,
            "回读 kp=%.1f kd=%.1f" % (cc.get("kp_joint", -1), cc.get("kd_joint", -1)))

        # --- 2. 行尾注释与缩进必须原样保留
        with open(copy, "r", encoding="utf-8", errors="replace") as f:
            lines = f.read().splitlines()
        ln = source_line_numbers(copy)
        kp_line = lines[ln["kp_joint"] - 1]
        chk("//" in kp_line and "Kp" in kp_line,
            "kp 行注释保留：%r" % kp_line)
        chk(kp_line.startswith("    constexpr double kp_joint = "),
            "kp 行缩进与对齐保留")

        # --- 3. 5 常数清零
        ok3, msg3 = write_source_constants({n: 0.0 for n in FF_NAMES}, copy)
        chk(ok3, "5 常数清零 -> %s" % msg3)
        cz = read_source_constants(copy)
        chk(all(abs(cz.get(n, 1.0)) < 1e-12 for n in FF_NAMES),
            "清零后 5 常数全 0：%s"
            % {n: cz.get(n) for n in FF_NAMES})

        # --- 4. 越界值必须拒绝，且文件不变
        with open(copy, "rb") as f:
            before = f.read()
        ok4, msg4 = write_source_constants({"kp_joint": 9999.0}, copy)
        with open(copy, "rb") as f:
            after = f.read()
        chk((not ok4) and before == after,
            "越界 kp=9999 被拒绝且文件未被改动（%s）" % msg4)

        # --- 5. 不存在的常数必须拒绝
        ok5, _ = write_source_constants({"ff_nonexistent": 1.0}, copy)
        chk(not ok5, "未知常数名被拒绝")

        # --- 6. 恢复原值 → 与原始字节完全一致
        restore = {n: base[n] for n in ("kp_joint", "kd_joint") + FF_NAMES}
        ok6, msg6 = write_source_constants(restore, copy)
        with open(copy, "rb") as f:
            final = f.read()
        chk(ok6 and final == orig,
            "恢复原值后与原始字节完全一致（%s）"
            % ("一致" if final == orig else "不一致，%d vs %d 字节"
               % (len(final), len(orig))))

        # --- 7. 声明重复时必须拒绝（构造一个假的重复文件）
        dup = os.path.join(tmpdir, "dup.cpp")
        with open(dup, "w", encoding="utf-8") as f:
            f.write("    constexpr double kp_joint = 320.0;\n"
                    "    constexpr double kp_joint = 320.0;\n")
        ok7, msg7 = write_source_constants({"kp_joint": 100.0}, dup)
        with open(dup, "r", encoding="utf-8") as f:
            dup_txt = f.read()
        chk((not ok7) and dup_txt.count("320.0") == 2,
            "重复声明被拒绝且未改动（%s）" % msg7)

        # --- 8. 缺声明时必须拒绝
        miss = os.path.join(tmpdir, "miss.cpp")
        with open(miss, "w", encoding="utf-8") as f:
            f.write("// nothing here\n")
        ok8, msg8 = write_source_constants({"ff_A": 1.0}, miss)
        chk(not ok8, "缺声明被拒绝（%s）" % msg8)

        # --- 9. 参数文档解析 → 写回，端到端（临时文档 + 临时源码副本）
        doc = os.path.join(tmpdir, "doc.md")
        with open(doc, "w", encoding="utf-8") as f:
            f.write("# T\n- 通道 / 电机 ID：`can0` / `2`\n"
                    "- 关节端外环：kp = 320.0 Nm/rad，kd = 15.0 Nm·s/rad\n\n"
                    "| 常数 | 值 | 单位 | 含义 |\n|---|---|---|---|\n"
                    "| ff_A | +1.5 | Nm | x |\n| ff_B | -2.5 | Nm | x |\n"
                    "| ff_C | +3.5 | Nm | x |\n| ff_Fc | +4.5 | Nm | x |\n"
                    "| ff_b | -5.5 | Nm·s/rad | x |\n")
        dc, dm = parse_param_doc(doc)
        chk(dc.get("ff_A") == 1.5 and dc.get("ff_b") == -5.5
            and dm.get("can") == "can0" and dm.get("motor_id") == 2
            and dm.get("kp") == 320.0 and dm.get("kd") == 15.0,
            "文档解析：5 常数 + 通道/ID/kp/kd 全部正确")
        ok9, msg9 = write_source_constants({n: dc[n] for n in FF_NAMES}, copy)
        cw = read_source_constants(copy)
        chk(ok9 and all(abs(cw[n] - dc[n]) < 1e-12 for n in FF_NAMES),
            "文档常数写入源码副本成功（%s）" % msg9)

        # --- 10. 文档只有 4 个常数 → 解析必须整份拒绝（不给半个结果）
        bad_doc = os.path.join(tmpdir, "bad.md")
        with open(bad_doc, "w", encoding="utf-8") as f:
            f.write("| ff_A | +1.0 | Nm | x |\n| ff_B | +2.0 | Nm | x |\n"
                    "| ff_C | +3.0 | Nm | x |\n| ff_Fc | +4.0 | Nm | x |\n")
        dc2, dm2 = parse_param_doc(bad_doc)
        chk(dc2 == {} and dm2.get("missing") == ["ff_b"],
            "文档缺 ff_b → 返回空且指出缺哪个")

    finally:
        shutil.rmtree(tmpdir, ignore_errors=True)

    print("  [构建] cmake %s"
          % (subprocess.run(["cmake", "--version"], capture_output=True)
             .stdout.decode("utf-8", "replace").splitlines() or ["不可用"])[0])
    return ok


def self_test():
    ok = True

    def chk(cond, msg):
        nonlocal ok
        print(("  [OK]   " if cond else "  [FAIL] ") + msg)
        if not cond:
            ok = False

    print("仓库根目录：%s\n" % REPO_ROOT)

    print("[关节档案]")
    for nm, prof in JOINT_PROFILES.items():
        form = {"hi_lo": "0→lo→0→hi→0",
                "pos_ab": "0→+A→0→−A→0（--pos-a/--pos-b）"}.get(
                    prof["p2p_mode"], "0→+A→0→−A→0（--amp）")
        print("  %s：电机 ID=%d  软限位 %+.0f°~%+.0f°  角度参数 %s  "
              "对照轨迹 %s  标零 %s"
              % (nm, prof["motor_id"], prof["joint_min"], prof["joint_max"],
                 prof["scale_flag"], form,
                 "需要（ZERO/SKIP）" if prof["has_encoder_zero"] else "不需要（直驱）"))
        # 源码与两个脚本是必须存在的；轨迹/日志是跑出来的产物，
        # 某个档案还没跑过时缺失属正常，只提示不判失败。
        for key in ("src", "friction", "p2p", "plot"):
            chk(os.path.isfile(prof[key]),
                "  %s/%s -> %s" % (nm, key,
                                   os.path.relpath(prof[key], REPO_ROOT)))
        for key in ("traj", "log"):
            mark = "存在" if os.path.isfile(prof[key]) else "尚未生成"
            print("  [数据]   %s/%s %s -> %s"
                  % (nm, key, mark, os.path.relpath(prof[key], REPO_ROOT)))
        ln2 = source_line_numbers(prof["src"])
        chk(_ff_line_range(prof["src"]) == (ln2.get("ff_A"), ln2.get("ff_b"))
            and ln2.get("ff_A", 0) > 0,
            "  %s 前馈常数行号 %s（扫描自实际源码）"
            % (nm, {k: ln2.get(k) for k in FF_NAMES}))

    print("\n[当前档案 %s]" % CURRENT_JOINT)
    for name, path in ((os.path.basename(TOOL_FRICTION), TOOL_FRICTION),
                       (os.path.basename(TOOL_P2P), TOOL_P2P),
                       ("compute_feedforward.py", TOOL_COMPUTE),
                       (os.path.basename(TOOL_PLOT), TOOL_PLOT),
                       (os.path.basename(SRC_CPP), SRC_CPP)):
        chk(os.path.isfile(path), "%s -> %s" % (name, os.path.relpath(path, REPO_ROOT)))
    chk(os.path.isfile(BIN_MIT),
        "%s %s" % (os.path.relpath(BIN_MIT, REPO_ROOT),
                   "存在" if os.path.isfile(BIN_MIT)
                   else "缺失（需先 cmake --build build -j）"))

    print("\n[源码常量]")
    c = read_source_constants()
    for k in ("kp_joint", "kd_joint", "ff_A", "ff_B", "ff_C", "ff_Fc", "ff_b"):
        chk(k in c, "%s = %s" % (k, c.get(k)))
    ln = source_line_numbers()
    chk(ln.get("ff_A") == FF_LINE_RANGE[0] and ln.get("ff_b") == FF_LINE_RANGE[1],
        "前馈常数行号 %s（文档约定 %d~%d）"
        % ({k: ln.get(k) for k in ("ff_A", "ff_b")}, *FF_LINE_RANGE))

    print("\n[轨迹]")
    t = analyze_trajectory(TRAJ_PATH)
    if "error" in t:
        print("  [数据]   %s（先在本档案下点步骤①生成）" % t["error"])
    else:
        chk(True, "轨迹 %d 样点 / %.3f s / %.2f ms / %.2f°~%.2f°"
            % (t["samples"], t["duration_s"], t["dt_ms"],
               t["pos_deg"][0], t["pos_deg"][1]))
        prof = JOINT_PROFILES[CURRENT_JOINT]
        ph = t["pos_deg"]
        chk(prof["joint_min"] <= ph[0] and ph[1] <= prof["joint_max"],
            "位置 %.2f°~%.2f° 在软限位 %+.0f°~%+.0f° 内"
            % (ph[0], ph[1], prof["joint_min"], prof["joint_max"]))
        print("  类型判定：%s（零速 %.1f%%，最长常值速度段 %d 样点）"
              % ("辨识轨迹" if looks_like_identify(t) else "对照组轨迹",
                 100.0 * t["zero_frac"], t["plateau_samples"]))

    print("\n[辨识/对照轨迹区分]")
    # 两条已存在的历史轨迹做交叉验证：v7 辨识轨迹应判为辨识，p2p 应判为对照
    v7 = os.path.join(REPO_ROOT, "data_logger", "trajectories",
                      "p_joint_trajectory_v7_identify.csv")
    if os.path.isfile(v7):
        ti = analyze_trajectory(v7)
        chk("error" not in ti and looks_like_identify(ti),
            "v7 辨识轨迹判为「辨识」（最长常值速度段 %d 样点）"
            % ti.get("plateau_samples", -1))
    v7log = os.path.join(REPO_ROOT, "data_logger", "measurements",
                         "p_joint_mit_test_log_v7_identify.csv")
    if os.path.isfile(v7log):
        li = analyze_log(v7log)
        chk("error" not in li and looks_like_identify(li),
            "v7 辨识日志判为「辨识」（最长常值速度段 %d 样点）"
            % li.get("plateau_samples", -1))
    lp = analyze_log(LOG_PATH)
    if "error" not in lp:
        print("  当前 %s：%s（最长常值速度段 %d 样点）"
              % (os.path.basename(LOG_PATH),
                 "辨识" if looks_like_identify(lp) else "对照组",
                 lp.get("plateau_samples", -1)))

    print("\n[离线调用工具 --help]")
    helps = [("compute_feedforward", [sys.executable, TOOL_COMPUTE, "--help"])]
    for jn, prof in JOINT_PROFILES.items():
        helps.append(("%s/%s" % (jn, os.path.basename(prof["friction"])),
                      [sys.executable, prof["friction"], "--help"]))
        helps.append(("%s/%s" % (jn, os.path.basename(prof["p2p"])),
                      [sys.executable, prof["p2p"], "--help"]))
        b = os.path.join(BUILD_DIR,
                         os.path.splitext(os.path.basename(prof["src"]))[0])
        if os.path.exists(b):
            helps.append(("%s/%s" % (jn, os.path.basename(b)), [b, "--help"]))
        else:
            print("  [数据]   %s/%s 尚未编译，跳过" % (jn, os.path.basename(b)))
    for name, cmd in helps:
        try:
            r = subprocess.run(cmd, cwd=REPO_ROOT, capture_output=True, timeout=60)
            chk(r.returncode == 0, "%s --help 退出码 %d" % (name, r.returncode))
        except Exception as exc:
            chk(False, "%s --help 失败：%r" % (name, exc))

    print("\n[参数库 / 文档]")
    db = load_param_db()
    print("  参数库 %s：%d 条记录"
          % (os.path.relpath(PARAM_DB, REPO_ROOT), len(db)))
    print("  文档目录 %s：%s"
          % (os.path.relpath(DOC_DIR, REPO_ROOT),
             "存在" if os.path.isdir(DOC_DIR) else "未创建（首次写文档时创建）"))

    print("\n[代码块生成]")
    snip = cpp_snippet(c)
    print(snip if snip else "  [FAIL] 代码块为空")
    chk(bool(snip) and all(k in snip for k in ("ff_A", "ff_B", "ff_C", "ff_Fc", "ff_b")),
        "cpp_snippet 含 5 个常数")

    print("\n[源码写回（只在临时副本上做，绝不碰真源码）]")
    if not _self_test_write():
        ok = False

    print("\n[PyQt5 可用性]")
    try:
        import PyQt5.QtWidgets  # noqa: F401
        from PyQt5.QtCore import QT_VERSION_STR, PYQT_VERSION_STR
        chk(True, "Qt %s / PyQt %s" % (QT_VERSION_STR, PYQT_VERSION_STR))
    except Exception as exc:
        chk(False, "PyQt5 导入失败：%r" % (exc,))

    print("\n%s" % ("全部通过" if ok else "存在失败项"))
    return 0 if ok else 1


def main():
    if "--self-test" in sys.argv[1:]:
        return self_test()
    try:
        from PyQt5 import QtWidgets
    except ImportError:
        sys.stderr.write("缺少 PyQt5。安装：sudo apt install python3-pyqt5\n")
        return 2
    MainWindow, _ = build_ui()
    app = QtWidgets.QApplication(sys.argv)
    app.setApplicationName("关节前馈力辨识流程")
    win = MainWindow()
    win.show()
    return app.exec_()


if __name__ == "__main__":
    sys.exit(main())