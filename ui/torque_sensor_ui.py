#!/usr/bin/env python3
"""坤维 HIT 扭矩传感器上位机 UI（PyQt5 + pyqtgraph）。

协议：information/torque/CAN-2Frames-Torque and Voltage-HIT-V2.0.pdf
与 C++ 封装（src/torque/torque_sensor.cpp）同一套协议，此处用 Python
socketCAN 直接实现，不依赖 C++ 二进制。

功能
----
  * 按钮/下拉选择：CAN 通道（can0~can5）、通讯波特率（250k/500k/1M）、
    Rx/Tx CAN ID（默认 0x10/0x15）、采样模式（单次 / 100/200/250/400Hz 连续）
  * 「连接」只打开 socket —— CAN 口必须先在终端 up（需要 root）：
        sudo ./build/bin/kcanctl up can0 1000000
    UI 会把这条命令显示在日志区，照抄即可。
  * 实时曲线：扭矩 Nm（减零偏）、扭矩原始值 Nm、桥压 mV/V，
    三条曲线可独立勾选；滚动时间窗 10/30/60s 可选；暂停/继续显示。
  * 零偏校准：空载静止时采 N 个样本取平均（默认 100）。
  * CSV 记录：采集中随时开始/停止落盘，文件在
    data_logger/logs/torque/torque_ui_<时间戳>.csv。
  * 统计栏：当前 / 最小 / 最大 / 均值（本次采集会话内，可清零）。
  * 危险项（默认折叠锁定）：改波特率 0x50、改 ID 0xDE。
    执行前二次确认；执行后传感器立即用新参数，UI 自动把选择框切到
    新值并要求重连。总线只允许挂一个传感器时才可改 ID。

实时性
------
接收线程 1kHz 内部采样、CAN 上按所选输出率成对回帧（0xAA 扭矩 + 0xBB
桥压，靠 byte0 同步数配对）。接收线程解析后入队，GUI 定时器 30Hz 批量
取走追加到环形缓冲，pyqtgraph 重绘 —— 曲线延迟约 30~60ms，采样率显示
来自接收线程每秒配对计数，不丢帧。

用法
----
    python3 ui/torque_sensor_ui.py              # 启动图形界面
    python3 ui/torque_sensor_ui.py --self-test  # 离线自检（协议帧/解析/配对）

依赖：python3-pyqt5、pyqtgraph、numpy
    sudo apt install python3-pyqt5
    pip install --user --break-system-packages pyqtgraph
"""

from __future__ import annotations

import argparse
import collections
import csv
import datetime
import math
import os
import socket
import struct
import sys
import threading
import time

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))

# ---------------------------------------------------------------------------
# 协议层（纯逻辑，无 Qt / 无 socket 依赖，便于 --self-test）
# ---------------------------------------------------------------------------

BITRATES = [("250 kbps", 250000), ("500 kbps", 500000), ("1 Mbps（出厂）", 1000000)]
OUTPUT_RATES = [("100 Hz", 0x00, 100), ("200 Hz", 0x01, 200),
                ("250 Hz", 0x02, 250), ("400 Hz", 0x03, 400)]
BAUD_CODES = [("250 kbps", 0x00, 250000), ("500 kbps", 0x01, 500000),
            ("1 Mbps", 0x02, 1000000)]


def cmd_single() -> bytes:
    return bytes([0x49, 0xAA, 0x0D, 0x0A])


def cmd_continuous(rate_code: int) -> bytes:
    return bytes([0x48, 0xAA, rate_code & 0xFF, 0x0D, 0x0A])


def cmd_stop() -> bytes:
    return bytes([0x43, 0xAA, 0x0D, 0x0A])


def cmd_set_baud(code: int) -> bytes:
    return bytes([0x50, 0xAA, code & 0xFF, 0x0D, 0x0A])


def cmd_set_id(new_rx: int, new_tx: int) -> bytes:
    return bytes([0xDE, 0xAA,
                  (new_rx >> 8) & 0xFF, new_rx & 0xFF,
                  (new_tx >> 8) & 0xFF, new_tx & 0xFF,
                  0x0D, 0x0A])


def pack_can_frame(can_id: int, payload: bytes) -> bytes:
    """SocketCAN 经典帧 struct can_frame：<IB3x8s，16 字节。"""
    data = payload[:8].ljust(8, b"\x00")
    return struct.pack("=IB3x8s", can_id & 0x7FF, len(payload), data)


def unpack_can_frame(buf: bytes):
    """返回 (can_id, dlc, data_bytes) 或 None。"""
    if len(buf) < 16:
        return None
    can_id, dlc, data = struct.unpack("=IB3x8s", buf[:16])
    return can_id & 0x1FFFFFFF, dlc, data


def decode_payload(payload: bytes):
    """解析 7 字节回复帧。

    返回 (sync, kind, value)：kind='torque'（0xAA，Nm）或 'bridge'
    （0xBB，mV/V）；格式不符返回 None。
    """
    if len(payload) < 7:
        return None
    sync = payload[0]
    if payload[1] not in (0x48, 0x49):
        return None
    kind_byte = payload[2]
    if kind_byte == 0xAA:
        kind = "torque"
    elif kind_byte == 0xBB:
        kind = "bridge"
    else:
        return None
    value = struct.unpack("<f", payload[3:7])[0]
    if not math.isfinite(value):
        return None
    return sync, kind, value


class PairAssembler:
    """按 byte0 同步数把 0xAA/0xBB 两帧配成一次采样（与 C++ 封装同口径）。"""

    def __init__(self):
        self.pending = {}          # sync -> {"torque": v, "bridge": v, "t": t}
        self.last_emit_sync = None

    def feed(self, sync: int, kind: str, value: float, t: float):
        """喂一帧；配对完成返回 (t, sync, torque, bridge)，否则 None。"""
        slot = self.pending.get(sync)
        if slot is None:
            # 只保留最近 4 个同步数的槽位，防旧帧堆积
            if len(self.pending) >= 4:
                oldest = min(self.pending, key=lambda s: self.pending[s]["t"])
                self.pending.pop(oldest, None)
            slot = {}
            self.pending[sync] = slot
        slot[kind] = value
        slot["t"] = t
        if "torque" in slot and "bridge" in slot:
            self.pending.pop(sync, None)
            self.last_emit_sync = sync
            return t, sync, slot["torque"], slot["bridge"]
        return None


class ZeroCalib:
    """采 N 个样本平均做零偏；与 C++ startZeroCalib 同口径。"""

    def __init__(self):
        self.active = False
        self.target = 0
        self.samples = []
        self.offset_nm = 0.0

    def start(self, n: int):
        self.active = True
        self.target = max(1, n)
        self.samples = []

    def feed(self, torque_raw: float):
        """返回 True 表示本次采样后校准完成。"""
        if not self.active:
            return False
        self.samples.append(torque_raw)
        if len(self.samples) >= self.target:
            self.offset_nm = sum(self.samples) / len(self.samples)
            self.active = False
            return True
        return False

    def clear(self):
        self.active = False
        self.offset_nm = 0.0


# ---------------------------------------------------------------------------
# CAN 接收/发送（后台线程）
# ---------------------------------------------------------------------------

class SensorLink:
    """socketCAN 连接 + 接收线程。sample 回调在接收线程里调用。"""

    CAN_FRAME_SIZE = 16

    def __init__(self):
        self.sock = None
        self.rx_id = 0x10
        self.tx_id = 0x15
        self.ifname = ""
        self._rx_thread = None
        self._stop_evt = threading.Event()
        self._send_lock = threading.Lock()
        self.assembler = PairAssembler()
        self.on_sample = None          # fn(t, sync, torque_raw, bridge)
        self.on_error = None           # fn(msg)
        self._sps_lock = threading.Lock()
        self._sps_count = 0
        self._sps_window_start = time.monotonic()
        self._sps_value = 0
        self.frames_seen = 0
        self.last_frame_t = 0.0

    # -- 连接管理 ----------------------------------------------------------
    def open(self, ifname: str, rx_id: int, tx_id: int):
        self.close()
        self.rx_id, self.tx_id, self.ifname = rx_id, tx_id, ifname
        s = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
        try:
            s.bind((ifname,))
            # 内核过滤：只收 tx_id 的标准帧，电机帧不进用户态
            rfilter = struct.pack("=II", tx_id & 0x7FF, 0x7FF)
            s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER, rfilter)
            s.settimeout(0.2)
        except OSError:
            s.close()
            raise
        self.sock = s
        self.assembler = PairAssembler()
        self.frames_seen = 0
        self._stop_evt.clear()
        self._rx_thread = threading.Thread(target=self._rx_loop, daemon=True,
                                           name="torque-rx")
        self._rx_thread.start()

    def close(self):
        self._stop_evt.set()
        if self._rx_thread is not None:
            self._rx_thread.join(timeout=1.0)
            self._rx_thread = None
        if self.sock is not None:
            try:
                self.sock.close()
            except OSError:
                pass
            self.sock = None

    @property
    def connected(self) -> bool:
        return self.sock is not None

    # -- 发送 --------------------------------------------------------------
    def send_payload(self, payload: bytes) -> bool:
        if self.sock is None:
            return False
        frame = pack_can_frame(self.rx_id, payload)
        with self._send_lock:
            try:
                self.sock.send(frame)
                return True
            except OSError as exc:
                if self.on_error:
                    self.on_error("CAN 发送失败：%s" % exc)
                return False

    # -- 接收线程 ----------------------------------------------------------
    def _rx_loop(self):
        while not self._stop_evt.is_set():
            try:
                buf = self.sock.recv(self.CAN_FRAME_SIZE)
            except socket.timeout:
                continue
            except OSError:
                if not self._stop_evt.is_set() and self.on_error:
                    self.on_error("CAN 接收失败（设备拔出？）")
                return
            parsed = unpack_can_frame(buf)
            if parsed is None:
                continue
            can_id, dlc, data = parsed
            if can_id != self.tx_id or dlc != 7:
                continue
            dec = decode_payload(data[:7])
            if dec is None:
                continue
            now = time.monotonic()
            self.frames_seen += 1
            self.last_frame_t = now
            sync, kind, value = dec
            sample = self.assembler.feed(sync, kind, value, now)
            if sample is not None:
                with self._sps_lock:
                    self._sps_count += 1
                    elapsed = now - self._sps_window_start
                    if elapsed >= 1.0:
                        self._sps_value = int(round(self._sps_count / elapsed))
                        self._sps_count = 0
                        self._sps_window_start = now
                if self.on_sample:
                    self.on_sample(*sample)

    def samples_per_second(self) -> int:
        with self._sps_lock:
            # 超过 1.5s 没有新配对样本就认为流已停
            if time.monotonic() - self._sps_window_start > 1.5 and self._sps_count == 0:
                return 0
            return self._sps_value


# ---------------------------------------------------------------------------
# 离线自检
# ---------------------------------------------------------------------------

def self_test() -> int:
    ok = True

    def chk(cond, label):
        nonlocal ok
        print("  [%s] %s" % ("PASS" if cond else "FAIL", label))
        if not cond:
            ok = False

    print("== 协议帧组装 ==")
    chk(cmd_single() == bytes.fromhex("49AA0D0A"), "单次 49 AA 0D 0A")
    chk(cmd_continuous(0x03) == bytes.fromhex("48AA030D0A"), "连续400Hz 48 AA 03 0D 0A")
    chk(cmd_stop() == bytes.fromhex("43AA0D0A"), "停止 43 AA 0D 0A")
    chk(cmd_set_baud(0x01) == bytes.fromhex("50AA010D0A"), "改波特率500k 50 AA 01 0D 0A")
    chk(cmd_set_id(0x20, 0x25) == bytes.fromhex("DEAA002000250D0A"),
        "改ID 0x20/0x25 DE AA 0020 0025 0D 0A（大端）")

    print("== SocketCAN 帧封装 ==")
    frame = pack_can_frame(0x10, cmd_single())
    chk(len(frame) == 16, "can_frame 16 字节")
    cid, dlc, data = unpack_can_frame(frame)
    chk(cid == 0x10 and dlc == 4 and data[:4] == cmd_single(), "封装/解包往返一致")

    print("== 回复帧解析 ==")
    tq = struct.pack("<f", 1.25)
    payload = bytes([0x37, 0x48, 0xAA]) + tq
    dec = decode_payload(payload)
    chk(dec == (0x37, "torque", 1.25), "0xAA 扭矩 float 小端")
    br = struct.pack("<f", 0.5)
    dec = decode_payload(bytes([0x37, 0x48, 0xBB]) + br)
    chk(dec == (0x37, "bridge", 0.5), "0xBB 桥压 float 小端")
    chk(decode_payload(bytes([0x00, 0x48, 0xCC]) + tq) is None, "非法类型字节拒绝")
    chk(decode_payload(bytes([0x00, 0x49, 0xAA]) + struct.pack("<f", float("nan"))) is None,
        "NaN 拒绝")

    print("== 同步数配对 ==")
    asm = PairAssembler()
    chk(asm.feed(0x10, "torque", 1.0, 0.0) is None, "半帧不产出")
    out = asm.feed(0x10, "bridge", 0.5, 0.001)
    chk(out == (0.001, 0x10, 1.0, 0.5), "同同步数配对成功")
    chk(asm.feed(0x11, "bridge", 0.4, 0.01) is None, "乱序半帧不产出")
    out = asm.feed(0x11, "torque", 2.0, 0.011)
    chk(out == (0.011, 0x11, 2.0, 0.4), "乱序到达也能配对")
    # 同步数回绕 0xFF -> 0x00
    asm2 = PairAssembler()
    asm2.feed(0xFF, "torque", 3.0, 1.0)
    out = asm2.feed(0xFF, "bridge", 0.3, 1.001)
    chk(out is not None and out[1] == 0xFF, "0xFF 同步数正常")
    asm2.feed(0x00, "torque", 4.0, 1.01)
    out = asm2.feed(0x00, "bridge", 0.2, 1.011)
    chk(out is not None and out[1] == 0x00, "回绕到 0x00 正常")

    print("== 零偏校准 ==")
    zc = ZeroCalib()
    zc.start(4)
    done = [zc.feed(v) for v in (0.10, 0.12, 0.11, 0.13)]
    chk(done == [False, False, False, True], "第 N 个样本触发完成")
    chk(abs(zc.offset_nm - 0.115) < 1e-9, "零偏 = 平均值")
    zc.clear()
    chk(zc.offset_nm == 0.0 and not zc.active, "clear 归零")

    print("== 运行环境 ==")
    try:
        import PyQt5.QtCore  # noqa: F401
        chk(True, "PyQt5 可用")
    except ImportError as exc:
        chk(False, "PyQt5 导入失败：%r" % exc)
    try:
        import pyqtgraph  # noqa: F401
        chk(True, "pyqtgraph %s" % pyqtgraph.__version__)
    except ImportError as exc:
        chk(False, "pyqtgraph 导入失败：%r（pip install --user --break-system-packages pyqtgraph）" % exc)
    try:
        import numpy  # noqa: F401
        chk(True, "numpy 可用")
    except ImportError as exc:
        chk(False, "numpy 导入失败：%r" % exc)
    chk(hasattr(socket, "AF_CAN"), "内核支持 SocketCAN")

    print("\n自检%s" % ("全部通过 ✔" if ok else "存在失败 ✘"))
    return 0 if ok else 1


# ---------------------------------------------------------------------------
# GUI
# ---------------------------------------------------------------------------

def run_gui() -> int:
    from PyQt5 import QtCore, QtGui, QtWidgets
    import numpy as np
    import pyqtgraph as pg

    pg.setConfigOptions(antialias=False, background="w", foreground="k")

    WINDOW_CHOICES = [("10 s", 10.0), ("30 s", 30.0), ("60 s", 60.0)]
    REFRESH_MS = 33          # GUI 重绘 ~30Hz
    MAX_POINTS = 400 * 70    # 环形缓冲上限：400Hz × 70s

    class MainWindow(QtWidgets.QMainWindow):
        sample_signal = QtCore.pyqtSignal(float, int, float, float)
        error_signal = QtCore.pyqtSignal(str)

        def __init__(self):
            super().__init__()
            self.setWindowTitle("坤维 HIT 扭矩传感器上位机")
            self.resize(1180, 760)

            self.link = SensorLink()
            self.link.on_sample = lambda t, s, tq, br: self.sample_signal.emit(t, s, tq, br)
            self.link.on_error = lambda msg: self.error_signal.emit(msg)
            self.zero = ZeroCalib()

            # 曲线环形缓冲（相对时间秒）
            self.t0 = None
            self.buf_t = collections.deque(maxlen=MAX_POINTS)
            self.buf_tq = collections.deque(maxlen=MAX_POINTS)
            self.buf_raw = collections.deque(maxlen=MAX_POINTS)
            self.buf_br = collections.deque(maxlen=MAX_POINTS)
            self.data_lock = threading.Lock()
            self.paused = False
            self.pause_at = 0.0

            # 统计（本次会话）
            self.stat_n = 0
            self.stat_min = float("inf")
            self.stat_max = float("-inf")
            self.stat_sum = 0.0
            self.last_tq = None

            # CSV
            self.csv_file = None
            self.csv_writer = None
            self.csv_rows = 0

            # 单次读取等待
            self.single_wait_evt = threading.Event()
            self.single_result = None

            # 连续输出状态
            self.streaming = False
            self.target_hz = 0

            self._build_ui()

            self.sample_signal.connect(self._on_sample_gui)
            self.error_signal.connect(self._on_link_error)

            self.timer = QtCore.QTimer(self)
            self.timer.timeout.connect(self._refresh)
            self.timer.start(REFRESH_MS)

            self._log("就绪。先在终端打开通道（需要 root）：")
            self._log("    sudo ./build/bin/kcanctl up can0 1000000")
            self._log("再点「连接」。接线注意：共地 + 传感器端 CAN_H–CAN_L 并 120Ω。")

        # -- UI 搭建 --------------------------------------------------------
        def _build_ui(self):
            central = QtWidgets.QWidget()
            self.setCentralWidget(central)
            root = QtWidgets.QVBoxLayout(central)

            # 顶部：连接参数区
            conn_box = QtWidgets.QGroupBox("连接参数（断开状态下可改）")
            grid = QtWidgets.QGridLayout(conn_box)

            grid.addWidget(QtWidgets.QLabel("CAN 通道"), 0, 0)
            self.cmb_can = QtWidgets.QComboBox()
            self.cmb_can.addItems(["can%d" % i for i in range(6)])
            grid.addWidget(self.cmb_can, 0, 1)

            grid.addWidget(QtWidgets.QLabel("波特率"), 0, 2)
            self.cmb_baud = QtWidgets.QComboBox()
            for label, _ in BITRATES:
                self.cmb_baud.addItem(label)
            self.cmb_baud.setCurrentIndex(2)  # 出厂 1M
            grid.addWidget(self.cmb_baud, 0, 3)

            grid.addWidget(QtWidgets.QLabel("Rx ID（命令）"), 0, 4)
            self.ed_rx = QtWidgets.QLineEdit("0x10")
            self.ed_rx.setMaximumWidth(80)
            grid.addWidget(self.ed_rx, 0, 5)

            grid.addWidget(QtWidgets.QLabel("Tx ID（回复）"), 0, 6)
            self.ed_tx = QtWidgets.QLineEdit("0x15")
            self.ed_tx.setMaximumWidth(80)
            grid.addWidget(self.ed_tx, 0, 7)

            self.btn_conn = QtWidgets.QPushButton("连接")
            self.btn_conn.clicked.connect(self._toggle_connect)
            grid.addWidget(self.btn_conn, 0, 8)

            self.lbl_conn = QtWidgets.QLabel("● 未连接")
            self.lbl_conn.setStyleSheet("color: gray; font-weight: bold;")
            grid.addWidget(self.lbl_conn, 0, 9)

            root.addWidget(conn_box)

            # 第二行：采集控制区
            acq_box = QtWidgets.QGroupBox("采集控制")
            h = QtWidgets.QHBoxLayout(acq_box)

            h.addWidget(QtWidgets.QLabel("采样模式"))
            self.cmb_rate = QtWidgets.QComboBox()
            for label, _, _ in OUTPUT_RATES:
                self.cmb_rate.addItem(label)
            h.addWidget(self.cmb_rate)

            self.btn_start = QtWidgets.QPushButton("开始连续采集")
            self.btn_start.clicked.connect(self._start_stream)
            h.addWidget(self.btn_start)

            self.btn_stop = QtWidgets.QPushButton("停止输出")
            self.btn_stop.clicked.connect(self._stop_stream)
            h.addWidget(self.btn_stop)

            self.btn_single = QtWidgets.QPushButton("单次读取")
            self.btn_single.clicked.connect(self._single_read)
            h.addWidget(self.btn_single)

            h.addWidget(self._vline())

            self.btn_zero = QtWidgets.QPushButton("零偏校准")
            self.btn_zero.setToolTip("空载静止时点击：采 N 个样本取平均作为零偏")
            self.btn_zero.clicked.connect(self._start_zero)
            h.addWidget(self.btn_zero)

            self.spn_calib = QtWidgets.QSpinBox()
            self.spn_calib.setRange(10, 2000)
            self.spn_calib.setValue(100)
            self.spn_calib.setSuffix(" 样本")
            h.addWidget(self.spn_calib)

            self.btn_zero_clear = QtWidgets.QPushButton("清除零偏")
            self.btn_zero_clear.clicked.connect(self._clear_zero)
            h.addWidget(self.btn_zero_clear)

            self.lbl_zero = QtWidgets.QLabel("零偏 0.0000 Nm")
            h.addWidget(self.lbl_zero)

            h.addWidget(self._vline())

            self.btn_csv = QtWidgets.QPushButton("开始记录 CSV")
            self.btn_csv.setCheckable(True)
            self.btn_csv.clicked.connect(self._toggle_csv)
            h.addWidget(self.btn_csv)

            h.addStretch(1)
            root.addWidget(acq_box)

            # 第三行：曲线选项
            plot_opt = QtWidgets.QHBoxLayout()
            self.chk_tq = QtWidgets.QCheckBox("扭矩 Nm（减零偏）")
            self.chk_tq.setChecked(True)
            self.chk_raw = QtWidgets.QCheckBox("扭矩原始值 Nm")
            self.chk_br = QtWidgets.QCheckBox("桥压 mV/V")
            self.chk_br.setChecked(True)
            for c in (self.chk_tq, self.chk_raw, self.chk_br):
                plot_opt.addWidget(c)
                c.stateChanged.connect(lambda _: self._dirty())

            plot_opt.addWidget(self._vline())
            plot_opt.addWidget(QtWidgets.QLabel("时间窗"))
            self.cmb_window = QtWidgets.QComboBox()
            for label, _ in WINDOW_CHOICES:
                self.cmb_window.addItem(label)
            plot_opt.addWidget(self.cmb_window)

            self.btn_pause = QtWidgets.QPushButton("暂停曲线")
            self.btn_pause.setCheckable(True)
            self.btn_pause.clicked.connect(self._toggle_pause)
            plot_opt.addWidget(self.btn_pause)

            self.btn_clear = QtWidgets.QPushButton("清空曲线/统计")
            self.btn_clear.clicked.connect(self._clear_buffers)
            plot_opt.addWidget(self.btn_clear)

            plot_opt.addStretch(1)
            self.lbl_sps = QtWidgets.QLabel("采样率 -- 对/s")
            self.lbl_sps.setStyleSheet("font-weight: bold;")
            plot_opt.addWidget(self.lbl_sps)
            root.addLayout(plot_opt)

            # 曲线区：上扭矩下桥压，共享 X 轴
            self.plot_tq = pg.PlotWidget()
            self.plot_tq.setLabel("left", "扭矩", units="Nm")
            self.plot_tq.showGrid(x=True, y=True, alpha=0.3)
            self.plot_tq.addLegend(offset=(10, 10))
            self.curve_tq = self.plot_tq.plot(pen=pg.mkPen("#d62728", width=2), name="扭矩(减零偏)")
            self.curve_raw = self.plot_tq.plot(pen=pg.mkPen("#1f77b4", width=1,
                                             style=QtCore.Qt.DashLine), name="原始值")

            self.plot_br = pg.PlotWidget()
            self.plot_br.setLabel("left", "桥压", units="mV/V")
            self.plot_br.setLabel("bottom", "时间", units="s")
            self.plot_br.showGrid(x=True, y=True, alpha=0.3)
            self.plot_br.setXLink(self.plot_tq)
            self.curve_br = self.plot_br.plot(pen=pg.mkPen("#2ca02c", width=2))
            self.plot_tq.getPlotItem().hideAxis("bottom")

            root.addWidget(self.plot_tq, stretch=3)
            root.addWidget(self.plot_br, stretch=2)

            # 统计栏
            stats = QtWidgets.QHBoxLayout()
            self.lbl_cur = QtWidgets.QLabel("当前 -- Nm")
            self.lbl_cur.setStyleSheet("font-size: 16px; font-weight: bold; color: #d62728;")
            self.lbl_min = QtWidgets.QLabel("最小 --")
            self.lbl_max = QtWidgets.QLabel("最大 --")
            self.lbl_avg = QtWidgets.QLabel("均值 --")
            self.lbl_br = QtWidgets.QLabel("桥压 -- mV/V")
            self.lbl_n = QtWidgets.QLabel("样本 0")
            for w in (self.lbl_cur, self.lbl_min, self.lbl_max, self.lbl_avg,
                      self.lbl_br, self.lbl_n):
                stats.addWidget(w)
            stats.addStretch(1)
            root.addLayout(stats)

            # 危险项（折叠）
            self.cfg_box = QtWidgets.QGroupBox("危险配置项（改波特率 / 改 ID —— 默认锁定）")
            self.cfg_box.setCheckable(True)
            self.cfg_box.setChecked(False)
            cg = QtWidgets.QHBoxLayout(self.cfg_box)
            cg.addWidget(QtWidgets.QLabel("新波特率"))
            self.cmb_new_baud = QtWidgets.QComboBox()
            for label, _, _ in BAUD_CODES:
                self.cmb_new_baud.addItem(label)
            cg.addWidget(self.cmb_new_baud)
            self.btn_set_baud = QtWidgets.QPushButton("写入波特率 (0x50)")
            self.btn_set_baud.clicked.connect(self._set_baud)
            cg.addWidget(self.btn_set_baud)
            cg.addWidget(self._vline())
            cg.addWidget(QtWidgets.QLabel("新 Rx"))
            self.ed_new_rx = QtWidgets.QLineEdit("0x10")
            self.ed_new_rx.setMaximumWidth(70)
            cg.addWidget(self.ed_new_rx)
            cg.addWidget(QtWidgets.QLabel("新 Tx"))
            self.ed_new_tx = QtWidgets.QLineEdit("0x15")
            self.ed_new_tx.setMaximumWidth(70)
            cg.addWidget(self.ed_new_tx)
            self.btn_set_id = QtWidgets.QPushButton("写入 ID (0xDE)")
            self.btn_set_id.clicked.connect(self._set_id)
            cg.addWidget(self.btn_set_id)
            cg.addStretch(1)
            root.addWidget(self.cfg_box)

            # 日志区
            self.txt_log = QtWidgets.QPlainTextEdit()
            self.txt_log.setReadOnly(True)
            self.txt_log.setMaximumBlockCount(500)
            self.txt_log.setFixedHeight(110)
            f = QtGui.QFont("Monospace")
            f.setStyleHint(QtGui.QFont.TypeWriter)
            self.txt_log.setFont(f)
            root.addWidget(self.txt_log)

            self._update_buttons()

        @staticmethod
        def _vline():
            line = QtWidgets.QFrame()
            line.setFrameShape(QtWidgets.QFrame.VLine)
            line.setFrameShadow(QtWidgets.QFrame.Sunken)
            return line

        # -- 工具 ------------------------------------------------------------
        def _log(self, msg: str):
            stamp = datetime.datetime.now().strftime("%H:%M:%S")
            self.txt_log.appendPlainText("[%s] %s" % (stamp, msg))

        def _dirty(self):
            pass  # 勾选变化下一拍刷新自然生效

        @staticmethod
        def _parse_id(text: str):
            try:
                v = int(text.strip(), 16 if text.strip().lower().startswith("0x") else 16)
            except ValueError:
                return None
            if 0x001 <= v <= 0x7FF:
                return v
            return None

        def _update_buttons(self):
            conn = self.link.connected
            self.btn_conn.setText("断开" if conn else "连接")
            for w in (self.cmb_can, self.cmb_baud, self.ed_rx, self.ed_tx):
                w.setEnabled(not conn)
            self.btn_start.setEnabled(conn and not self.streaming)
            self.btn_stop.setEnabled(conn and self.streaming)
            self.btn_single.setEnabled(conn and not self.streaming)
            self.cmb_rate.setEnabled(conn and not self.streaming)
            self.btn_zero.setEnabled(conn and self.streaming and not self.zero.active)
            self.btn_zero_clear.setEnabled(conn and not self.zero.active)
            self.btn_csv.setEnabled(conn)
            self.cfg_box.setEnabled(conn and not self.streaming)
            if conn:
                self.lbl_conn.setText("● 已连接 %s" % self.link.ifname)
                self.lbl_conn.setStyleSheet("color: green; font-weight: bold;")
            else:
                self.lbl_conn.setText("● 未连接")
                self.lbl_conn.setStyleSheet("color: gray; font-weight: bold;")

        # -- 连接 ------------------------------------------------------------
        def _toggle_connect(self):
            if self.link.connected:
                self._shutdown_stream(send_stop=True)
                self.link.close()
                self._log("已断开。")
                self._update_buttons()
                return
            rx = self._parse_id(self.ed_rx.text())
            tx = self._parse_id(self.ed_tx.text())
            if rx is None or tx is None or rx == tx:
                QtWidgets.QMessageBox.warning(self, "ID 非法",
                                              "Rx/Tx ID 必须是 0x001~0x7FF 且不相等。")
                return
            ifname = self.cmb_can.currentText()
            baud_label, baud = BITRATES[self.cmb_baud.currentIndex()]
            try:
                self.link.open(ifname, rx, tx)
            except OSError as exc:
                QtWidgets.QMessageBox.critical(
                    self, "连接失败",
                    "打开 %s 失败：%s\n\n"
                    "CAN 口需先在终端 up（波特率要与传感器一致，当前选择 %s）：\n"
                    "    sudo ./build/bin/kcanctl up %s %d"
                    % (ifname, exc, baud_label, ifname, baud))
                return
            self._log("已连接 %s（Rx=0x%03X Tx=0x%03X，链路波特率 %s）。"
                      % (ifname, rx, tx, baud_label))
            self._log("提示：链路波特率以终端 kcanctl up 时的值为准，此处选择只用于提示。")
            self._update_buttons()

        # -- 采集 ------------------------------------------------------------
        def _start_stream(self):
            label, code, hz = OUTPUT_RATES[self.cmb_rate.currentIndex()]
            if not self.link.send_payload(cmd_continuous(code)):
                return
            self.streaming = True
            self.target_hz = hz
            self._log("连续采集已启动：%s。" % label)
            self._update_buttons()

        def _stop_stream(self):
            self._shutdown_stream(send_stop=True)
            self._update_buttons()

        def _shutdown_stream(self, send_stop: bool):
            if self.link.connected and send_stop:
                self.link.send_payload(cmd_stop())
                time.sleep(0.02)
            if self.streaming:
                self._log("输出已停止。")
            self.streaming = False
            if self.zero.active:
                self.zero.active = False
                self._log("零偏校准已中止（输出停止）。")
            if self.csv_file is not None:
                self._toggle_csv()  # 关文件

        def _single_read(self):
            self.single_wait_evt.clear()
            self.single_result = None
            if not self.link.send_payload(cmd_single()):
                return

            def wait_and_report():
                if self.single_wait_evt.wait(timeout=0.5):
                    t, sync, raw, br = self.single_result
                    tq = raw - self.zero.offset_nm
                    self.error_signal.emit(
                        "__SINGLE__ 单次读取：扭矩 %.4f Nm（原始 %.4f，零偏 %.4f），"
                        "桥压 %.4f mV/V，sync=0x%02X" % (tq, raw, self.zero.offset_nm, br, sync))
                else:
                    self.error_signal.emit("__SINGLE__ 单次读取超时（500ms 无回复）。"
                                           "检查：通道是否 up / 波特率是否一致 / ID / 接线与共地。")

            threading.Thread(target=wait_and_report, daemon=True).start()

        # -- 零偏 ------------------------------------------------------------
        def _start_zero(self):
            n = self.spn_calib.value()
            self.zero.start(n)
            self._log("零偏校准开始：请保持传感器空载静止，采 %d 个样本…" % n)
            self._update_buttons()
            QtCore.QTimer.singleShot(int(n / max(self.target_hz, 1) * 1000) + 3000,
                                     self._zero_timeout_check)

        def _zero_timeout_check(self):
            if self.zero.active:
                self.zero.active = False
                self._log("零偏校准超时中止（样本不足）。确认连续采集在跑且有数据。")
                self._update_buttons()

        def _clear_zero(self):
            self.zero.clear()
            self.lbl_zero.setText("零偏 0.0000 Nm")
            self._log("零偏已清除。")

        # -- CSV -------------------------------------------------------------
        def _toggle_csv(self):
            if self.csv_file is None:
                if not self.btn_csv.isChecked():
                    self.btn_csv.setChecked(False)
                    return
                outdir = os.path.join(REPO_ROOT, "data_logger", "logs", "torque")
                os.makedirs(outdir, exist_ok=True)
                stamp = datetime.datetime.now().strftime("%Y%m%d_%H%M%S")
                path = os.path.join(outdir, "torque_ui_%s.csv" % stamp)
                try:
                    self.csv_file = open(path, "w", newline="")
                except OSError as exc:
                    self._log("CSV 打开失败：%s" % exc)
                    self.btn_csv.setChecked(False)
                    return
                self.csv_writer = csv.writer(self.csv_file)
                self.csv_writer.writerow(
                    ["timestamp_s", "sync", "torque_nm", "torque_raw_nm",
                     "bridge_mv_per_v", "zero_offset_nm"])
                self.csv_rows = 0
                self.btn_csv.setText("停止记录 CSV")
                self._log("CSV 记录中 → %s" % path)
            else:
                if self.btn_csv.isChecked():
                    # 被 _shutdown_stream 调用时按钮可能仍处 checked
                    self.btn_csv.setChecked(False)
                self.csv_file.close()
                self._log("CSV 已保存：%d 行。" % self.csv_rows)
                self.csv_file = None
                self.csv_writer = None
                self.btn_csv.setText("开始记录 CSV")

        # -- 危险项 ----------------------------------------------------------
        def _confirm_danger(self, title: str, text: str) -> bool:
            box = QtWidgets.QMessageBox(self)
            box.setIcon(QtWidgets.QMessageBox.Warning)
            box.setWindowTitle(title)
            box.setText(text)
            box.setStandardButtons(QtWidgets.QMessageBox.Yes | QtWidgets.QMessageBox.No)
            box.setDefaultButton(QtWidgets.QMessageBox.No)
            if box.exec_() != QtWidgets.QMessageBox.Yes:
                return False
            typed, ok = QtWidgets.QInputDialog.getText(
                self, title, "手工键入大写 WRITE 以确认写入：")
            return ok and typed == "WRITE"

        def _set_baud(self):
            label, code, new_baud = BAUD_CODES[self.cmb_new_baud.currentIndex()]
            if not self._confirm_danger(
                    "改波特率",
                    "将把传感器波特率改为 %s（掉电保存）。\n"
                    "写入后当前链路立即失联，需要：\n"
                    "  1. 点「断开」\n"
                    "  2. 终端：sudo ./build/bin/kcanctl up %s %d\n"
                    "  3. 上方波特率选 %s，再点「连接」"
                    % (label, self.link.ifname, new_baud, label)):
                return
            if self.link.send_payload(cmd_set_baud(code)):
                self._log("已发送改波特率命令 → %s。传感器已切换，请断开并按新波特率重连。" % label)
                idx = next(i for i, (_, b) in enumerate(BITRATES) if b == new_baud)
                self.cmb_baud.setCurrentIndex(idx)
                self._shutdown_stream(send_stop=False)
                self.link.close()
                self._update_buttons()

        def _set_id(self):
            nrx = self._parse_id(self.ed_new_rx.text())
            ntx = self._parse_id(self.ed_new_tx.text())
            if nrx is None or ntx is None or nrx == ntx:
                QtWidgets.QMessageBox.warning(self, "ID 非法",
                                              "新 Rx/Tx 必须是 0x001~0x7FF 且不相等。")
                return
            if not self._confirm_danger(
                    "改 CAN ID",
                    "将把传感器改为 Rx=0x%03X / Tx=0x%03X（掉电保存）。\n"
                    "⚠ 总线上只能挂这一个传感器，否则所有传感器一起被改！\n"
                    "写入后 UI 自动把 ID 选择框切到新值并重连。" % (nrx, ntx)):
                return
            if self.link.send_payload(cmd_set_id(nrx, ntx)):
                self._log("已发送改 ID 命令 → Rx=0x%03X Tx=0x%03X。" % (nrx, ntx))
                self._shutdown_stream(send_stop=False)
                self.link.close()
                self.ed_rx.setText("0x%03X" % nrx)
                self.ed_tx.setText("0x%03X" % ntx)
                self._update_buttons()
                self._log("ID 选择框已切到新值，点「连接」即可用新 ID 通讯。")

        # -- 曲线/统计 -------------------------------------------------------
        def _toggle_pause(self):
            self.paused = self.btn_pause.isChecked()
            self.btn_pause.setText("继续曲线" if self.paused else "暂停曲线")
            if self.paused:
                with self.data_lock:
                    self.pause_at = self.buf_t[-1] if self.buf_t else 0.0
            self._log("曲线显示已%s（采集与记录不受影响）。" % ("暂停" if self.paused else "继续"))

        def _clear_buffers(self):
            with self.data_lock:
                self.buf_t.clear()
                self.buf_tq.clear()
                self.buf_raw.clear()
                self.buf_br.clear()
                self.t0 = None
            self.stat_n = 0
            self.stat_min = float("inf")
            self.stat_max = float("-inf")
            self.stat_sum = 0.0
            self.last_tq = None
            self._log("曲线与统计已清空。")

        # -- 样本处理（GUI 线程，逐样本信号） --------------------------------
        def _on_sample_gui(self, t: float, sync: int, raw: float, br: float):
            # 单次读取等待
            if not self.streaming and self.single_result is None:
                self.single_result = (t, sync, raw, br)
                self.single_wait_evt.set()

            if self.zero.feed(raw):
                self.lbl_zero.setText("零偏 %.4f Nm" % self.zero.offset_nm)
                self._log("零偏校准完成：%.4f Nm（%d 样本平均）。"
                          % (self.zero.offset_nm, self.zero.target))
                self._update_buttons()

            tq = raw - self.zero.offset_nm
            with self.data_lock:
                if self.t0 is None:
                    self.t0 = t
                rel = t - self.t0
                self.buf_t.append(rel)
                self.buf_tq.append(tq)
                self.buf_raw.append(raw)
                self.buf_br.append(br)

            self.stat_n += 1
            self.stat_min = min(self.stat_min, tq)
            self.stat_max = max(self.stat_max, tq)
            self.stat_sum += tq
            self.last_tq = (tq, br)

            if self.csv_writer is not None:
                self.csv_writer.writerow(
                    ["%.6f" % rel, "0x%02X" % sync, "%.6f" % tq,
                     "%.6f" % raw, "%.6f" % br, "%.6f" % self.zero.offset_nm])
                self.csv_rows += 1
                if self.csv_rows % 200 == 0:
                    self.csv_file.flush()

        def _on_link_error(self, msg: str):
            if msg.startswith("__SINGLE__ "):
                self._log(msg[len("__SINGLE__ "):])
                return
            self._log("⚠ " + msg)

        # -- 定时刷新 --------------------------------------------------------
        def _refresh(self):
            if not self.link.connected and self.streaming:
                self.streaming = False
                self._update_buttons()

            with self.data_lock:
                if not self.buf_t:
                    xs = np.empty(0)
                    tq = raw = br = xs
                else:
                    xs = np.fromiter(self.buf_t, dtype=float, count=len(self.buf_t))
                    tq = np.fromiter(self.buf_tq, dtype=float, count=len(self.buf_tq))
                    raw = np.fromiter(self.buf_raw, dtype=float, count=len(self.buf_raw))
                    br = np.fromiter(self.buf_br, dtype=float, count=len(self.buf_br))

            win = WINDOW_CHOICES[self.cmb_window.currentIndex()][1]
            if self.paused:
                right = self.pause_at
            else:
                right = float(xs[-1]) if len(xs) else win
            left = max(0.0, right - win)
            if len(xs):
                i0 = int(np.searchsorted(xs, left))
                xs_v, tq_v, raw_v, br_v = xs[i0:], tq[i0:], raw[i0:], br[i0:]
            else:
                xs_v = tq_v = raw_v = br_v = xs

            self.curve_tq.setData(xs_v, tq_v, connect="finite")
            self.curve_tq.setVisible(self.chk_tq.isChecked())
            self.curve_raw.setData(xs_v, raw_v, connect="finite")
            self.curve_raw.setVisible(self.chk_raw.isChecked())
            self.curve_br.setData(xs_v, br_v, connect="finite")
            self.plot_br.setVisible(self.chk_br.isChecked())
            self.plot_tq.setXRange(left, max(right, left + 1.0), padding=0)

            # 数值/统计
            if self.last_tq is not None:
                cur, brv = self.last_tq
                self.lbl_cur.setText("当前 %+.4f Nm" % cur)
                self.lbl_br.setText("桥压 %.4f mV/V" % brv)
            if self.stat_n:
                self.lbl_min.setText("最小 %+.4f" % self.stat_min)
                self.lbl_max.setText("最大 %+.4f" % self.stat_max)
                self.lbl_avg.setText("均值 %+.4f" % (self.stat_sum / self.stat_n))
                self.lbl_n.setText("样本 %d" % self.stat_n)

            sps = self.link.samples_per_second() if self.link.connected else 0
            if self.streaming:
                self.lbl_sps.setText("采样率 %d 对/s（目标 %d Hz）" % (sps, self.target_hz))
                color = "green" if sps >= self.target_hz * 0.9 else "#d62728"
            else:
                self.lbl_sps.setText("采样率 %d 对/s" % sps)
                color = "black"
            self.lbl_sps.setStyleSheet("font-weight: bold; color: %s;" % color)

        # -- 退出 ------------------------------------------------------------
        def closeEvent(self, event):
            self.timer.stop()
            try:
                self._shutdown_stream(send_stop=True)
            finally:
                self.link.close()
            if self.csv_file is not None:
                self.csv_file.close()
            event.accept()

    app = QtWidgets.QApplication(sys.argv)
    win = MainWindow()
    win.show()
    return app.exec_()


def main() -> int:
    ap = argparse.ArgumentParser(description="坤维 HIT 扭矩传感器上位机 UI")
    ap.add_argument("--self-test", action="store_true", help="离线自检，不开窗口")
    args = ap.parse_args()
    if args.self_test:
        return self_test()
    try:
        import PyQt5.QtWidgets  # noqa: F401
    except ImportError:
        sys.stderr.write("缺少 PyQt5。安装：sudo apt install python3-pyqt5\n")
        return 1
    try:
        import pyqtgraph  # noqa: F401
    except ImportError:
        sys.stderr.write("缺少 pyqtgraph。安装：pip install --user --break-system-packages pyqtgraph\n")
        return 1
    return run_gui()


if __name__ == "__main__":
    sys.exit(main())