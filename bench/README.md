# 可视化调试工作台（bench/）

```
┌──────────────────────────────┐   UDP 127.0.0.1:45690   ┌────────────────────────────┐
│ ws_bench.py（Python/Tk）      │ ◄─────────────────────► │ ws_bridge（C++，200 Hz）    │
│  · 2D 侧视仿真（规划 vs 实际） │   状态包 200 Hz          │  · CanBus can0/can1 ×8 关节 │
│  · 步态参数滑块                │   命令 / 轨迹分片        │  · MptEncoder（P 轴外置）    │
│  · 使能 / 下发 / 开跑 / 急停   │                         │  · 外环 PD + 前馈 + 钳位     │
│  · 关节状态表 + 跟踪误差曲线    │                         │  · 失联 200 ms 自动卸力      │
└──────────────────────────────┘                         └──────────┬─────────────────┘
                                                                    │ CAN / RS485
                                                              真实机器人
```

**为什么拆两个进程**：CAN 收发与 200 Hz 控制环必须用已经验证过的 `libleg`
（`CanBus` 反馈信箱、`MptEncoder`、MIT 帧），而界面与绘图用 Python 迭代最快。
bridge 只做"读状态 / 发力矩 / 播轨迹"，**不做步态规划**——规划全在 Python，
这样参数怎么改都不用碰 C++ 和实机。

**不改 Walking_System**：只链接它已构建的 `libleg.a` / `libmpt.a`。

---

## 1. 编译

```bash
cd bench
cmake -S . -B build -DCMAKE_BUILD_TYPE=RelWithDebInfo
cmake --build build -j4
# 产物：bench/build/ws_bridge
```

## 2. 运行（先离线，再上机）

### 2.1 离线（不碰硬件）

```bash
cd bench
python3 gen_conf.py --port 45690        # 从 params/legs_joint_params.json 生成 bench.conf
./build/ws_bridge --config bench.conf --sim     # 终端 A
python3 ws_bench.py --port 45690                # 终端 B（开 GUI）
```

sim 模式用一阶惯量模型闭环，**不会打开任何 CAN / 串口**，可以放心把整条链路
（规划 → 下发 → 播放 → 回报 → 渲染）走通。

### 2.2 上机（真实硬件）

```bash
# ① 拉起 CAN（restart-ms 不能省，12-06 踩过 HUB 掉线后总线停在 bus-off）
sudo ip link set can0 type can bitrate 1000000 restart-ms 100 && sudo ip link set can0 up
sudo ip link set can1 type can bitrate 1000000 restart-ms 100 && sudo ip link set can1 up

# ② 起 bridge（REAL）
./build/ws_bridge --config bench.conf --real

# ③ 起工作台
python3 ws_bench.py
```

## 3. 界面

| 区域 | 内容 |
|---|---|
| 画布 | 灰墙 = 板（厚 25 沿 y，顶面比掌心低 15 mm）；**浅色虚线 = 规划**，**深色实线 = 实际**（由回报的关节角驱动）。两者贴合＝跟得上 |
| 连接 | `● SIM/REAL / IDLE·ENABLED·RUNNING·FAULT`、故障码、轨迹进度 |
| 按钮 | 使能 / 下使能 / 急停 |
| 滑块 | v、L、重叠、摆动屈膝、kp/kd（支撑/摆动两套）；改完立刻重算并在下方给出自检（Tc、duty、q2/q3 范围、掌心世界误差、tilt） |
| 下发 | 预览（生成 2 周期轨迹）→ 下发（分片传给 bridge）→ 开跑 → 停止 |
| 状态表 | 8 关节 q / v / τ / 跟踪误差 |
| 误差曲线 | A2/A3/B2/B3 最近 8 s 的跟踪误差 |

## 4. 安全

| 机制 | 行为 |
|---|---|
| 默认只读 | 启动即 `IDLE`，**不解抱闸**；只有收到 `ENABLE` 才松闸 |
| 心跳 | 工作台每 40 ms 发 `PING`；bridge 200 ms 收不到就**卸力**（`fault=0x0001`） |
| 急停 | `ESTOP` → 立即 `sendStop`（抱闸）并锁存，**需重启 bridge 才能清** |
| 限位 | 每帧检查 `qmin/qmax`，超出 ±2° 立即停 |
| 钳位 | 每关节力矩限幅（来自 `max_command_motor_torque_nm × R`） |
| 退出 | `Ctrl+C` → `stopAll()` → 逐个 `sendStop` |

## 5. UDP 协议（二进制小端）

**状态包 bridge → bench，200 Hz，164 字节**

```
u32 magic=0x31425357("WSB1")  u32 seq   f64 t   u8 state  u8 flags
u16 fault  u32 n_joint  u32 traj_idx  u32 traj_total
8 × {f32 q, f32 v, f32 tau, f32 err}       (rad / rad/s / Nm / rad)
u8 claw_closed  u8 claw_fault  u16 pad
```
`state`: 0=IDLE 1=ENABLED 2=RUNNING 3=FAULT
`flags`: bit0 使能、bit1 播放中、bit2 急停、bit3 REAL

**命令包 bench → bridge，24 字节**

```
u32 magic=0x31435357("WSC1")  u32 seq  u8 cmd  u8 u8  u16 u16  f32 f[4]
```
`cmd`: 1=PING 2=ENABLE 3=DISABLE 4=ESTOP 5=START 6=STOP 7=CLEAR_FAULT
8=CLAW_GRIP 9=CLAW_OPEN 10=TRAJ_BEGIN 12=TRAJ_END

**轨迹分片（裸包）**：`u32 0xFFFFFFFF` + N×72 字节
每点 `f32 q[8] + f32 v[8] + u8 ph[8]`（`ph`：0=支撑 1=摆动，决定用哪套 kp/kd）

## 6. 当前完成度

| 项 | 状态 |
|---|---|
| bridge：8 关节登记、CAN 双路、编码器、MIT 帧、200 Hz 环 | ✅ 代码完成，**sim 已验证** |
| bridge：轨迹分片接收与播放（含插值、完成回调） | ✅ sim 验证：150 点全部播完，idx 0→149 |
| bridge：使能/下使能/急停/心跳失联卸力/限位/钳位 | ✅ sim 验证 |
| bench：2D 侧视（规划+实际双画）、参数滑块、自检、下发、状态表、误差曲线 | ✅ 完成，`--headless` 可出图核对 |
| bench：GUI 启动 | ✅ 本机 DISPLAY=:0 启动正常 |
| **REAL 模式（真实 CAN / 编码器 / 解抱闸）** | ⚠️ **代码已写，未上机验证**（当前无 CAN 口、无串口） |
| **手爪（0x0A/0x0D）** | ⚠️ 按钮与命令码已留，bridge 侧尚未接 `ClawController` |
| 在线改 kp/kd（`SET_KPKD`） | ⚠️ 协议留了，UI 未接（当前改 kp/kd 要重新生成轨迹下发） |

## 7. 上机前必须确认的三件事

1. `bench.conf` 的 `enc_addr`：A 腿 1/2、B 腿 3/4（同一 `/dev/ttyUSB0`）
2. 关节顺序必须与 `bench.conf` 一致：`A1 A2 A3 A4 B1 B2 B3 B4`（轨迹按这个下标填）
3. **运动包络**（见 `docs/今日执行清单_2026-12-07.md` §2.5.3）：A2/A23 足端扫掠 x 跨度近 1 m，
   A23 足端会升到 z=+104（高于髋 123 mm），上机前按包络摆位
