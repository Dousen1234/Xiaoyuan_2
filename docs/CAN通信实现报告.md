# CAN 通信实现报告（编码 / 解码 / 收发）

> 覆盖范围：Walking_System（原项目，只读铁律）与 Walking_System_test1206（联合调试项目）中
> 全部 CAN 程序实现。所有结论均以源码为准，逐文件核对；行号以 2026-12-07 版本为准。
>
> 配套文档：手爪帧级协议详见
> `Walking_System/information/hand/手爪协议_CAN版本_20261207.xlsx`；
> 钛虎电机帧级协议见 `Walking_System/information/taihu/电机协议_双编_Can版本_20250623.xlsx`。

---

## 1. 总线拓扑与设备寻址

| 物理总线 | 设备 | CAN ID | 协议 |
|---|---|---|---|
| can0 | 腿 A 四关节：Y1 / P1 / P2 / Y2 | 1 / 2 / 3 / 4 | 钛虎 MIT（8 字节）+ 单字节命令 |
| can0 | 手爪 1（claw1，STM32 驱动板） | 11..16（base=11，6 个连续 ID） | 手爪自定义协议 v1 |
| can1 | 腿 B 四关节 | 1 / 2 / 3 / 4 | 同腿 A |
| can1 | 手爪 2（claw2） | base 可配（默认同 11） | 同上 |

- 全部为**经典 CAN、11 位标准帧、1 Mbit/s、CAN-FD 关闭**。
- CAN 适配器为坤弘 UCANFD（`src/kunhong/driver/` 的 kcan 内核驱动，注册成标准
  SocketCAN 网络设备），应用层完全走 Linux SocketCAN，不直接碰 USB。
- 关节端外挂编码器**不在 CAN 上**：MPT 编码器走 RS485（/dev/ttyUSB0，2.5Mbps），
  按 485 从站地址区分（P1=0x01，P2=0x02）。两条总线物理独立，互不混淆。
- 电机 ID 与关节的映射由 `mitLegJointConfig()` 固定：序号 1/4 → Y（3040 电机），
  2/3 → P（5060 电机）。

## 2. 软件分层

两套项目采用同一套四层结构（test1206 从原项目移植，命名空间 `taihu`/`legs_single`
→ `ws`，腿部逻辑逐行相同，仅新增手爪帧拦截，见 §6.3）：

```
┌ 应用层 ──────────────────────────────────────────────────────┐
│ 腿：JointController / LegController（200Hz 关节端 PD 闭环）      │
│ 手爪：ClawController（原项目）/ RealBackend::clawLoop（test1206）│
├ 总线管理层 ──────────────────────────────────────────────────┤
│ CanBus：一条总线一个实例，单接收线程 + 按 ID 分发信箱             │
│ （手爪独立工具直接用 ClawController + SocketCan，不经 CanBus）   │
├ 编解码层（纯函数，无 IO 无状态，可离线单测）────────────────────┤
│ 腿：mit_protocol.cpp（pack/unpack + 型号表）                    │
│ 手爪：claw_codec.cpp + claw_protocol.h（帧定义/编解码/CRC8）     │
├ 传输层 ──────────────────────────────────────────────────────┤
│ SocketCanInterface（腿）/ SocketCan（手爪）：SocketCAN 裸封装    │
└──────────────────────────────────────────────────────────────┘
```

关键文件对照：

| 层 | 原项目 | test1206 |
|---|---|---|
| 腿传输 | `src/leg/socket_can.cpp`（122 行） | `src/drivers/socket_can.cpp` |
| 腿编解码 | `src/leg/mit_protocol.cpp`（108 行） | `src/drivers/mit_protocol.cpp` |
| 腿总线管理 | `src/leg/can_bus.{h,cpp}`（186+414 行） | `src/drivers/can_bus.{h,cpp}`（+手爪拦截） |
| 手爪传输 | `src/hand/hands2can/socket_can.cpp`（141 行） | 复用原项目 libhand.a |
| 手爪编解码 | `src/hand/hands2can/claw_codec.cpp`（242 行） | `src/drivers/claw_codec.cpp`（同源移植） |
| 手爪控制器 | `src/hand/hands_motorctl_module/claw_controller.cpp` | `src/real/real_backend.cpp`（clawLoop） |

---

## 3. 传输层：SocketCAN 封装

两套传输层实现细节不同，但要点一致。

### 3.1 打开（`open`）

```
socket(PF_CAN, SOCK_RAW, CAN_RAW)
→ ioctl(SIOCGIFINDEX) 按名字（"can0"）查网卡索引
→ bind(sockaddr_can{AF_CAN, ifindex})
```

- **波特率不在程序里设**：由部署命令 `ip link set can0 type can bitrate 1000000 && ip link set can0 up` 预先配置，`open()` 的 bitrate 参数被显式忽略。打开失败的报错信息直接给出这两条修复命令。
- **关闭自发自收**（两套做法不同、目的相同）：
  - 腿部 `CAN_RAW_RECV_OWN_MSGS = 0`：防止把自己发的 8 字节 MIT 指令当反馈解析（同 ID！）；
  - 手爪 `CAN_RAW_LOOPBACK = 0`：本程序不需要读回自己的帧。
- 手爪版额外设 `SO_RCVTIMEO` 20ms 兜底超时。
- **未装内核过滤器**（无 `can_filter`）：总线上所有帧都会进 socket，甄别全靠软件（§5.2、§6.2）。

### 3.2 发送（`send`）

- 填 `struct can_frame{can_id, can_dlc, data[8]}`，扩展帧加 `CAN_EFF_FLAG`（实际工程只用标准帧）。
- **用 `write()` 而不是 `send()`**：避免异常时 SIGPIPE 打死进程（手爪版注释明确）。
- 返回值按「写满 sizeof(can_frame)」判成功；单次小帧 write 对内核是原子的。

### 3.3 接收（`receive`）

- 腿部：`select()` 带超时 → `read()`；**循环跳过 `CAN_ERR_FLAG` 错误帧**（BUS-OFF/错误计数通知），只把数据帧交给上层。
- 手爪版：`timeout_ms > 0` 时改设 `SO_RCVTIMEO` 后 `read()`；`timeout_ms <= 0` 时用 `recv(MSG_DONTWAIT)`。
  - ★ 实机踩坑记录（2026-11-16）：Linux 上 `SO_RCVTIMEO={0,0}` 语义是**永久阻塞**而非立即返回，早期实现导致 poll(0) 卡死整个程序。因此非阻塞路径必须走 MSG_DONTWAIT。
- 超时 / EAGAIN / EINTR 一律按「这轮没收到」返回 false，不抛异常。

### 3.4 清缓冲（`drain`）——两套哲学相反

| | 腿部 | 手爪 |
|---|---|---|
| 是否提供 drain | **CanBus 刻意不提供**（SocketCanInterface 有但被禁止在共用路径调用） | 提供，open() 后立刻 drain 一次 |
| 原因 | 一条总线 4 个关节共享，清缓冲会把**相邻关节的反馈帧一起丢掉** | 一块板独占对话，打开前的积压帧全是陈旧状态，留着会污染第一次判读 |
| 实现 | 裸 `recv(MSG_DONTWAIT)` 循环 | **有界清空**：最多 256 帧强制返回，防高频流量拖住 |

---

## 4. 腿部：钛虎 MIT 编解码（`mit_protocol.cpp`）

### 4.1 型号表（解码量程的来源）

| 型号 | 用途 | 减速比 | Kt (Nm/A) | 力矩量程 (Nm) | 电流量程 (A) |
|---|---|---|---|---|---|
| 3040（CRA-RI30-40-PRO） | Y1/Y2 | 101 | 0.024 | ±3.3 | ±2.0 |
| 5060（CRA-RI50-60-PRO） | P1/P2 | 81 | 0.089 | ±13.2 | ±9.0 |

力矩/电流量程**按型号不同**——同一帧字节用错型号表解码，数值就全错。
`CanBus::attachJoint(id, model)` 在登记时绑定型号，解码时查信箱取对应表。

### 4.2 定点量化（编码核心）

统一公式（`mitFloatToUint`）：先钳位到 [low, high]，再线性映射到 bits 位无符号整数：

```
u = (clamp(v) - low) × (2^bits − 1) / (high − low)
```

反量化（`mitUintToFloat`）：`v = u × (high − low)/(2^bits − 1) + low`。
非有限值（NaN/inf）编码前置 0，杜绝把垃圾量化值发上总线。

| 物理量 | 量程 | 位宽 |
|---|---|---|
| Kp | 0..1000 | 12 bit |
| Kd | 0..30 | 9 bit |
| 位置 | ±12.5 rad（电机端） | 16 bit |
| 速度 | ±18 rad/s | 12 bit |
| 力矩 | 按型号（±3.3 / ±13.2 Nm） | 12 bit |

### 4.3 MIT 命令帧打包（`packMitCommand`，8 字节，大端位拼接）

```
byte0    = kp[11:5] 的前 8 位        （kp_i >> 7）
byte1    = kp 低 7 位 << 1 | kd 第 9 位
byte2    = kd 低 8 位
byte3:4  = pos 16 位（高字节在前）
byte5    = spd 高 8 位
byte6    = spd 低 4 位 << 4 | tor 高 4 位
byte7    = tor 低 8 位
```

**本工程用法**：`CanBus::sendMitTorque()` 固定 Kp=Kd=pos=spd=0、只填力矩
——外环 PD 在关节端按 RS485 编码器算好，驱动器只当纯力矩源（PT 力位混合模式的退化用法）。

### 4.4 MIT 反馈帧解码（`unpackMitFeedback`）

```
byte0    = error_code + 1        （0 保留；≤0x10 是反馈帧判据，见 §5.2）
byte1:2  = pos 16 位
byte3    + byte4 高 4 位 = spd 12 位
byte4 低 4 位 + byte5    = cur 12 位
byte6    = 线圈温度：T = (v − 50)/2 ℃
byte7    = 板温度：  T = (v − 50)/2 ℃
力矩     = cur × Kt × 减速比（推算值，驱动器不直接回力矩）
```

dlc < 8 直接拒绝。解出的位置/速度是**电机端**弧度值，关节端换算由上层按
`motor_output_per_joint` 与符号约定处理。

### 4.5 单字节命令族（非 MIT 的初始化/诊断命令）

| 命令 | DLC | 语义 | 应答 |
|---|---|---|---|
| 0x02 | 1 | 停止/抱闸 | 无 |
| 0x0A | 1→回5 | 读错误位域（锁存） | 有，int32 小端 |
| 0x0B | **1** | 清错误 | 无（★必须 DLC=1，写成 5 会被驱动器整帧丢弃，现场表现"清不掉"） |
| 0x14 | 1→回5 | 读母线电压 V | 有 |
| 0x1C | 5 | 写目标电流；写 0 = 解抱闸 | **无** |
| 0x71 | 5 写 / 1 读 | 8 字节模式；0=人型接口(PT/MIT) | 写无应答，读有 |
| 0x8C | 1→回5 | 读低压保护阈值 V | 有 |

通用封装：`writeInt32(id, cmd, v)` 发 DLC=5（cmd + int32 小端）；
`readInt32(id, cmd)` 发 DLC=1 等应答（`commandRoundTrip`，§5.3）。

**无应答写命令的可靠性策略**（`can_bus.cpp` 注释里沉淀的实机教训）：
- `setMitMode`：写 0x71=0 后 sleep 20ms **再读回复核 ==0**，否则模式没设进去会在后续 MIT 帧上表现为完全不响应；
- `releaseBrake`：0x1C=0 无应答，唯一可用证据链是「随后 0x71 能正常读回」证明链路活着；**重发 3 次**，每次复核。旧实现只发一次，丢帧后全程对着锁死的抱闸发满力矩而电流恒零（现场特征：无抱闸"咔"声 + 零位移）；
- `clearErrorBits`：发出后必须再读 0x0A 复核。

---

## 5. 腿部：CanBus 总线管理器（收发调度核心）

### 5.1 为什么必须有这一层

一条腿 4 个电机共享一条总线。若 4 个关节各自 `receive()`，任何一个都会把别人的帧
读走导致对方饿死（早期单电机 demo 的写法不能照搬）。因此：

- **一条总线 = 一个 CanBus 实例 = 唯一一个接收线程**（`receiveLoop`，20ms 超时轮询）；
- 关节读反馈只是**抄信箱**（`latestFeedback`），绝不碰 socket；
- `attachJoint()` 必须在 `start()` 之前完成，之后容器结构不变 → 分发路径无需为结构加锁；
- 200Hz 控制环（信箱）与初始化同步命令（应答槽）由此可以共存。

### 5.2 收帧分发算法（`receiveLoop`）

每帧按序判定（顺序不可换）：

```
⓪ (仅 test1206) 手爪拦截：base < id ≤ base+3 且 dlc==8
   → 存手爪信箱（防手爪帧 data[0]=ver=1 被误判成 MIT 反馈）
① MIT 反馈：dlc==8 且 data[0] ≤ 0x10（= error_code+1，错误位只定义到 0x0D）
   → 按 frame.id 查关节信箱，unpackMitFeedback 解码后写入 {value, stamp, valid}
② 命令应答：该 ID 有挂起的同步请求，且 dlc≥5 且 data[0]==等待中的命令码
   → 写应答槽，condition_variable 唤醒等待线程
③ 其它（扩展帧 / 未登记 ID / 无法归类）→ unknown 计数丢弃
```

★ 判定顺序的坑：**①必须先于②**——error_code=1 的 MIT 反馈 data[0]==0x02，
会和「0x02 停止命令」的应答混淆。0x10 上界与命令码（0x02/0x0A/0x14/0x71/0x8C…）
不重叠是这套软件甄别成立的前提。

### 5.3 同步命令往返（`commandRoundTrip`）

```
加锁登记 responses_[id] = {cmd, ready=false}   ← 同一 ID 不允许两条同步命令叠加
→ sendFrame(命令帧)
→ response_cv_.wait_for(timeout, []{ready || stop_})
→ 收线程按「ID + 命令码 + dlc≥5」匹配应答并 notify
→ 无论成败 erase 应答槽
```

- 默认超时 500ms；`stop()` 时 notify_all 防卡死。
- 应答只能靠命令码区分，所以**同 ID 串行**是硬约束。

### 5.4 并发与锁纪律

| 锁 | 保护对象 | 备注 |
|---|---|---|
| slots_mutex_ | 关节信箱 | 收线程写 / 控制环读 |
| response_mutex_ + cv | 应答槽 | 同步命令用 |
| send_mutex_ | socket write | 多关节同拍发帧保证整帧原子 |
| stats_mutex_ | 统计计数 | |
| claw_mutex_（test1206） | 手爪信箱 | |

★ ABBA 死锁教训（代码注释明确）：收线程**先释放 slots_mutex_ 再拿 stats_mutex_**，
因为 `statsLine()` 的加锁顺序是「先统计后关节」，嵌套持锁方向相反即死锁。

### 5.5 诊断

`Stats{received, feedback, responses, unknown, send_failures}` + 每关节收帧计数，
`statsLine()` 一行打印。unknown 持续增长 = 总线上有别的设备或 ID/型号登记错。

---

## 6. 手爪：编解码与收发

### 6.1 编解码（`claw_codec.cpp`，纯函数层）

帧族（DLC 恒 8，[0]=ver=1）：

| 帧 | ID | 方向 | 载荷 |
|---|---|---|---|
| 命令 | base+0 | 发 | [1]seq [2]opcode [3]flags [4:5]target(i16LE) [6]speed [7]CRC8 |
| 位置 | base+1 | 收 | [1]state [2:7]三路角度 i16LE（0.01°） |
| 状态/故障 | base+2 / base+5 | 收 | [1]seq [2]state [3]fault [4:5]同步误差 [6]命令龄×10ms [7]低4位result+bit7到位 |
| 诊断 | base+3 | 收 | [1:3]霍尔码 [4:6]占空比÷4 [7]计数器 |
| 参数 | base+4 | 收 | [1]seq [2]参数ID [3]通道 [4:5]值 [6]result [7]CRC8 |

- **CRC8**：多项式 0x1D、初值 0xFF、末尾异或 0xFF（SAE-J1850 变体），只对命令帧和参数帧的前 7 字节。固件校验失败直接丢帧不回执（主机表现为 ACK 超时）。
- `encode_command()`：int16 小端写 [4:5]，第 [6] 字节语义随 opcode 变（速度 / 掩码 / 电机号 / 参数通道——协议最大的坑）。
- `encode_run_in()` / `encode_relative_move()`：带前置校验的便捷封装（方向 0/1、掩码 0..7、速度 0 或 4.0..17.0rpm、角度不越 int16），非法参数抛 `std::invalid_argument`，**编解码层不碰 IO 也不抛协议异常**。
- `decode_frame()`：统一入口，先拒错误帧/远程帧/扩展帧/dlc≠8/ver≠1，再按 `id − base_id` 偏移 1..5 分派到四种反馈结构；不认识的 ID 返回 `Kind::Unknown` **不抛异常**（总线上随时有别的设备说话）。

### 6.2 原项目：ClawController 收发模式（对话式，单线程）

与腿部 CanBus 的「常驻收线程 + 信箱」不同，手爪是**同步对话式**：

```
command(opcode,...)：seq = sequence_++ → encode → sendFrame(id=base)
waitStatus(seq, timeout)：循环 { 到点发心跳; poll(50ms); 过滤 Kind; 匹配 seq }
```

- **序号纪律**：每条命令（含心跳）都占新 seq。固件按 seq 去重（同 seq 动作不重复执行），
  主机按 seq 匹配回执——复用 seq 会让 waitStatus 误匹配别人的回执。
- **心跳内嵌在等待循环里**：`next_beat_s_` 到点即发（周期 0.2s < 固件 500ms 看门狗），
  长动作等待期间不会饿死看门狗。
- `poll()` 顺手缓存 last_position_/last_status_/last_diagnostic_，供打印与判定。
- 失败信息分级：「收到别的 seq」vs「一帧都没收到（CAN 没通？base 不对？）」，
  以及「立刻被拒(<0.3s) = 命令没被接受」vs「等满窗 = 动了但没到位」。
- 线程安全边界：**类整体非线程安全**（注释明确），一个进程一个控制器串行使用。

### 6.3 test1206：CanBus 拦截 + clawLoop worker（混合式）

联合调试时腿和手爪共用同一条物理总线、同一个接收线程，因此把两者合流：

- `CanBus::attachClaw(base_id)`（start 前登记）；收线程**⓪号判定**先拦截
  base+1..base+3 存手爪信箱，再走 MIT 判定——否则手爪帧 [0]=ver=1 会被当成
  error_code=0 的 MIT 反馈污染关节信箱。
- `sendClawFrame(base_id, data)`：复用同一个 send_mutex_，与 MIT 帧串行发。
- `latestClawFrame(offset)`：抄信箱拿原始 8 字节，**解码仍在调用方**
  （clawLoop 里调 `hands2can::decode_frame`），CanBus 不理解手爪语义。
- `RealBackend::clawLoop`（每腿一个 worker 线程）：
  - 启动时发心跳读状态帧定初始相位（HOLD=Closed / IDLE=Open），固件状态即物理证据；
  - 空闲维持 0.2s 心跳；收到开/闭请求时：换向 → Stop + 0.35s 静默 → SEEK_OPEN/GRIP
    → 轮询状态帧等到位，全程心跳不断。
- 与原项目工具（claw_demo 等直连 SocketCan）互斥：**同一总线同一时刻只能一个进程持有对话**。

---

## 7. 两套协议实现的设计对比

| 维度 | 腿（钛虎 MIT） | 手爪（自定义 v1） |
|---|---|---|
| 校验 | 无 CRC（靠 DLC+data[0] 值域甄别） | CRC8 + 版本号 + seq 三重 |
| 帧甄别 | 软件值域判定（≤0x10 vs 命令码） | ID 偏移即帧型，天然无歧义 |
| 收发模型 | 常驻收线程 + 信箱（多设备共享总线） | 对话式 seq 匹配（单设备）；test1206 合流为信箱 |
| 可靠性 | 无应答写靠「读回复核 + 重发」 | ACK 状态帧 + seq 去重 + 心跳看门狗 |
| 实时性 | 200Hz 控制环读信箱零阻塞 | 100ms 状态帧量化 + poll(50ms)，秒级动作 |
| 错误处理 | 错误帧跳过、错误位锁存需 0x0B 清 | fault 位图 + 故障帧主动上报 + 0x03 清 |

## 8. 实机踩坑清单（已固化进代码注释）

1. **0x0B 清错必须 DLC=1**：借用 writeInt32 发 DLC=5 会被驱动器整帧丢弃 →"清不掉"。
2. **0x1C 解抱闸无应答**：只发一次丢帧即全程零出力；重发 3 次 + 0x71 读回验证链路。
3. **SO_RCVTIMEO={0,0} 是永久阻塞**：非阻塞收必须 MSG_DONTWAIT（2026-11-16 卡死实录）。
4. **共享总线禁 drain**：会丢相邻关节反馈；手爪独占对话才允许（且有界 256 帧）。
5. **MIT 反馈判定先于应答判定**：error_code=1 的 data[0]=0x02 与停止命令码撞车。
6. **test1206 手爪帧先拦截**：ver=1 会被误判成 error_code=0 的 MIT 反馈。
7. **锁序 ABBA**：收线程 slots→stats 嵌套与 statsLine 的 stats→slots 相反 → 先放再拿。
8. **关闭自发自收**：MIT 指令与反馈同 ID，不收掉自己的帧会把指令当反馈。
9. **手爪 seq 不可复用**（含心跳），否则 waitStatus 误匹配 / 固件去重拒执行。
10. **同 ID 同步命令不可叠加**：应答只靠命令码区分，叠加会互吃应答。

## 9. 验证现状

- 编解码层为纯函数，可离线单测。原项目已有覆盖：`tests/hand/selftest_codec.cpp`
  （手爪编解码/CRC）、`tests/firmware/test_protocol.py` 等固件协议 Python 测试；
  MIT 打包/反解在实机 demo 中以读回复核验证。test1206 的 `ws_tests` 目前覆盖
  运动学/轨迹/闭环仿真，**未含 CAN 编解码单测**（移植时未带入，可作为后续补强项）。
- 传输/总线层依赖实机，验证手段：`statsLine()` 计数、0x14 母线电压读回、
  0x71 模式复核、手爪 `s` 自检与状态帧 seq 对号。
- CRC8 示例向量：STOP seq=1 帧 `01 01 02 00 00 00 00 C5`（已核算）。