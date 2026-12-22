# Hands_ctl_NEW —— 手爪控制工程（重构版）

> 对 `HANDS/Hands_ctl_1110/testcmd_ssj1110` 的完整重构。
> 目标：**分层清晰、参数集中、模式成类、测试成脚本**，同时把固件与烧录收进 `driver/`。
>
> 旧目录 `HANDS/Hands_ctl_1110` 与 `HANDS/Hands_ctl` **原样保留**，本目录独立可用。

---

## 一、快速上手（30 秒）

```bash
cd HANDS/Hands_ctl_NEW

./builder/build.sh selftest          # 编译全部目标 + 跑 4 个离线自测（不需要硬件）

./build/test_rotate --dry-run        # 看要发什么帧，不打开总线
./build/test_monitor                 # 纯监听，只读不写（最安全）
```

真正驱动电机之前必须依次做：

```bash
# ① 起总线（需要 sudo，请自行执行）
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up

# ② 先 dry-run 确认计划
./build/test_rotate --dry-run --cycles 3 --seconds 2

# ③ 再真正跑
./build/test_rotate --confirm --cycles 3 --seconds 2
```

---

## 二、目录结构

```
Hands_ctl_NEW/
├── CMakeLists.txt              构建定义（1 个静态库 + 11 个可执行目标）
├── builder/build.sh            ★ 唯一构建入口（debug/release/clean/selftest）
├── README.md                   ← 本文件
│
├── hands2can/                  ★ 第 3 层：协议编解码 + CAN 传输（无状态、纯函数）
│   ├── can_transport.h         抽象基类 CanTransport（便于注入模拟板做离线自测）
│   ├── socket_can.h/.cpp       Linux SocketCAN 实现
│   ├── claw_protocol.h         协议常量 + 6 个反馈结构（镜像固件 claw_protocol.h）
│   └── claw_codec.h/.cpp       帧打包/解包 + CRC-8/SAE-J1850
│
├── hands_motorctl_module/      ★ 第 2 层：电机控制模式封装成类
│   ├── claw_config.h/.cpp      所有可调参数的唯一集中点 + group1~4 预设
│   ├── claw_controller.h/.cpp  ★ 主类 ClawController：8 种控制模式的全部流程
│   └── position_ctrl_logic.h   与硬件无关的纯逻辑（限幅/看门狗/掩码），可离线单测
│
├── Data_logger/                ★ 第 6 层：日志
│   └── claw_logger.h/.cpp      CSV 记录器（固定 16 列）
│
├── tools/                      ★ 第 5 层：工具
│   ├── time_util.h/.cpp        单调时钟 now_seconds()
│   ├── cli_common.h            所有测试脚本共用的命令行解析与打印
│   ├── claw_menu.cpp           ★ 交互式菜单：数字键选 5 项日常操作
│   └── plot_claw.py            CSV → 多子图 PNG（纯 Python + matplotlib）
│
├── tests/                      ★ 第 4 层：测试脚本
│   ├── selftest_codec.cpp      离线：编解码 + CRC（57 项）
│   ├── selftest_logic.cpp      离线：限幅/看门狗/掩码（109 项）
│   ├── selftest_position.cpp   离线：位置控制安全逻辑（168 项）
│   ├── selftest_sim.cpp        离线：模拟固件全流程（57 项）
│   ├── test_common.h           一行 include 全部头文件
│   ├── test_monitor.cpp        MONITOR  纯监听
│   ├── test_jog.cpp            JOG      点动
│   ├── test_seek_open.cpp      SEEK_OPEN 找开端
│   ├── test_grip.cpp           GRIP     夹持
│   ├── test_positionctrl.cpp   位置控制（交互 / --replan 批量）
│   ├── test_rotate.cpp         三指往复跑合
│   └── test_params.cpp         参数读写（show/diff/set/pwm）
│
├── driver/                     ★ 第 1 层：驱动板底层
│   ├── burn.sh                 固件烧录脚本（支持 --dry-run）
│   ├── README.md               接线图 / 烧录流程 / 回滚 / 抢救
│   ├── firmware/               当前固件 Keil MDK 工程（C，STM32F103C8T6）
│   ├── firmware_backup/        固件镜像归档（每个日期一个文件夹）
│   ├── host_demo/              新版上位机参考实现（Python，基址 11）
│   └── legacy/                 ⚠ 历史归档，不参与构建
│       ├── claws_control_0/    更早的固件工程
│       ├── fingers_control/    更早的"手指"固件（另一套板子）
│       ├── firmware_hex_bin/   旧固件镜像副本
│       └── host_demo/          旧上位机（基址硬编码 0x180）
│
└── build/                      编译产物（.gitignore 已排除）
```

### 分层依赖方向（严格单向，不许反向）

```
tests/  ──►  hands_motorctl_module/  ──►  hands2can/  ──►  Linux SocketCAN
   │                │
   └────────────────┴──►  Data_logger/ , tools/
                          driver/ 完全独立（C 固件 + 烧录脚本，不被上层 include）
```

| 层 | 允许做的事 | 禁止做的事 |
|---|---|---|
| `hands2can` | 打包字节、算 CRC、`send`/`receive` 一帧 | 状态机、重试、心跳、判定是否到位 |
| `hands_motorctl_module` | 全部业务逻辑：心跳、看门狗、等待到位、清故障、限幅校验 | 直接 `socket()`（必须走 `CanTransport`）|
| `tests` | 解析命令行、调 controller、打印、存 CSV | 自己拼帧、自己算 CRC |
| `driver` | 固件源码 / 镜像 / 烧录 | 被上层 C++ `#include` |

---

## 三、参数：唯一集中管理点

**所有可调参数都在 [`hands_motorctl_module/claw_config.h`](hands_motorctl_module/claw_config.h) 的 `hands::ClawConfig` 里**，上层代码不许再出现魔法数字。

```cpp
hands::ClawConfig cfg = hands::ClawConfig::group2();   // 取预设
cfg.can_channel   = "can1";    // 通讯
cfg.base_id       = 11;        // CAN 基址 11..120
cfg.stall_window_s = 0.5;      // 上位机堵转窗口（比固件 800ms 更早）
cfg.log_dir       = "Data_logger/logs/claw";
hands::ClawController ctrl(cfg);
```

### ★ 两组参数必须分清归属

| 类别 | 例子 | 改了会怎样 |
|---|---|---|
| **固件镜像参数** | `max_target_deg`、`jog_max_counts`、`grip_duty[]` | **只改上位机的校验逻辑，不改固件行为**。真的改变固件要用 `paramSet()` 或重烧固件 |
| **上位机参数** | `heartbeat_s`、`stall_window_s`、`feedback_timeout_s` | 真正由本程序决定 |

### 4 个预设工厂

| 工厂 | 对应固件 | `maximum` PWM | 备注 |
|---|---|---|---|
| `group1()` | `claw_profiles.h` 第 1..3 行 | 100‰ | **PID 输出被钉死在 100‰，带负载很可能转不动** |
| `group2()` | 第 4..6 行 | 1000‰（full range）| 唯一放开全 PWM 的组，M2 还带 `ki=20` 的 PI 试验（未硬件验证）|
| `group3()` | 第 7..9 行 | 100‰ | |
| `group4()` | 第 10..12 行 | 100‰ | |

> 固件索引公式：`runtime_profiles[motor] = claw_module_profiles[(group-1)*3 + motor - 1]`
> （`claw_control.c:320`）。**这 12 行不是 12 个 group。**

---

## 四、8 种控制模式一览

| # | 模式 | opcode | 调用 | 关键约束 |
|---|---|---|---|---|
| 1 | 位置（三路）| `0x01` SET_TARGET | `moveRelative/moveAbsolute(deg, 0x07, ...)` | 多路 = 各路均值 + 增量 |
| 2 | 位置（单路）| `0x06/07/08` | `moveRelative(deg, 0x02, ...)` | 掩码编码在 opcode 里 |
| 3 | 停止 | `0x02` STOP | `stop()` | 立即断电 |
| 4 | 点动 | `0x09` JOG | `jog(motor, dir, ...)` | 固定 200‰，最多 10 counts ≈ 0.95° |
| 5 | 找开端 | `0x0A` SEEK_OPEN | `seekOpen(mask, ...)` | 反转撞限位；500ms 无进展即停；**收尾是 `IDLE` 不是 `HOLD`** |
| 6 | 夹持 | `0x0D` GRIP | `grip(...)` | 三路一起；`[6]` 必须 0 |
| 7 | 跑合 | `0x0E` RUN_IN | `runIn(dir, mask, sec, ...)` | 1000‰ 满占空；**无 15s 运动超时**，只需心跳 |
| 8 | 参数 | `0x0B/0x0C` | `paramGet/paramSet/paramSnapshot/applyMaxPwm` | 只写 RAM；`startup <= maximum` |
| — | 清零 | `0x04` SET_ZERO | `setZero(require_confirm)` | 一次清三路；只写 RAM；不转电机 |
| — | 清故障 | `0x03` CLEAR_FAULT | `clearFault()` | 霍尔悬空时会回 FAULT |
| — | 心跳 | `0x05` HEARTBEAT | 内部自动 | 0.2s 一次，喂固件 500ms 看门狗 |

### ★ 多路控制的 3 个固件硬约束

1. **没有"M1+M2"单帧**：固件只认三路（`0x07`）或单路（`0x01/0x02/0x04`）。
   两路组合会自动拆成**两条命令顺序执行**（`posctrl::split_move_masks`）。
2. **多路目标 = 选中各路当前位置的平均值 + 增量**，不是各自加增量。
   起点不同 → 各路实际转角不同。
3. **某一路先到位时固件单独给它断电**，所以"顺序执行"不一定同步。

---

## 五、测试脚本速查

全部支持 `--dry-run`（不打开总线）与 `--help`。

| 脚本 | 一句话 | 典型命令 |
|---|---|---|
| `test_monitor` | 只发心跳 + 读反馈，**不动电机** | `./build/test_monitor --seconds 10 --log /tmp/m.csv` |
| `test_jog` | 点动一下（≈0.95°）| `./build/test_jog --motor 2 --dir 1 --repeat 3 --dry-run` |
| `test_seek_open` | 反转找机械限位 | `./build/test_seek_open --motors 12 --dry-run` |
| `test_grip` | 三路 PWM 递增夹住并保持 | `./build/test_grip --hold 3 --dry-run` |
| `test_positionctrl` | 位置控制，交互或批量 | `./build/test_positionctrl --motors m2 --replan "10,-5,20" --dry-run` |
| `test_rotate` | 往复跑合（固件 1000‰）| `./build/test_rotate --cycles 3 --seconds 2 --dry-run` |
| `test_params` | 读/写 18 个参数 | `./build/test_params show --dry-run`<br>`./build/test_params pwm --motor 2 --pwm 800 --dry-run` |
| `claw_menu` | ★ 交互菜单：清故障 / 查 ID / 测在线 / 标零 / 位置控制 | `./build/claw_menu --confirm --group 2`<br>`./build/claw_menu --dry-run --once 5` |

### `claw_menu` 五项功能

数字键选择，做完一项回到菜单，`0` 退出（退出时自动发 `STOP`）。

| 键 | 功能 | 说明 |
|---|---|---|
| `1` | 清除故障码 | 发 `CLEAR_FAULT`(0x03)，失败自动重试 3 次；**不包在 `monitor()` 里**（`pump()` 遇故障立即返回 false，包了就永远清不掉）|
| `2` | 查基址与 CAN ID | 打印 `base+0..+5` 六张帧的用途表；**三路电机共用同一个 CAN ID**，靠位置帧 `data[2..3]/[4..7]` 区分；顺带读只读参数 `id=13` 核对组号 |
| `3` | 检查某路是否在线 | 读位置帧 + 诊断帧，按位置读数 / 饱和 / 霍尔码 / 占空比四列判定 |
| `4` | 标零位 | 调 `setZero(true)`（自带输入大写 `SET_ZERO` 的二次确认）；**一次清三路**、只写 RAM 不写 Flash |
| `5` | 位置控制 | 输入目标角度 + 总时长 T + 作用范围，反解 `speed_drpm` 一次下发 |

> **功能 3 的「位置读数」三路不一样是正常的**：三路 `position_counts` 在固件里是
> **各自独立累加**的（霍尔 ISR 每路一个计数器，`claw_control.c:919`），
> 换算关系 `degPerHallCount() = 360/(6×628.5) ≈ 0.095466°`。
> 上电 `ClawControl_Init()` 把三路一起清 0，`SET_ZERO` 也是一起清 0 —— **基准是同一个**，
> 所以读数不同只可能是因为**三根手指的物理位置真的不同**（例如只有一根张开了）。
> 想让三路读数一致：先把三指都 `test_seek_open` 到机械限位对齐，再 `--set-zero` 统一零点。
> 若某路显示「饱和」，说明 `position_counts` 已累加超过 ≈3431 counts，读数绝对值不可信。

**功能 5 为什么不是五次多项式**：现有固件的位置模式内部是**一阶线性斜坡**
（`claw_control.c:1130` `fraction = (now - motion_enable_tick) / trajectory_ms` 直接乘
`path_counts`），没有 S 曲线入口；而"上位机每 20ms 逐点下发下一段"这条路被三重机制
堵死 —— ① `MOVING` 状态下新命令直接回 `BUSY`（`:502-504`）；② 换向/重新起始要等
300ms 霍尔静默（`:527-532`），匀速运动时霍尔边沿持续刷新 `last_hall_tick`，永远等不到；
③ `stop_all()` 不清 `last_hall_tick`（`:261-277`），停下也不解锁。
所以本工具改用**反解 `speed_drpm` 精确控时**：`drpm = |Δ| × 10000 / (6 × T_ms)`，
固件只认 `0 ∪ [40,170]` 的整数，超出就在执行计划里明确告诉你实际会是多少秒。

### 公共选项（全部脚本通用）

```
--channel NAME     can0..can3（默认 can0，对应四只手爪）
--base ID          CAN 基址，11..120（默认 11）
--group 1..4       用哪个 PID 预设（默认 1）
--zeroed           声明固件已标过零 → 目标下限从 -30° 改为 0°
--dry-run          不打开总线，只打印要发的帧
--confirm          确认驱动电机（不加只打印计划）
--help             帮助
```

> **不加 `--confirm` 就只是打印计划**：任何会驱动电机的脚本（`jog` / `seek_open` /
> `grip` / `positionctrl` / `rotate` / `params set|pwm`）在没有 `--confirm` 时既不打开
> CAN 总线也不发帧，只把计划打出来就 `return 0`。`--dry-run` 更严格一档：连
> `open()` 都不调用，帧的十六进制也照算照打。

---

## 六、日志与绘图

任何带 `--log PATH` 的脚本都会写出一份 **16 列固定格式**的 CSV：

```
t_s, m1_deg,m2_deg,m3_deg, m1_hall,m2_hall,m3_hall, m1_duty,m2_duty,m3_duty,
state, fault_mask, sync_deg, result, reached, base_id
```

画图（纯 Python，不需要 ROS）：

```bash
python3 tools/plot_claw.py /tmp/run.csv                       # 默认画 角度 + 占空比
python3 tools/plot_claw.py /tmp/run.csv --fields angles,hall,duty,misc
python3 tools/plot_claw.py /tmp/run.csv --start 5 --end 20 -o /tmp/zoom.png --no-show
```

- `--fields` 可选：`angles`（三路角度）、`hall`（霍尔码）、`duty`（占空比）、`misc`（状态/故障）
- 最后一张图用虚线标出 `state` 的切换点
- ⚠ 图内标签是**英文**：本机唯一中文字体 `Droid Sans Fallback` 缺 Latin 字形，
  matplotlib 3.6 又不做逐字符回退，中英混排必出豆腐块。中文只走终端。

---

## 七、与旧目录的对应关系

| 旧（`HANDS/Hands_ctl_1110/testcmd_ssj1110/`）| 新 |
|---|---|
| `claw_can.h/.cpp`（11027 B + 18609 B）| 拆成 `hands2can/*`（协议+传输）+ `hands_motorctl_module/claw_controller.*`（业务）|
| `position_ctrl_logic.h`（546 行）| 原样搬到 `hands_motorctl_module/`（只改 include 路径）|
| `test_positionctrl.cpp`（1314 行）| 重构为 `tests/test_positionctrl.cpp`（542 行）|
| `test_rotate.cpp`（514 行）| 重构为 `tests/test_rotate.cpp`（410 行）|
| `selftest_position.cpp`（699 行）| `tests/selftest_position.cpp`（168 项）|
| `selftest_sim.cpp`（678 行）| `tests/selftest_sim.cpp` **重写**（57 项）|
| `firmware_backup/` | `driver/firmware_backup/` |
| `build.sh`（手写 g++ 命令）| `builder/build.sh`（CMake 薄包装）|
| — | **新增** 5 个测试脚本：`monitor` / `jog` / `seek_open` / `grip` / `params`<br>**新增** `selftest_codec` / `selftest_logic`<br>**新增** `tools/plot_claw.py` / `Data_logger/` / `driver/` |

---

## 八、已修掉的真实 bug

### 1. `runIn()` 被错误地套用了 14s 运动超时

旧代码把 `runIn` 的秒数截断到 `move_timeout_cap_s`（14s）。**这是错的** ——
读固件 `claw_control.c` 可见：

```c
:1040  if (run_in_active) { ...只有 motion_enable_tick 到点才设 PWM，然后 return; }
:1051  if ((now - move_start_tick) > CLAW_MOVE_TIMEOUT_MS) latch_fault(SYNC);  // ← 走不到
```

`run_in_active` 分支**早于**超时判定就 `return`，所以 RUN_IN 根本不受 15s 限制，
只需要心跳不让 500ms 命令看门狗触发。已删除该截断，`test_rotate` 的
`kRotateSeconds = 30.0` 恢复正常。

### 2. `test_rotate --max-total` 是假实现

旧版只是打印一下"暂未实现"。新版真的按 `posctrl::move_budget_seconds()`
逐段累加预算，一旦 `> --max-total` 直接拒绝执行：

```
./build/test_rotate --dry-run --cycles 100 --max-total 5
→ 参数错误：累计运动时间 6000.0s 超过安全上限 5s，请减小时长或轮数
→ 退出码 64
```

### 3. `seekOpen()` 三处 bug 导致「张开复位必然报超时、且只开一指」

实机现象：第 4 步夹持成功后（三指夹住物体）执行第 2 步张开复位，
**报 SEEK 超时，且只有一根手指张开**。三处独立 bug：

| # | 位置 | 症状 | 根因 |
|---|---|---|---|
| A | `seekOpen()` 多路分支 | `--motors 123` 只动一路 | 逐路串行时 `if (!seekOpen(...)) return false;` 一旦第一路失败就**短路**，后两路根本不发帧 |
| B | `seekOpen()` 收尾判定 | 干净完成也报超时 | 只认 `Hold \|\| target_reached`。但固件非 grip 的 seek 收尾是 **`IDLE` 且 `fault=0`**（`claw_control.c:1010-1020`），永远等不到 |
| C | `seekOpen()` 超时分支 | 报错文案空白 | `stop(&ignored)` 走的是 `stop()` 的成功路径，**不写 `*error`**，把原因吃掉了 |

修法：

- A —— 多路时逐路收集失败原因，**每路都跑完**再汇总返回，并逐路 `settle()` 等换向静默
- B —— 加 `seen_moving` 闸门（与 `executeOneMove()` 同范式）：先观测到一次 `MOVING`，
  之后 `Hold` / `Idle` / `target_reached` **都算成功**；顺带把「寻端时锁存堵转」也判为正常收尾
- C —— 超时文案改成「SEEK_OPEN M%d 在 %.1fs 内未确认到端点（最后状态 X，fault=Y）；
  手指可能已张开，用 `--once 3` 看读数确认」，`stop()` 的错误单独丢弃

`selftest_sim` 补齐 `SeekOpen` 实现（原 `default:` 分支把它静默吞掉，全绿也抓不到 A、B），
并新增 3 组用例。注意两个坑：`[6]` 字节是**单路编号 1..3**（不是掩码）；
模拟板 seek 的 MOVING 期间**必须照发 20ms 位置帧 / 100ms 状态帧**，否则上位机拿不到 `seen_moving`。

### 4. `seekOpen()` 三指不是同步张开（依次张开）

实机现象：`./build/test_seek_open --motors 123` 三个手指**一个一个**张开。

根因在**上位机**，不在固件。固件 `start_seek_open()`（`claw_control.c:451`）本来就有单帧编码：

```c
uint8_t mask = (speed_drpm == 0U) ? 7U : (uint8_t)(1U << (speed_drpm - 1U));
//                                ^^^ [6]=0 表示三路一起
```

`[6]=0` → mask `0x07`，三路在**同一个 10ms 控制周期**里被 `set_pwm()`，是真正的同步。
而旧 `seekOpen()` 只要看到 `motors.size() > 1` 就自己拆成 3 条单路命令 + 每条之间
`settle(0.35s)`，于是变成串行。

修法：改用 `pc::split_move_masks(motor_mask)` 判定，只有它真的拆出多条时才逐条递归：

| 组合 | `[6]` | 帧数 |
|---|---|---|
| M1+M2+M3 (`0x07`) | `0`（单帧，固件掩码 `0x07`）| **1** |
| M1 / M2 / M3 | `1` / `2` / `3` | 1 |
| 两路组合（`0x03`/`0x05`/`0x06`）| 无编码 → 拆成两条单路 | 2 |

`0x03` 等两路组合**没有** 8 位编码（`[6]` 只有 0=三路、1..3=单路两种语义），
所以仍必须拆帧顺序执行，每帧之间 `settle()` 等换向静默。

`selftest_sim` 用两组新用例锁住这个语义：

- `test_seek_open_all_motors_single_frame()` → `seek_count()==1 && seek_masks()[0]==0x07`
- `test_seek_open_two_motor_no_short_circuit()` → `0x03` 拆 2 帧，且 M1 被拒不影响 M2

超时文案也从 `SEEK_OPEN M%d` 改成 `SEEK_OPEN M1+M2+M3`（`pc::mask_text()`），
否则一条帧覆盖三路时点名哪一路都是错的。

---

## 九、★★★ 安全红线（每条都踩过）

1. **`--dry-run` 先行**。任何会动电机的命令，先看它打算发什么。
2. **`SET_ZERO` 只写 RAM**，每个上电周期都要重标零。标零后区间从
   `[-30°, +120°]` 变成 `[0°, +120°]`，**不能再输负角度**。
3. **位置帧会饱和**：累计超过 ≈3431 counts（327.67°）后位置帧永久贴边。
   固件内部用未饱和的 int32 算增量，上位机只能看到饱和值 →
   **照上位机算的增量会出事故**。看到 `320°` 就必须先标零。
4. **RUN_IN 没有运动超时**，但也**不能停心跳**：固件 500ms 命令看门狗会
   `latch_fault(COMM_TIMEOUT)`。
5. **心跳时钟是实例级的**（`next_beat_s_`）。把 `pump()` 切成 0.1s 分片调用，
   若每次重置时钟就永远攒不满 0.2s → 漏喂看门狗。`selftest_sim` 的
   `test_heartbeat_not_starved` 专门守这条。
6. **只接部分电机时必须显式传掩码**（`--motors 2`）。悬空霍尔会读成 `0x07`
   （非法码），固件直接锁故障。
7. **CLEAR_FAULT 会被霍尔悬空拒绝**。此时若 `fault_mask == 0 && state != Fault`
   则只是警告，可以继续。
8. **`posctrl::MultiHallWatchdog::feed_duty` 必须在 `feed_hall` 之前调用** ——
   它负责把已断电的电机从监视列表里摘掉。
9. **`applyMaxPwm` 必须先写 `maximum`(id=6) 再写 `startup`(id=7)**，固件要求
   `startup <= maximum`。且 `pwm < minimum`(id=5) 一定被拒。
10. **`SocketCan::recv(timeout_ms<=0)` 必须走 `recv(MSG_DONTWAIT)`**。
    Linux 上把 `SO_RCVTIMEO` 设成 `{0,0}` 不是"立刻返回"，而是"永不超时"。

---

## 十、离线自测

```bash
./builder/build.sh selftest
```

| 目标 | 断言数 | 覆盖 |
|---|---|---|
| `selftest_codec` | 57 | CRC-8/SAE-J1850、帧打包、帧解包、边界值 |
| `selftest_logic` | 109 | 行程限幅、饱和判定、掩码解析/拆分、预算时间、霍尔看门狗 |
| `selftest_position` | 168 | `check_target` 全部 verdict、`MultiHallWatchdog` 状态机 |
| `selftest_sim` | 70 | **模拟固件全流程**：命令看门狗 / 换向静默 / BUSY / RANGE / FAULT / 心跳续命 / 20ms 位置帧 / 堵转 / SEEK_OPEN 收尾 |

`selftest_sim` 里的 `SimBoard : hands2can::CanTransport` 是一个纯内存的假驱动板，
行为按 `claw_control.c` 逐条对齐，可以验证"发一帧 → 收到什么反馈 → 控制器怎么反应"
的完整闭环，**不需要任何硬件**。

---

## 十一、固件与烧录

见 [`driver/README.md`](driver/README.md)。要点：

- 固件是 **Keil MDK 工程**（`driver/firmware/MDK-ARM/claws_control_1.uvprojx`），没有 Makefile
- 烧录只能走 **SWD**（USB DFU 与串口 ISP 的引脚都被占用了）
- `st-flash` **不能解析 Intel HEX**，必须先 `objcopy -I ihex -O binary`
- **新旧固件的 CAN ID 完全不同**：

| 固件 | 基址 | 帧 ID |
|---|---|---|
| 新（当前）| 11 | `00B/00C/00D/00E/00F/010` |
| 旧（回滚后）| 0x180 = 384 | `180/181/182/183`（**超出本工程 `--base` 允许的 11..120**）|

---

## 十二、三条命名约定

1. **`_deg` = 度，`_md` / `md` = 毫度，`_s` = 秒，`_ms` = 毫秒，`_permille` = 千分比。**
2. **`motor` 一律 1-based（1/2/3）**，`mask` 一律位掩码（`0x01/0x02/0x04/0x07`）。
3. **`int16` 是固件帧格式的硬约束**，任何跨越 `-32768..32767` 的换算都必须显式 clamp。
