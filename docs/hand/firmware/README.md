# driver —— 手爪驱动板底层（固件 / 烧录 / 旧版归档）

> 本目录只放**驱动板本身的底层资产**：STM32 固件工程、固件镜像、烧录脚本、
> 上位机参考实现、以及历史版本归档。
> **应用层 C++ 代码不在这里** —— 见 [`../hands_motorctl_module`](../hands_motorctl_module)
> 和 [`../hands2can`](../hands2can)。

---

## 一、目录结构

```
driver/
├── README.md                       ← 本文件
├── burn.sh                         ★ 固件烧录脚本（唯一入口，支持 --dry-run）
│
├── firmware/                       ★ 当前在用的固件工程（STM32F103C8T6 / Keil MDK）
│   ├── App/                        CAN 协议 + 控制状态机 + 参数表
│   │   ├── Inc/                    claw_protocol.h / claw_config.h / claw_profiles.h…
│   │   └── Src/                    claw_control.c（1305 行，控制核心）
│   ├── Core/                       CubeMX 生成的 main.c / stm32f1xx_it.c / HAL 配置
│   ├── Drivers/                    CMSIS + STM32F1 HAL
│   ├── MDK-ARM/                    Keil 工程（.uvprojx / .sct / startup.s）
│   ├── docs/                       CALIBRATION / CAN_PROTOCOL / COMMANDS / CONTROL …
│   ├── tests/                      PC 侧原生 C 单元测试 + Python 协议测试
│   ├── claw1~4_params.json        四只手爪的参数字库
│   ├── claws_control_1.ioc         CubeMX 工程文件（引脚分配以此为准）
│   └── README.md                   固件工程原始说明
│
├── firmware_backup/                ★ 固件镜像归档（每个日期一个文件夹）
│   └── 2026-11-12/
│       ├── can1_new_claws_control_1.bin    26936 B  新固件（基址 11）★ 实际烧的就是它
│       ├── can1_new_claws_control_1.hex    75815 B  同上的 Intel HEX
│       ├── can1_old_rollback.hex           69891 B  旧固件（基址 0x180），回滚用
│       ├── can1_stm32f103c8_old_full.bin   65536 B  旧固件全片镜像（含配置页）
│       └── README.md                       本次烧录的完整实测记录
│
├── host_demo/                      ★ 新版上位机参考实现（Python，基址 11）
│   ├── claw_demo.py                CLI 全功能演示（26 KB）
│   ├── claw_protocol.py            协议编解码（与 C++ hands2can 同源）
│   ├── parameters.py               参数 ID 表
│   ├── cxcanfd_bus.py              创芯科技 USB-CAN 适配器驱动
│   ├── analyze_motion.py           抓包分析
│   └── requirements.txt            python-can 等
│
└── legacy/                         ⚠ 仅归档，不参与构建，不要依赖
    ├── claws_control_0/            更早版本的固件工程 + 自己的 host_demo/tests
    ├── fingers_control/            更早的"手指"控制固件（另一套板子）
    ├── firmware_hex_bin/           旧固件镜像副本（与 firmware_backup 内容一致）
    └── host_demo/                  旧版上位机（基址硬编码 0x180，只有 8 个 opcode）
```

---

## 二、量产 / 调试只需要记住的 4 个文件

| 用途 | 文件 |
|---|---|
| **烧新固件** | `firmware_backup/2026-11-12/can1_new_claws_control_1.bin` |
| **回滚旧固件** | `legacy/firmware_hex_bin/can1_old_rollback.hex` |
| **精确恢复整片** | `legacy/firmware_hex_bin/can1_stm32f103c8_old_full.bin`（含 0x0800FC00 配置页）|
| **改固件源码** | `firmware/App/Src/claw_control.c` + `firmware/App/Inc/claw_config.h` |

镜像指纹（用于确认手上这份没被改过）：

```
can1_new_claws_control_1.bin   26936 B   md5 b0349964b8fb37022873f06868e99fb1
can1_new_claws_control_1.hex   75815 B   md5 3305de175cb891219d306072842c88d8
can1_old_rollback.hex          69891 B   md5 80c5833cad18806e01daab63f222002b
can1_stm32f103c8_old_full.bin  65536 B   md5 27b97167d6a2716b18c0542460a2be5f
```

随时可核对：

```bash
./burn.sh check        # 列工具版本 + 上面这些文件的 md5，不接触设备
```

---

## 三、★★★ 新旧固件的 CAN ID 差异（最容易踩的坑）

| 固件 | 基地址 | 命令 | 位置 | 状态 | 诊断 | 参数 | 故障 |
|---|---|---|---|---|---|---|---|
| **新固件**（当前）| `11` | `0x00B` | `0x00C` | `0x00D` | `0x00E` | `0x00F` | `0x010` |
| **旧固件**（回滚后）| `0x180` | `0x180` | `0x181` | `0x182` | `0x183` | — | `0x080` |

> 本工程 `testcmd`（`../build/test_*`）默认基址 **11**，且 `--base` 被限制在
> **11..120**（与固件 `CLAW_CAN_ID_MAX_BASE = 120` 一致）。
> 所以 `0x180 = 384` **超出本工程允许范围**：板子上若是旧固件，本工程的
> `test_*` 全都认不出它，只能改用 `legacy/host_demo/`（基址硬编码 0x180）。
> 这也是当初升级 can1 板固件的原因之一。

旧固件还**不支持**这两个 opcode，发了会被静默忽略（表现为"电机不动、霍尔码冻结"）：

| opcode | 名称 | 旧固件 |
|---|---|---|
| `0x0E` | `RUN_IN`（连续满占空比跑合）| ❌ 忽略 |
| `0x0F` | `SET_CAN_ID`（基址写 Flash 持久化）| ❌ 忽略 |

---

## 四、烧录：需要准备什么

### 4.1 硬件

| 项 | 要求 |
|---|---|
| 下载器 | **ST-Link V2**（克隆版可用，实测 `V2J46S7` 通过）|
| 接线 | `SWDIO → PA13`、`SWCLK → PA14`、`GND → GND`、`3.3V` 可选供电 |
| NRST | **可不接** —— `st-flash --reset` 用 AIRCR 软复位，实测无 NRST 正常 |
| 板子供电 | 12 V 给电机侧；ST-Link 的 3.3V 只供 MCU 逻辑（可选）|

> ⚠ 若要用 `unbrick`（connect-under-reset），**NRST 必须接**。

### 4.2 软件（本机现状）

```
arm-none-eabi-objcopy   ✅ 已装（/usr/bin/arm-none-eabi-objcopy，13.2.1）
arm-none-eabi-size      ✅ 已装
st-flash                ✅ 已装（/usr/bin/st-flash）
st-info                 ✅ 已装
```

若换机器缺失，需要 sudo 自行安装：

```bash
sudo apt update && sudo apt install -y stlink-tools gcc-arm-none-eabi binutils-arm-none-eabi
# 免 root 访问 ST-Link（可选）
sudo cp /usr/lib/udev/rules.d/49-stlinkv*.rules /etc/udev/rules.d/ 2>/dev/null || true
sudo udevadm control --reload-rules && sudo udevadm trigger
```

### 4.3 不支持的两条路（已排除）

| 方式 | 为什么不行 |
|---|---|
| USB DFU | `PA11/PA12` 已分给 `CAN_RX/CAN_TX`，没有 USB 外设可用 |
| 串口 ISP | `PA9/PA10` 被 `TIM1_CH2/CH3` PWM 占用（三路电机 PWM）|

→ **只能走 SWD**。

---

## 五、`burn.sh` 用法

```bash
cd HANDS/Hands_ctl_NEW/driver

./burn.sh check                              # 只看工具/镜像，不碰设备
./burn.sh backup                             # 回读 64 KB 整片存档
./burn.sh flash <file.hex|file.bin>          # 擦除 + 写入 + 复位  ★ 最常用
./burn.sh write <file.hex|file.bin>          # 只写不擦
./burn.sh erase                              # 整片擦除
./burn.sh rollback                           # 烧回 legacy/firmware_hex_bin/can1_old_rollback.hex
./burn.sh unbrick <file>                     # connect-under-reset 抢救
```

两个通用开关：

| 开关 | 作用 |
|---|---|
| `--dry-run` | **只打印将执行的命令**，不调 `st-flash`、不碰设备（唯一的例外：hex→bin 的 `objcopy` 是纯本地文件转换，仍会执行，这样 dry-run 打印的 bin 路径与大小都是真实的）|
| `--yes` | 跳过交互确认（危险）|

### 内部自动做的事

1. **hex → bin 自动转换**（★ 头号踩坑）

   ```bash
   # 直接烧 hex 会失败：
   st-flash write can1_new_claws_control_1.hex 0x08000000
   # ERROR: The size exceeds the size of the flash (0x00010000 bytes available)
   #        ↑ st-flash 不解析 Intel HEX，把文件大小 75815 当成原始字节数
   ```

   脚本会先 `arm-none-eabi-objcopy -I ihex -O binary`，并校验产物
   `0 < size ≤ 65536`，再烧 bin。

2. **文件大小护栏**：转出的 bin 超过 64 KB 直接拒绝。
3. **临时 bin 用完即删**（`/tmp/claw_fw_*.bin`）。
4. **非交互环境保护**：没有 `--yes` 又不是 TTY 时直接拒绝执行，避免自动化误烧。

---

## 六、标准烧录流程（实测通过，2026-11-12）

```bash
cd HANDS/Hands_ctl_NEW/driver

# 0) 先备份！万一新固件有问题可以整片回滚
./burn.sh backup

# 1) 看一遍命令，确认无误（不碰设备）
./burn.sh flash firmware_backup/2026-11-12/can1_new_claws_control_1.hex --dry-run

# 2) 真正烧录
./burn.sh flash firmware_backup/2026-11-12/can1_new_claws_control_1.hex

# 3) 验证（自行执行，会读 CAN 总线）
candump -n 20 can0     # 新固件应看到 00B / 00C / 00D / 00E / 00F / 010
```

成功时的 `st-flash` 输出：

```
Attempting to write 26936 (0x6938) bytes to stm32 address: 134217728 (0x8000000)
27/27 pages written
Starting verification of write complete
Flash written and verified! jolly good!
NRST is not connected --> using software reset via AIRCR
Go to Thumb mode
```

回读校验（可选）：

```bash
st-flash read /tmp/readback.bin 0x08000000 0x6938
cmp /tmp/readback.bin firmware_backup/2026-11-12/can1_new_claws_control_1.bin && echo 一致
```

---

## 七、回滚

```bash
./burn.sh rollback            # = erase + 烧 legacy/firmware_hex_bin/can1_old_rollback.hex
candump -n 20 can1            # 应恢复为 181 / 182 / 183
```

需要**连配置页一起**精确恢复（例如基址被 `SET_CAN_ID` 改过）时，烧全片镜像：

```bash
./burn.sh flash legacy/firmware_hex_bin/can1_stm32f103c8_old_full.bin
```

> 回滚后基址变回 `0x180 = 384`，超出本工程 `--base` 允许范围（11..120），
> `test_*` **完全无法与该板通信**，必须改用 `legacy/host_demo/`。
> 回滚前请确认确实需要旧固件（旧固件没有 `RUN_IN` / `SET_CAN_ID`）。

---

## 八、变砖抢救

症状：`st-flash` 报 `unknown chip id` / `Can not connect to target` /
反复 `Failed to enter SWD mode`。

```bash
# 1) 把 ST-Link 的 NRST 接到板子的 NRST
# 2) connect-under-reset 擦除 + 重烧
./burn.sh unbrick firmware_backup/2026-11-12/can1_new_claws_control_1.bin
```

原理：`--connect-under-reset` 会在释放复位**之前**抢占 SWD，可以绕过
"用户代码一上电就把 SWD 引脚复用掉 / 进了死循环 / 开了看门狗" 这类情况。

极端情况（选项字节被改成了读保护）才需要 `st-flash --connect-under-reset
unlock`，**这会整片擦掉**，务必先确认有备份。

---

## 九、改固件源码后怎么出镜像

固件工程是 **Keil MDK 工程，没有 Makefile**（`firmware/MDK-ARM/claws_control_1.uvprojx`）。

| 方式 | 说明 |
|---|---|
| Keil MDK（Windows）| 打开 `.uvprojx` → Build → 产物在 `MDK-ARM/claws_control_1/claws_control_1.hex` |
| 只编译不烧（本机可做）| `arm-none-eabi-gcc` 已装，可对 `App/Src/*.c` 做 `-c` 语法/警告检查 |
| 出 hex 后 | 拷到 `firmware_backup/<日期>/` 归档，再 `./burn.sh flash <新的hex>` |

**归档约定**：每次烧录前把「当次原始固件」和「新固件」都放进
`firmware_backup/<YYYY-MM-DD>/`，并在该目录写一份 `README.md` 记录
工具版本、芯片 ID、代码范围、验证结果（参照 `2026-11-12/README.md`）。

---

## 十、安全红线

1. **烧录前必须备份**：`./burn.sh backup`。整片擦除后没备份就只能靠
   `firmware_backup/` 里既有镜像了。
2. **第一次先 `--dry-run`**：确认要烧的是哪个文件。
3. **烧录时电机可能抽动**：固件复位后 `ClawControl_Init()` 会清零
   `position_counts`，若此时电机仍在受力，上电瞬间会有小抖动。建议
   **断电或让手爪处于自由状态**再烧。
4. **新固件烧完必须重新标零**：`SET_ZERO` 只写 RAM，每个上电周期都要重标。
5. **`--yes` 不要写进脚本**：交互确认是最后一道防呆。
6. **不要 `st-flash write xxx.hex`**：一定会失败，见 §5。

---

## 十一、和上层代码的对应关系

| 底层（本目录） | 上层（`../`） |
|---|---|
| `App/Inc/claw_protocol.h` | `hands2can/claw_protocol.h`（C++ 镜像，**常量必须同步**）|
| `App/Inc/claw_profiles.h`（12 行 PID 表）| `hands_motorctl_module/claw_config.h` 的 `group1()~group4()` |
| `App/Src/claw_control.c` 的状态机 | `hands_motorctl_module/claw_controller.cpp` |
| `App/Src/claw_control.c` 的 `HallEdgeIRQ` | `hands_motorctl_module/position_ctrl_logic.h` 的 `HallWatchdog` |
| `host_demo/claw_protocol.py` | `hands2can/claw_codec.cpp`（三方同源，改一处要改三处）|

> ⚠️ 改协议/常量时，**C 固件、C++ 上层、Python host_demo 三处必须一起改**，
> 否则会出现"发得出去、设备不认"的静默失败。
