# Walking_System —— 腿臂 + 手爪 控制系统交付工程

本工程是四腿（A/B/C/D，每腿四关节）腿臂模组 + 三指手爪的完整控制代码，
覆盖「钛虎 CRA 关节电机（CAN）」「金钢 MPT 磁编码器（RS485）」「坤维 HIT 扭矩
传感器（CAN）」「鲲弘 USB2CAN 通道」「手爪（CAN）」五类硬件的驱动、控制、
测试与数据分析。

> **默认离线**：本工程所有工具都必须先能在没有硬件的情况下跑通（`--dry-run` /
> `< /dev/null` / `legs_single_dry_run`）。加确认词或 `--execute` 才会真的发帧。

---

## 一、快速上手

```bash
# 1) 构建（唯一构建入口，产物全在 build/）
cmake -S . -B build
cmake --build build -j

# 2) 离线自检（不打开 CAN、不发任何帧）
./build/bin/legs_single_dry_run
./build/bin/claw_selftest

# 3) 起 CAN 通道（需 root；kcanctl 来自鲲弘驱动）
sudo ./build/bin/kcanctl up can0 1000000

# 4) 交互式调试入口
./build/bin/leg_tools         # 单电机 / 单关节
./build/bin/single_leg_tools  # 单腿自检 / 回零
./build/bin/mpt_tools         # MPT 编码器
```

**内核驱动不归 CMake 管**：`kcan.ko` 由鲲弘自带脚本用 Kbuild 编译。

```bash
sudo bash src/kunhong/build.sh      # 产出 kcan.ko
```

---

## 二、目录结构

| 目录 | 内容 |
|---|---|
| [include/](./include) | 对外头文件，只有 `taihu/` 一层，17 个 API 头。内部头不在此，随源码留在 `src/<库>/` |
| [src/](./src) | 静态库源码：`leg/`（13）、`hand/`（6）、`mpt/`（1）、`system/`（1）、`torque/`（1）、`kunhong/`（内核驱动树） |
| [tools/](./tools) | 可执行工具：`leg/`、`mpt/`、`hand/`、`single_leg/`、`system/`、`torque/`、`kunhong/` |
| [tests/](./tests) | 测试源码：`hand/`（11 个测试被编进 `claw_test` / `claw_selftest`）、`firmware/`（手爪固件工程） |
| [params/](./params) | 运行参数：`joint/`（16 关节 MIT 参数 + 前馈库 + 4 份辨识结果 + 快照）、`claw/`（4 指参数） |
| [data_logger/](./data_logger) | 运行数据。**固定文件名、每次运行覆盖**，留档请自行另存 |
| [docs/](./docs) | 项目自产文档：电机/关节/编码器/手爪/3588 六个专题 + 权威协议 |
| [trajectory/](./trajectory) | `gen/` 轨迹生成脚本（10 个 Python）、`trajec/` 轨迹与步态数据 |
| [draw/](./draw) | 画图脚本（`make_pics/`）与已出图片（`pics/`） |
| [ui/](./ui) | 前馈辨识 UI（`joint_ff_ui.py`） |
| [information/](./information) | 厂家原始资料（钛虎 / MPT / 手爪 / 扭矩 / 鸣志），**只读参考** |
| `build/` | 构建输出：`build/bin/` 可执行、`build/lib/` 静态库（不入版本库） |

---

## 三、静态库

| 库 | 子系统 | 依赖 |
|---|---|---|
| `build/lib/libleg.a` | 钛虎 CRA 关节模组 + 单腿四关节协同 | `libmpt.a` |
| `build/lib/libmpt.a` | 金钢 MPT 磁编码器（RS485） | — |
| `build/lib/libhand.a` | 手爪（三指） | — |
| `build/lib/libbringup.a` | 单腿开机自检 `runBringUp()`（腿臂自检→解抱闸→回 0 位→上电放行→手爪自检） | `libleg.a` + `libhand.a` |
| `build/lib/libtorque.a` | 坤维 HIT 扭矩传感器 | — |
| `build/lib/libsystem.a` | 3588 上下位机协议 + xlsx 读取 | ZLIB |
| `libkunhong.a` / `kcan.ko` | 鲲弘 USB2CAN（内核模块，Kbuild 产出） | — |

---

## 四、可执行一览

### 4.1 交互式工具集（推荐入口）

| 程序 | 功能 |
|---|---|
| `leg_tools` | ① `motor` 单电机调试：总线工具（扫描/诊断/改 ID/标零/低压阈值）、键盘速度控制、位置与正弦轨迹；② `joint` 单关节调试：选 A1~D4，按该关节 MIT 参数跑五次多项式轨迹（起终点、时长由键盘输入，强制关节限位校验） |
| `single_leg_tools` | 选腿 A~D 后：① 开机自检（通信诊断 + CAN 探针，成功即结束）；② 腿臂回 0 位（逐关节按限位内插值回零） |
| `mpt_tools` | MPT 编码器集合：读数、RTT 基准、MPT→MIT 桥接、编码器↔CAN 桥 |
| `claw_menu` | 手爪交互菜单 |

### 4.2 单电机 / 单关节

| 程序 | 功能 | 硬件 |
|---|---|---|
| `taihu_motor_query` | 只读查询电机状态（白名单读取帧） | 真机 |
| `taihu_motor_set_limits` | 写入电流/力矩上下限 | 真机 |
| `mit_motor_control` | 单电机 MIT 闭环，支持 `--simulate` | 真机/仿真 |
| `generate_mit_trajectory` | 离线生成 MIT 轨迹 CSV | 离线 |
| `p_joint_mit_control` / `y_joint_mit_control` | P / Y 关节单关节 MIT 控制 | 真机 |
| `p_joint_mit_test_P1/P2` / `y_joint_mit_test_Y1/Y2` | 四个关节的 MIT 联调测试 | 真机 |
| `p2_motor_feedback_test` | P2 关节纯电机端反馈闭环（排除编码器） | 真机 |

### 4.3 单腿 / 整腿

| 程序 | 功能 | 硬件 |
|---|---|---|
| `legs_single_dry_run` | **离线自检**：参数 → 轨迹 → 日志全链校验 | 离线 |
| `legs_single_main` | 单腿四关节闭环主程序 | 真机 |
| `legs_single_claw_main` | 腿臂四关节 + 三指手爪协同 | 真机 |
| `leg_claw_cycle` | 腿 + 手爪联合调试循环 | 真机 |
| `taihu_singleleg_step_xCAN` | 单腿步态，可切 CAN 通道 | 真机 |

### 4.4 整机 / 上位机

| 程序 | 功能 | 硬件 |
|---|---|---|
| `walk_control_V1` | 整机步态控制 V1 | 真机 |
| `upper_control` | 3588 上位机（读 xlsx 步态，链 ZLIB） | 真机 |
| `lower_control` | 3588 下位机 | 真机 |
| `leg_goto_zero` | 回零（3588 侧入口） | 真机 |

### 4.5 MPT 编码器单跑入口

| 程序 | 功能 |
|---|---|
| `taihu_mpt_encoder` | MPT 编码器读数（可选 CSV 日志） |
| `mpt2mit_read_test` | MPT 读数自检（纯编码器，不碰 CAN） |
| `encoder_rtt_bench` | 编码器往返时延基准 |
| `taihu_encoder_can_bridge` | 编码器 → CAN 桥 |

### 4.6 手爪

| 程序 | 功能 | 硬件 |
|---|---|---|
| `claw_selftest` | 4 组纯软件自测（codec / logic / position / sim），离线必跑 | 离线 |
| `claw_test` | 7 个联调子命令（rotate / jog / grip / seek_open / monitor / params / positionctrl） | 真机 |
| `claw_demo` | 手爪跑合 / 演示 | 真机 |

### 4.7 通道与传感器

| 程序 | 功能 | 硬件 |
|---|---|---|
| `kcanctl` | 鲲弘 USB2CAN 通道管理（纯 C） | 需 root |
| `taihu_torque_sensor` | 坤维 HIT 扭矩传感器读数 | 真机 |

---

## 五、运行约定

1. **参数文件按当前目录查找**。所有工具先找 `legs_joint_params.json`，再回退
   `params/joint/`、`../params/joint/`，所以**从工程根运行总能用**。
2. **日志固定文件名、每次覆盖**。见 [include/taihu/log_paths.h](./include/taihu/log_paths.h)：
   运行数据统一写到 `data_logger/`，不按日期分目录、不自动加序号。
3. **凡是会动硬件的工具都要求现场确认**：打字确认（如 `RUN`）或显式
   `--execute` / `--confirm`；不带这些参数只打印计划、不发帧。
4. **每次只用一条腿的一个 CAN 通道**。`can0`~`can3` 对应腿 A~D。
   `legs_single_dry_run` 会打印编码器共用告警：同一时刻只应插一个编码器。

---

## 六、硬件接口

| 硬件 | 接口 | 默认参数 |
|---|---|---|
| 钛虎 CRA 关节电机 | SocketCAN | 1 Mbps，关节 A1 起：`can0` id=1 |
| 金钢 MPT 磁编码器 | RS485 串口 | `/dev/ttyUSB0`，2500000 8N1 |
| 坤维 HIT 扭矩传感器 | CAN | 见 `docs/protocol/` |
| 鲲弘 USB2CAN | USB → SocketCAN | `kcan.ko` + `kcanctl` |
| 手爪 | SocketCAN | `can0`，base_id=11 |

---

## 七、文档索引

| 文档 | 内容 |
|---|---|
| [docs/api.md](./docs/api.md) | 钛虎电机控制 API |
| [docs/joint_mit_controller.md](./docs/joint_mit_controller.md) | 单关节 MIT 控制封装 |
| [docs/mit_motor_test.md](./docs/mit_motor_test.md) | MIT 单电机测试 |
| [docs/mpt_encoder_joint_test.md](./docs/mpt_encoder_joint_test.md) | MPT 编码器单关节准备 |
| [docs/p_joint_mit_test.md](./docs/p_joint_mit_test.md) | P 关节编码器 + MIT 联调（最详细） |
| [docs/y_joint_mit_test.md](./docs/y_joint_mit_test.md) | Y 关节 MIT 联调（直驱） |
| [docs/p2_motor_feedback_test.md](./docs/p2_motor_feedback_test.md) | P2 纯电机端反馈闭环 |
| [docs/protocol/腿臂状态反馈与状态码说明.md](./docs/protocol/腿臂状态反馈与状态码说明.md) | **权威协议**：状态位、错误码、心跳 |
| [docs/protocol/step_protocol.pdf](./docs/protocol/step_protocol.pdf) | 上位机 ⇄ 下位机协议 V2.0 |
| [docs/joint_ff_ui.md](./docs/joint_ff_ui.md) | 前馈辨识 UI 说明书 |
| [docs/hand/README.md](./docs/hand/README.md) | 手爪工程说明 |
| [docs/hand/手爪第一步_单机调试行动路线.md](./docs/hand/手爪第一步_单机调试行动路线.md) | 手爪接入第一步 |
| [docs/hand/firmware/](./docs/hand/firmware) | 手爪驱动板与固件说明 |
| [docs/3588/README.md](./docs/3588/README.md) | 3588 腿臂上下位机使用文档 |

> **关于 docs/ 里的 include 写法**：这批文档是上游原稿原样收录，其中出现的
> `#include "Motorctl_CAN/xxx.h"`、`"MPTctl_BUS2CAN/xxx.h"`、`"include/leg/xxx.h"`
> 等路径属于**旧布局**。本树已统一为：对外 API 一律 `#include "taihu/xxx.h"`，
> 内部头一律裸名（靠 `-Isrc/leg` 等根命中），`/include` 只剩 `taihu/` 一层 17 个头。
> 读文档时请按此换算，不要照抄旧路径。

---

## 八、安全须知

- **上电前先确认机械限位**。所有关节参数（`params/joint/legs_joint_params.json`）
  里的 `limit_deg` 是软件最后一道防线，不要为了跑通而放宽。
- **`kp`/`kd` 不要随意加大**。首次上电建议先只读反馈（`taihu_motor_query`），
  确认编码器方向与 `joint_to_motor_sign` 一致，再使能闭环。
- **同一时刻只插一个 MPT 编码器**。多腿同时运行时每条腿各接一个独立串口。
- **`kcanctl` 需要 root**，且 `ip link set` 类操作会影响整机网络，勿在共用机器上试。