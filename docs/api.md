# TaiHu Motor Control API

本文面向需要在其他 C++ 项目中复用驱动的开发者。实现使用 C++17。公开头文件分布在 `include/taihu/`（基础设施）、`Motorctl_CAN/`（电机控制）与 `MPTctl_BUS2CAN/`（编码器）三处，核心静态库目标为 `taihu_core`。

## 复用入口

各模块均位于 `taihu` 命名空间。CAN 设备的打开、关闭由应用程序管理；驱动对象通过 `CanInterface&` 使用已打开的接口。

```cpp
#include "Motorctl_CAN/motor_controller.h"
#include "taihu/socket_can.h"

int main() {
    taihu::SocketCanInterface can;
    if (!can.open("can0", 1000000)) return 1;

    taihu::MotorController motor(can, 1, 1);
    motor.setGearRatio(81.0);
    motor.clearError();
    motor.setPositionKp(4000);
    motor.setPositionKd(60);

    double position_rad = 0.0;
    const bool ok = motor.readPosition(position_rad);
    motor.stop();
    can.close();
    return ok ? 0 : 1;
}
```

构建本仓库并链接核心库：

```cmake
add_subdirectory(path/to/TaiHu_motor_control taihu-build)
target_link_libraries(my_app PRIVATE taihu_core)
```

本仓库的 CMake 还会定义 `tests/` 下的可执行目标。若集成工程不希望生成这些可执行程序，可在自身工程中按根目录 `CMakeLists.txt` 的 `taihu_core` 源文件列表创建库目标，并将 `include/` **与仓库根目录**同时设为公开 include 目录（后者用于 `#include "Motorctl_CAN/..."` 这类写法）。

```bash
cmake -S . -B build
cmake --build build --target taihu_core
```

## CAN 通信层

头文件：`taihu/can_interface.h`、`taihu/socket_can.h`。

| 类型 / 方法 | 用途 |
|---|---|
| `CanFrame` | CAN 帧：`id`、`data[8]`、`dlc`、`is_extended` |
| `CanInterface::open(const char*, int)` | 打开设备；波特率单位 bit/s |
| `CanInterface::close()` | 关闭设备 |
| `CanInterface::send(const CanFrame&)` | 发送 CAN 帧 |
| `CanInterface::receive(CanFrame&, int timeout_ms = 0)` | 接收帧；0 非阻塞，负数无限等待 |
| `CanInterface::drain()` | 清空接收残帧；默认空实现 |
| `SocketCanInterface` | Linux SocketCAN 实现；CAN 速率需预先配置并将接口置为 up |

## 电机控制

头文件：`Motorctl_CAN/motor_controller.h`。构造函数为 `MotorController(CanInterface&, uint32_t tx_id = 1, uint32_t rx_id = 1)`。位置使用输出端弧度，速度使用输出端 rad/s，电流使用 mA；默认减速比为 81，可用 `setGearRatio()` 覆盖。

本类同时提供位置 / 速度 / 电流 / MIT(PT) 四种模式的成员函数。MIT 模式相关接口见下文[单电机 MIT 控制](#单电机-mit-控制)。

| API | 用途 / 协议 |
|---|---|
| `stop()`、`clearError()` | 停止抱闸（`0x02`）；清除错误（`0x0B`） |
| `setMotorId(id)`、`saveParams()`、`resetFactory()` | 改 ID（`0x2E`）、保存 Flash（`0x0E`）、恢复出厂（`0x0F`） |
| `setZeroPosition()`、`setPositionOffset(cnt)` | 硬件标零（`0x50`）、设置软偏移（`0x53`） |
| `readPositionOffset(cnt)`、`readPositionCnt(cnt)` | 读偏移（`0x54`）、读原始位置计数（`0x08`） |
| `setTargetPosition(rad)`、`setTargetVelocity(rad_s)`、`setTargetCurrent(ma)` | 位置（`0x1E`）、速度（`0x1D`）、电流（`0x1C`）控制 |
| `setPositionKp(kp)`、`setPositionKd(kd)` | 设置位置环增益（`0x2B`、`0x2D`） |
| `setVelocityKp(kp)`、`setVelocityKi(ki)`、`setVelocityKd(kd)` | 设置速度环增益（`0x29`、`0x2A`、`0x33`） |
| `readPosition(rad)`、`readVelocity(rad_s)`、`readCurrent(ma)` | 读位置（`0x08`）、速度（`0x06`）、电流（`0x04`） |
| `readCurrentVelocityPosition(ma, rad_s, rad)` | 三合一状态读取（`0x41`），适合周期采样 |
| `readErrorState(bits)`、`readBusVoltage(v)` | 读错误状态（`0x0A`）、母线电压（`0x14`） |
| `readLowVoltageThreshold(v)`、`setLowVoltageThreshold(v)` | 读/设低压阈值（`0x8C` / `0x89`）；设置后重启生效 |

每个读写 API 返回 `bool` 表示通信与解析是否成功。电机 ID 修改后若需掉电保留，需使用新 ID 调用 `saveParams()`。

## 高层电机工具

头文件：`taihu/taihu_tools.h`。

| API | 用途 |
|---|---|
| `initMotor(CanInterface&, const MotorConfig&)` | 按名称、ID、减速比和位置增益创建配置好的 `MotorController` |
| `readMotorStatus(can, id, gear_ratio, status)` | 读取位置、速度、电流、电压和错误状态 |
| `diagnose(can, id)` | 输出诊断信息 |
| `changeCanId(can, cur_id, new_id)` | 修改并保存 CAN ID（1~127） |
| `resetFactory(can, id)` | 恢复并保存出厂设置 |
| `setZeroPosition(can, id)` | 软标零并保存 |
| `setLowVoltageThreshold(can, id, voltage_v)` | 设置低压保护阈值并读回确认 |
| `rotateFromZero(can, id, angle_deg, kp, kd)` | 回零位后旋转指定角度 |

`MotorStatus` 提供 `can_id`、`position_rad`、`velocity_rad_s`、`current_ma`、`bus_voltage_v`、`error_bits`。

## 扭矩传感器

头文件：`taihu/torque_sensor.h`。构造函数 `TorqueSensor(CanInterface&, uint32_t rx_id = 0x10, uint32_t tx_id = 0x15)` 不会打开 CAN；传感器和 CAN 接口生命周期由调用者管理。

主要 API：`requestSingle()` 单次采样；`startContinuous(OutputRate)` / `stopOutput()` 控制连续输出；`startRxThread()` / `stopRxThread()` 管理后台收帧；`latest(Sample&, max_age_ms = 200)` 读取新鲜的配对样本；`startZeroCalib(n = 100)` 校准零偏，`clearZero()` 清除零偏；`samplesPerSecond()` 查询配对采样率。波特率和 ID 可分别通过 `setBaudRate(BaudRate)`、`setId(new_rx_id, new_tx_id)` 修改。

`Sample` 包含同步号、已扣零偏扭矩 `torque_nm`、原始扭矩 `torque_raw_nm`、桥压 `bridge_mv_per_v` 和时间戳。总线上按回复 ID 与 DLC 过滤，能与电机帧共存。改 ID 后需用新 ID 重新构造对象。协议参考：[HIT 扭矩与电压 CAN 协议](manuals/CAN-2Frames-Torque%20and%20Voltage-HIT-V2.0.pdf)。

## MPT 磁编码器

头文件：`MPTctl_BUS2CAN/mpt_encoder.h`。编码器使用独立 RS485/BUS 串口，不经过 CAN。先创建并打开 `Rs485Port`，再将其引用传给 `MptEncoder`：

```cpp
taihu::Rs485Port port;
if (!port.open("/dev/ttyUSB0", 2500000)) return 1;
taihu::MptEncoder encoder(port, taihu::MptEncoder::Protocol::RS485);
taihu::MptEncoder::Sample sample;
if (encoder.readPositionStatus(sample)) {
    // sample.angle_deg, sample.raw, sample.status
}
```

协议枚举为 `Protocol::RS485`（R 款）和 `Protocol::BUS`（D 款）；BUS 地址范围 0~31，默认出厂地址 `0x1F`。`probe()` 可探测协议和地址；`readPosition()` / `readPositionStatus()` 读取位置；`setZero()` 设置零位；`setBusAddress(new_addr)` 修改 BUS 地址（RS485 协议不支持）。`Sample` 提供原始值、角度、圈数、错误/警告位、状态字节和时间戳。串口波特率由型号配置，必须与编码器一致。

协议参考：[MPT 磁编码器数据手册 v0.6](manuals/MPT磁编码器数据手册v0.6.pdf)。

## 轨迹打包（trajectory_pack）

头文件：`Motorctl_CAN/trajectory_pack.h`，实现：`Motorctl_CAN/trajectory_pack.cpp`（已编入 `taihu_core`）。

只做一件事：**输入一段 16 关节轨迹，输出对应的 16-ID CAN 指令帧**。不打开设备、
不发送、不接收、不检查限位，纯计算、无状态、线程安全。发送节奏完全由调用方决定。

```cpp
#include "Motorctl_CAN/trajectory_pack.h"

std::vector<taihu::TrajectoryPoint> traj;   // 你的轨迹
// traj[i].t    采样时刻（秒）
// traj[i].pose 16 个关节端弧度，pose[0] 对应 CAN ID 1

std::vector<taihu::TimedFrame> frames = taihu::TrajectoryPacker::packTrajectory(traj);

for (const auto& tf : frames) {
    can.send(tf.frame);                     // 用你已有的 CAN 接口发出去
}
```

主要 API：

打包逻辑封装在 `taihu::TrajectoryPacker` 类中，全部为 `static` 成员函数（无需实例化）：

| 接口 | 说明 |
|---|---|
| `TrajectoryPacker::packTrajectory(traj)` | **主入口**。N 个采样点 → 最多 N×16 帧，扁平数组，每帧附带所属采样点时刻 `t` |
| `TrajectoryPacker::packPose(pose)` | 单个姿态 → 16 帧（`CanFrame` 列表，不含时间戳） |
| `TrajectoryPacker::encodeAngle(rad)` / `decodeAngle(raw)` | 弧度 ↔ 协议定点值（×10000），纯函数可单测 |
| `TrajectoryPacker::isFinitePose(pose)` | 检查 16 个角是否都是有限值 |
| `TrajectoryPacker::jointId(leg, joint)` / `idToLeg(id)` / `idToJoint(id)` | ID 与腿/关节映射，`static` |
| `JointPose` / `TrajectoryPoint` / `TimedFrame` | `std::array<double,16>` / `{t, pose}` / `{t, CanFrame}` |

命名空间常量（`kTrajTotalJoints`、`kTrajAngleScale`、`kTrajFuncSetPos` 等）仍在 `taihu` 下直接引用。

协议：标准帧，`DLC=5`，`data[0]=0x1E`，`data[1..4]` 为 `int32 小端 = 关节端弧度 × 10000`；
ID = `腿号×4 + 关节号 + 1`，取值 1~16。

> ⚠️ **输入单位是关节端弧度，本库不做任何换算。** 与 `taihu_singleleg_step_xCAN`
> （电机输出端**度**）不同，J2/J3 上有 1:2 锥齿轮，两者差 2 倍，不要混用。

某个关节角是 `NaN`/`Inf` 时，只跳过该关节的帧（不会用 0 顶替），因此返回长度可能
小于 N×16。

轨迹播完如需退出下位机流模式，自行组一帧 `[0x02]` 发出。

`Motorctl_CAN/trajectory_pack.h` 只做纯计算、不涉及任何 IO，由静态库 `taihu_core`
提供；原先用于字节级核对的演示程序已随不再使用的 demo 一起删除，需要验证时可直接
在 `tests/` 下写一个临时程序链接 `taihu_core` 调用 `buildFrames()`。

## 日志与公共配置

- `taihu/motor_logger.h`：`MotorLogger(filename)` 以覆盖模式创建 CSV；按顺序调用 `writeHeader(motor_ids)` 和 `log(timestamp_s, motors)`，其中 `motors` 顺序必须与表头 ID 顺序一致；可用 `isOpen()` 检查和 `close()` 关闭。
- `taihu/config.h`：公共控制周期与到位判定常量，包括 `kLoopPeriodMs`、`kLogSamplePeriodMs`、`kSettleThresholdRad`、`kSettleTimeoutMs`、`kPollPeriodMs`、`kDegToRad`。调用方可直接引用，不应依赖其值替代每个设备的实际配置。

## 注意事项

- CAN 电机控制节点/进程应独占相应 CAN socket，避免多个控制进程同时收发导致命令和响应交错。
- 扭矩传感器可与电机共享 CAN 总线；MPT 编码器走独立串口。
- 标零、修改 ID、恢复出厂和写入 Flash 都会更改设备状态；执行前确认电机已停止，且总线上没有其他同 ID 设备。
- 头文件中的完整签名和协议实现以 `include/taihu/*.h`、`Motorctl_CAN/*.h`、`MPTctl_BUS2CAN/*.h` 与对应 `.cpp` 为准。