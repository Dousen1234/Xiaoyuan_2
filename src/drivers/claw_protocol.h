// =============================================================================
//  claw_protocol.h  ——  手爪总线协议的纯定义层（常量 / 枚举 / 帧结构）
//
//  本文件只有「定义」，没有任何函数实现、没有任何 IO，可被任意层包含。
//
//  ┌─────────────────────────────────────────────────────────────────────────┐
//  │  帧格式速查（经典 CAN、11 位标准帧、8 字节、1 Mbit/s、FD 关闭）          │
//  ├─────────────────────────────────────────────────────────────────────────┤
//  │  命令帧  base+0    [0]ver=1 [1]seq [2]opcode [3]flags                   │
//  │                    [4:5]int16 小端  [6]随 opcode 变义  [7]CRC8          │
//  │  位置帧  base+1    [1]state [2:7] 三路角度 int16（0.01° 单位）           │
//  │  状态帧  base+2    [1]seq [2]state [3]fault [4:5]同步误差 [6]命令龄×10ms │
//  │                    [7]低4位=result，bit7=target_reached                 │
//  │  诊断帧  base+3    [1:3]三路霍尔码 [4:6]占空比÷4 [7]计数器               │
//  │  参数帧  base+4    [1]seq [2]参数ID [3]通道 [4:5]值 [6]result [7]CRC8     │
//  │  故障帧  base+5    与状态帧同格式（固件主动上报故障时用）                 │
//  ├─────────────────────────────────────────────────────────────────────────┤
//  │  ★ 命令帧第 [6] 字节随 opcode 变义，这是最容易踩的坑：                     │
//  │      SET_TARGET / SET_TARGET_Mx → 速度 deci-rpm（0=默认 40，或 40..170） │
//  │      RUN_IN                     → 电机掩码 bit0..bit2（写 0 等价于 7）   │
//  │      JOG / SEEK_OPEN            → 电机编号 1..3                          │
//  │      PARAM_GET / PARAM_SET      → 参数通道 1..3                          │
//  └─────────────────────────────────────────────────────────────────────────┘
// =============================================================================
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace hands2can {

// ============================== 协议常量 ==============================
inline constexpr uint8_t  kProtocolVersion     = 1;
inline constexpr uint16_t kDefaultBaseId       = 11;
inline constexpr uint16_t kBaseIdMin           = 11;
inline constexpr uint16_t kBaseIdMax           = 120;
inline constexpr uint8_t  kDlc                 = 8;

/// 每个驱动板固定带 3 路电机（3 个 MS4931 驱动片）。
inline constexpr int     kMotorCount           = 3;
inline constexpr uint8_t kAllMotorsMask        = 0x07;

// ---- 命令帧标志位 ----
inline constexpr uint8_t kFlagRelative         = 0x01;

// ---- 固件侧的看门狗与静默期（上位机必须配合）----
inline constexpr int    kCommandWatchdogMs     = 500;   ///< 固件 500ms 收不到命令 → 锁 0x80
inline constexpr int    kDirectionQuietMs      = 300;   ///< 换向前要求同通道 300ms 无霍尔边沿

// ---- 上位机侧的时间参数 ----
inline constexpr double kHeartbeatSeconds      = 0.2;   ///< 心跳周期（必须 < 0.5s）
inline constexpr double kDirectionSettleSeconds= 0.15;  ///< 停机后等待换向静默期（固件 2026-12-08 起 QUIET=100ms）

// ---- 故障位 ----
inline constexpr uint8_t kFaultMotor1          = 0x01;
inline constexpr uint8_t kFaultMotor2          = 0x02;
inline constexpr uint8_t kFaultMotor3          = 0x04;
inline constexpr uint8_t kFaultSync            = 0x40;
inline constexpr uint8_t kFaultCommTimeout     = 0x80;

// ---- 参数 ID（与固件 claw_control.c:parameter_command 一致）----
//  固件里 id 分两类：按通道(MOTOR) 和 全局(GLOBAL)。
//  id=13 只读，返回 CLAW_PROFILE_GROUP。
inline constexpr uint8_t kParamKp              = 1;    ///< ×10
inline constexpr uint8_t kParamKi              = 2;    ///< ×10
inline constexpr uint8_t kParamKd              = 3;    ///< ×10
inline constexpr uint8_t kParamIntegralLimit   = 4;
inline constexpr uint8_t kParamMinPwm          = 5;
inline constexpr uint8_t kParamMaxPwm          = 6;
inline constexpr uint8_t kParamStartupPwm      = 7;
inline constexpr uint8_t kParamStartupCounts   = 8;
inline constexpr uint8_t kParamStartupMs       = 9;
inline constexpr uint8_t kParamGlobalSeekPwm   = 10;
inline constexpr uint8_t kParamSeekStallMs     = 11;
inline constexpr uint8_t kParamSeekTimeoutMs   = 12;
inline constexpr uint8_t kParamProfileGroup    = 13;   ///< 只读
inline constexpr uint8_t kParamGripPwm         = 14;
inline constexpr uint8_t kParamGripStallMs     = 15;
inline constexpr uint8_t kParamGripTimeoutMs   = 16;
inline constexpr uint8_t kParamSeekPwm         = 17;
inline constexpr uint8_t kParamHoldPwm         = 18;

// ============================== 枚举 ==============================
enum class Opcode : uint8_t {
  SetTarget   = 0x01,   ///< [6]=速度 deci-rpm
  Stop        = 0x02,
  ClearFault  = 0x03,
  SetZero     = 0x04,
  Heartbeat   = 0x05,
  SetTargetM1 = 0x06,   ///< [6]=速度 deci-rpm
  SetTargetM2 = 0x07,
  SetTargetM3 = 0x08,
  Jog         = 0x09,   ///< [6]=电机编号 1..3
  SeekOpen    = 0x0A,   ///< [6]=电机编号 1..3
  ParamSet    = 0x0B,   ///< [3]=参数ID [4:5]=值 [6]=通道
  ParamGet    = 0x0C,   ///< [3]=参数ID [6]=通道
  Grip        = 0x0D,
  RunIn       = 0x0E,   ///< [6]=电机掩码
  SetCanId    = 0x0F,
};

enum class State : uint8_t {
  Idle   = 0,
  Moving = 1,
  Hold   = 2,
  Fault  = 3,
};

enum class Result : uint8_t {
  Ok      = 0,
  Busy    = 1,
  Fault   = 2,
  Range   = 3,
  Invalid = 4,
};

// ============================== 反馈结构 ==============================
/// 位置帧 base+1：三路关节角度（0.01° 单位解出来转成度）。
/// ★ 固件用 clamp_i16 硬钳位，累计超过 327.67° 后会永久贴边，
///   详见 hands_motorctl_module/position_ctrl_logic.h 里的饱和判定。
struct PositionFeedback {
  State  state                   = State::Idle;
  double angles_deg[kMotorCount] = {0.0, 0.0, 0.0};
};

struct StatusFeedback {
  uint8_t sequence       = 0;
  State   state          = State::Idle;
  uint8_t fault_mask     = 0;
  double  sync_error_deg = 0.0;
  int     command_age_ms = 0;
  Result  result         = Result::Ok;
  bool    target_reached = false;
};

struct DiagnosticFeedback {
  uint8_t hall_codes[kMotorCount]    = {0, 0, 0};
  int     duty_permille[kMotorCount] = {0, 0, 0};
  uint8_t counter                    = 0;
};

struct ParameterFeedback {
  uint8_t sequence = 0;
  uint8_t param_id = 0;
  int16_t value    = 0;
  Result  result   = Result::Ok;
};

struct Feedback {
  enum class Kind { Unknown, Position, Status, Fault, Diagnostic, Parameter };

  Kind kind = Kind::Unknown;

  PositionFeedback   position{};
  StatusFeedback     status{};
  DiagnosticFeedback diagnostic{};
  ParameterFeedback  parameter{};
};

// ============================== 帧类型 ==============================
using Frame = std::array<uint8_t, kDlc>;

}  // namespace hands2can