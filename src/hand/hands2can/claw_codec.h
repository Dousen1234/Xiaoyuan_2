// =============================================================================
//  claw_codec.h  ——  纯编解码层（无 IO、无状态，可完全离线单测）
//
//  这一层只负责「结构体 ↔ 8 字节」的双向转换，**不做任何传输**。
//  所有状态机（心跳、看门狗、等待到位、清故障）都在
//  hands_motorctl_module/claw_controller.h 里。
//
//  这样拆分的好处：
//    - 编解码可以被 selftest_codec 用固定向量逐字节验证，不需要 CAN 硬件；
//    - 想换成 CAN-FD 或 cxcanfd 设备时，只改传输层，编解码一行不动。
// =============================================================================
#pragma once

#include <cstddef>
#include <cstdint>
#include <string>

#include "claw_protocol.h"

namespace hands2can {

// ============================== 小工具 ==============================
std::string sfmt(const char* fmt, ...)
#if defined(__GNUC__)
    __attribute__((format(printf, 1, 2)))
#endif
    ;

std::string to_hex(const uint8_t* data, size_t len);
std::string to_hex(const Frame& frame);

/// 把 State / Result / 故障位翻译成人话，日志和报错都用它。
const char* state_name(State state);
const char* result_name(Result result);
std::string fault_text(uint8_t fault_mask);

// ============================== CRC ==============================
/// CRC-8/SAE-J1850：多项式 0x1D，初值 0xFF，末尾异或 0xFF。
/// 与固件 ClawProtocol_Crc8 逐位一致，改动会直接导致所有命令被静默丢弃。
uint8_t crc8(const uint8_t* data, size_t len);

// ============================== 编码 ==============================
/// 通用命令帧。speed_byte 就是第 [6] 字节，语义随 opcode 变（见 claw_protocol.h）。
Frame encode_command(uint8_t sequence,
                     Opcode  opcode,
                     uint8_t flags       = 0,
                     int16_t target_cdeg = 0,
                     uint8_t speed_byte  = 0);

/// RUN_IN：恒定 1000‰ 占空比连续转，方向由 direction(0/1) 决定。
/// 不合法参数抛 std::invalid_argument（本层不抛 ClawError，保持零依赖）。
Frame encode_run_in(uint8_t sequence, int direction, uint8_t motor_mask = kAllMotorsMask);

/// 相对位移命令。固件要求速度是 0（用默认 40 drpm）或 4.0..17.0 rpm。
Frame encode_relative_move(uint8_t sequence,
                           double  angle_deg,
                           double  speed_rpm,
                           uint8_t motor_mask = kAllMotorsMask);

// ============================== 解码 ==============================
/// 把一帧反馈解成 Feedback。不认识的 ID / 非法格式一律返回 Kind::Unknown，
/// 不抛异常 —— 总线上随时可能有别的设备在说话。
///
/// base_id 用于判断这帧属于哪块板：ID 必须落在 base..base+5 之间。
Feedback decode_frame(const uint8_t* data,
                      uint8_t        dlc,
                      uint32_t       can_id,
                      uint16_t       base_id);

}  // namespace hands2can