// =============================================================================
//  claw_codec.cpp  ——  纯编解码实现（无 IO、无状态）
// =============================================================================
#include "claw_codec.h"

#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <stdexcept>
#include <vector>

namespace hands2can {
namespace {

// Linux CAN 帧标志位（本地定义，避免本层依赖 <linux/can.h>，
// 这样 selftest_codec 可以在任何平台上编译运行）。
constexpr uint32_t kEffFlag = 0x80000000U;
constexpr uint32_t kRtrFlag = 0x40000000U;
constexpr uint32_t kErrFlag = 0x20000000U;
constexpr uint32_t kSffMask = 0x000007FFU;

}  // namespace

// ============================== 小工具 ==============================
std::string sfmt(const char* fmt, ...) {
  char    stack_buf[512];
  va_list args;
  va_start(args, fmt);
  const int needed = std::vsnprintf(stack_buf, sizeof(stack_buf), fmt, args);
  va_end(args);
  if (needed < 0) return std::string();
  if (static_cast<size_t>(needed) < sizeof(stack_buf)) return std::string(stack_buf);

  // 超出栈缓冲时转堆，避免截断把关键报错信息吃掉。
  std::vector<char> heap(static_cast<size_t>(needed) + 1);
  va_start(args, fmt);
  std::vsnprintf(heap.data(), heap.size(), fmt, args);
  va_end(args);
  return std::string(heap.data());
}

std::string to_hex(const uint8_t* data, size_t len) {
  static const char kDigits[] = "0123456789ABCDEF";
  std::string       out;
  out.reserve(len * 3);
  for (size_t i = 0; i < len; ++i) {
    if (i) out += ' ';
    out += kDigits[(data[i] >> 4) & 0x0F];
    out += kDigits[data[i] & 0x0F];
  }
  return out;
}

std::string to_hex(const Frame& frame) { return to_hex(frame.data(), frame.size()); }

const char* state_name(State state) {
  switch (state) {
    case State::Idle:   return "IDLE";
    case State::Moving: return "MOVING";
    case State::Hold:   return "HOLD";
    case State::Fault:  return "FAULT";
  }
  return "?";
}

const char* result_name(Result result) {
  switch (result) {
    case Result::Ok:      return "OK";
    case Result::Busy:    return "BUSY";
    case Result::Fault:   return "FAULT";
    case Result::Range:   return "RANGE";
    case Result::Invalid: return "INVALID";
  }
  return "?";
}

std::string fault_text(uint8_t fault_mask) {
  if (fault_mask == 0) return "无故障";

  std::string out;
  auto        append = [&out](const std::string& piece) {
    if (!out.empty()) out += " + ";
    out += piece;
  };

  for (int motor = 1; motor <= kMotorCount; ++motor) {
    if (fault_mask & (1u << (motor - 1))) append(sfmt("电机%d(堵转/霍尔异常)", motor));
  }
  if (fault_mask & kFaultSync) append("同步超差或运动超时");
  if (fault_mask & kFaultCommTimeout) append("通信超时(心跳丢失)");

  const uint8_t unknown =
      static_cast<uint8_t>(fault_mask & ~(0x07u | kFaultSync | kFaultCommTimeout));
  if (unknown) append(sfmt("未定义位0x%02X", unknown));
  return out;
}

// ============================== CRC ==============================
uint8_t crc8(const uint8_t* data, size_t len) {
  uint8_t crc = 0xFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x80) ? static_cast<uint8_t>((crc << 1) ^ 0x1D)
                         : static_cast<uint8_t>(crc << 1);
    }
  }
  return static_cast<uint8_t>(crc ^ 0xFF);
}

// ============================== 编码 ==============================
Frame encode_command(uint8_t sequence,
                     Opcode  opcode,
                     uint8_t flags,
                     int16_t target_cdeg,
                     uint8_t speed_byte) {
  Frame frame{};
  frame[0] = kProtocolVersion;
  frame[1] = sequence;
  frame[2] = static_cast<uint8_t>(opcode);
  frame[3] = flags;
  // 小端 int16
  frame[4] = static_cast<uint8_t>(static_cast<uint16_t>(target_cdeg) & 0xFF);
  frame[5] = static_cast<uint8_t>((static_cast<uint16_t>(target_cdeg) >> 8) & 0xFF);
  frame[6] = speed_byte;
  frame[7] = crc8(frame.data(), 7);
  return frame;
}

Frame encode_run_in(uint8_t sequence, int direction, uint8_t motor_mask) {
  if (direction != 0 && direction != 1)
    throw std::invalid_argument("RUN_IN 的 direction 只能是 0 或 1");
  if (motor_mask > kAllMotorsMask)
    throw std::invalid_argument("RUN_IN 的电机掩码只能是 0..7");
  // 第 [6] 字节 = 电机掩码（固件把它当 mask 用；写 0 固件会按 7 处理）
  return encode_command(sequence, Opcode::RunIn, direction ? 0x01 : 0x00, 0, motor_mask);
}

Frame encode_relative_move(uint8_t sequence,
                           double  angle_deg,
                           double  speed_rpm,
                           uint8_t motor_mask) {
  Opcode opcode;
  switch (motor_mask) {
    case kAllMotorsMask: opcode = Opcode::SetTarget;   break;
    case 0x01:           opcode = Opcode::SetTargetM1; break;
    case 0x02:           opcode = Opcode::SetTargetM2; break;
    case 0x04:           opcode = Opcode::SetTargetM3; break;
    default:
      throw std::invalid_argument(
          sfmt("位置模式只支持三路同时(7)或单路(1/2/4)，当前掩码=0x%02X", motor_mask));
  }

  const int drpm = static_cast<int>(std::lround(speed_rpm * 10.0));
  if (drpm != 0 && (drpm < 40 || drpm > 170))
    throw std::invalid_argument(
        sfmt("速度必须是 0(默认) 或 4.0..17.0 rpm，当前 %.2f rpm", speed_rpm));

  const double cdeg_f = std::round(angle_deg * 100.0);
  if (cdeg_f < -32768.0 || cdeg_f > 32767.0)
    throw std::invalid_argument(
        sfmt("目标角度 %.2f° 超出 int16（0.01° 单位）范围", angle_deg));

  return encode_command(sequence, opcode, kFlagRelative,
                        static_cast<int16_t>(cdeg_f),
                        static_cast<uint8_t>(drpm));
}

// ============================== 解码 ==============================
Feedback decode_frame(const uint8_t* data, uint8_t dlc, uint32_t can_id, uint16_t base_id) {
  Feedback feedback;

  if ((can_id & kErrFlag) != 0) return feedback;   // 错误帧
  if ((can_id & kRtrFlag) != 0) return feedback;   // 远程帧
  if ((can_id & kEffFlag) != 0) return feedback;   // 扩展帧，固件不用
  if (dlc != kDlc) return feedback;
  if (data[0] != kProtocolVersion) return feedback;

  const uint16_t id = static_cast<uint16_t>(can_id & kSffMask);

  // ---- 位置帧 base+1 ----
  if (id == base_id + 1) {
    PositionFeedback p;
    p.state = static_cast<State>(data[1]);
    for (int m = 0; m < kMotorCount; ++m) {
      const int16_t raw = static_cast<int16_t>(
          static_cast<uint16_t>(data[2 + m * 2]) |
          (static_cast<uint16_t>(data[3 + m * 2]) << 8));
      p.angles_deg[m] = raw / 100.0;
    }
    feedback.kind     = Feedback::Kind::Position;
    feedback.position = p;
    return feedback;
  }

  // ---- 状态帧 base+2 / 故障帧 base+5（同格式）----
  if (id == base_id + 2 || id == base_id + 5) {
    StatusFeedback s;
    s.sequence   = data[1];
    s.state      = static_cast<State>(data[2]);
    s.fault_mask = data[3];
    const int16_t sync_raw = static_cast<int16_t>(
        static_cast<uint16_t>(data[4]) | (static_cast<uint16_t>(data[5]) << 8));
    s.sync_error_deg = sync_raw / 100.0;
    s.command_age_ms = static_cast<int>(data[6]) * 10;
    s.result         = static_cast<Result>(data[7] & 0x0F);
    s.target_reached = (data[7] & 0x80) != 0;
    feedback.kind    = (id == base_id + 5) ? Feedback::Kind::Fault : Feedback::Kind::Status;
    feedback.status  = s;
    return feedback;
  }

  // ---- 诊断帧 base+3 ----
  if (id == base_id + 3) {
    DiagnosticFeedback d;
    for (int m = 0; m < kMotorCount; ++m) {
      d.hall_codes[m]    = data[1 + m];
      d.duty_permille[m] = static_cast<int>(data[4 + m]) * 4;
    }
    d.counter          = data[7];
    feedback.kind      = Feedback::Kind::Diagnostic;
    feedback.diagnostic = d;
    return feedback;
  }

  // ---- 参数帧 base+4 ----
  if (id == base_id + 4) {
    // [1]=seq [2]=参数ID [3]=参数通道 [4..5]=int16 值 [6]=结果 [7]=CRC
    ParameterFeedback p;
    p.sequence = data[1];
    p.param_id = data[2];
    p.value    = static_cast<int16_t>(
        static_cast<uint16_t>(data[4]) | (static_cast<uint16_t>(data[5]) << 8));
    p.result           = static_cast<Result>(data[6] & 0x0F);
    feedback.kind      = Feedback::Kind::Parameter;
    feedback.parameter = p;
    return feedback;
  }

  return feedback;  // Unknown
}

}  // namespace hands2can