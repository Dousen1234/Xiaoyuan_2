// =============================================================================
//  selftest_codec.cpp  ——  纯离线编解码自测（不需要 CAN、不需要硬件）
//
//  验证 crc8 / encode_command / encode_run_in / encode_relative_move /
//  decode_frame 的行为，以及「[6] 字节随 opcode 变义」这个最容易踩的坑。
// =============================================================================
#include <cstdio>
#include <cstring>
#include <cmath>
#include <stdexcept>
#include <string>
#include <vector>

#include "hands2can/claw_codec.h"
#include "hands2can/claw_protocol.h"
namespace claw_selftest_codec {

namespace {

int g_pass = 0;
int g_fail = 0;

void check(bool cond, const char* what) {
  if (cond) {
    ++g_pass;
  } else {
    ++g_fail;
    std::printf("  ❌ %s\n", what);
  }
}

void check_eq(long long got, long long want, const char* what) {
  if (got == want) {
    ++g_pass;
  } else {
    ++g_fail;
    std::printf("  ❌ %s : got %lld, want %lld\n", what, got, want);
  }
}

void section(const char* name) { std::printf("── %s\n", name); }

}  // namespace

int run_cli() {
  using namespace hands2can;

  section("crc8（CRC-8/SAE-J1850，多项式 0x1D，初值 0xFF，末异或 0xFF）");
  {
    const uint8_t zero[4] = {0, 0, 0, 0};
    // 固定向量：全 0 的 4 字节（用独立 Python 实现交叉验证过）
    check_eq(crc8(zero, 4), 0x59, "crc8({0,0,0,0}) == 0x59");
    // SAE-J1850 标准校验向量："123456789" → 0x4B
    const char* check_str = "123456789";
    check_eq(crc8(reinterpret_cast<const uint8_t*>(check_str), 9), 0x4B,
             "crc8(\"123456789\") == 0x4B（SAE-J1850 标准向量）");
    // CRC 自洽性：同一段数据两次计算结果必相同
    check_eq(crc8(zero, 4), crc8(zero, 4), "crc8 幂等");
    // 长度参与运算
    check(crc8(zero, 3) != crc8(zero, 4), "crc8 覆盖不同长度结果不同");
  }

  section("encode_command：小端 int16 + 末尾 CRC");
  {
    const Frame f = encode_command(1, Opcode::SetTarget, kFlagRelative, 2500, 80);
    check_eq(f[0], kProtocolVersion, "f[0] = 版本号 1");
    check_eq(f[1], 1, "f[1] = seq");
    check_eq(f[2], static_cast<int>(Opcode::SetTarget), "f[2] = opcode");
    check_eq(f[3], kFlagRelative, "f[3] = flags");
    check_eq(f[4], 0xC4, "f[4] = 2500 低字节");
    check_eq(f[5], 0x09, "f[5] = 2500 高字节");
    check_eq(f[6], 80, "f[6] = speed_byte");
    check_eq(f[7], crc8(f.data(), 7), "f[7] = crc8(f[0..6])");
  }

  section("encode_command：负角度用补码，且不要被 int16 溢出");
  {
    const Frame f = encode_command(2, Opcode::SetTarget, kFlagRelative, -3000, 40);
    check_eq(f[4], 0x48, "-3000 低字节 0x48");
    check_eq(f[5], 0xF4, "-3000 高字节 0xF4");
  }

  section("encode_run_in：[6] 字节放的是**电机掩码**");
  {
    const Frame f = encode_run_in(3, /*direction=*/1, 0x07);
    check_eq(f[2], static_cast<int>(Opcode::RunIn), "opcode = RunIn");
    check_eq(f[3], 1, "flags = direction = 1");
    check_eq(f[6], 0x07, "f[6] = 掩码 7（不是速度！）");
  }

  section("encode_relative_move：视速度与掩码拒绝非法值");
  {
    const Frame f = encode_relative_move(4, 10.0, 8.0, 0x02);
    check_eq(f[2], static_cast<int>(Opcode::SetTargetM2), "mask=0x02 → SetTargetM2");
    check_eq(f[3], kFlagRelative, "flags = 相对");
    check_eq(f[4], 1000 & 0xFF, "10.00° → 1000 cdeg 低字节");
    check_eq(f[5], (1000 >> 8) & 0xFF, "10.00° → 1000 cdeg 高字节");
    check_eq(f[6], 80, "8.0 rpm → 80 deci-rpm");

    bool threw = false;
    try {
      (void)encode_relative_move(5, 10.0, 1.0, 0x07);   // 1.0 rpm 不在 4..17
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw, "1.0 rpm 抛 std::invalid_argument");

    threw = false;
    try {
      (void)encode_relative_move(5, 10.0, 8.0, 0x03);   // M1+M2 无单帧
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw, "掩码 0x03（M1+M2）抛 std::invalid_argument");

    threw = false;
    try {
      (void)encode_relative_move(5, 10.0, 8.0, 0x00);
    } catch (const std::invalid_argument&) {
      threw = true;
    }
    check(threw, "掩码 0x00 抛 std::invalid_argument");
  }

  section("decode_frame：ID 过滤");
  {
    const uint8_t raw[8] = {1, 1, static_cast<uint8_t>(State::Idle), 0, 0, 0, 0, 0};
    check(decode_frame(raw, 8, 11, 11).kind == Feedback::Kind::Unknown,
          "base+0 是命令帧方向，不该被当成反馈");
    check(decode_frame(raw, 8, 20, 11).kind == Feedback::Kind::Unknown,
          "ID 20 不在 11..16 范围内 → Unknown");
    check(decode_frame(raw, 7, 12, 11).kind == Feedback::Kind::Unknown,
          "dlc=7 → Unknown");
  }

  section("decode_frame：位置帧三路角度");
  {
    // base+1 = 12；角度单位 0.01°
    uint8_t raw[8] = {1, static_cast<uint8_t>(State::Hold), 0, 0, 0, 0, 0, 0};
    const int16_t a0 = 1500, a1 = -2000, a2 = 3000;
    std::memcpy(&raw[2], &a0, 2);
    std::memcpy(&raw[4], &a1, 2);
    std::memcpy(&raw[6], &a2, 2);
    const Feedback fb = decode_frame(raw, 8, 12, 11);
    check(fb.kind == Feedback::Kind::Position, "kind = Position");
    check(fb.position.state == State::Hold, "state = Hold");
    check_eq(std::lround(fb.position.angles_deg[0] * 100.0), 1500, "M1 = 15.00°");
    check_eq(std::lround(fb.position.angles_deg[1] * 100.0), -2000, "M2 = -20.00°");
    check_eq(std::lround(fb.position.angles_deg[2] * 100.0), 3000, "M3 = 30.00°");
  }

  section("decode_frame：状态帧 result / target_reached 在 [7] 最高位");
  {
    uint8_t raw[8] = {1,
                      /*seq=*/7,
                      static_cast<uint8_t>(State::Hold),
                      /*fault=*/0,
                      /*sync_lo=*/0,
                      /*sync_hi=*/0,
                      /*age=*/2,
                      /*result|0x80=*/static_cast<uint8_t>(static_cast<uint8_t>(Result::Ok) | 0x80)};
    const Feedback fb = decode_frame(raw, 8, 13, 11);
    check(fb.kind == Feedback::Kind::Status, "kind = Status");
    check_eq(fb.status.sequence, 7, "seq = 7");
    check(fb.status.state == State::Hold, "state = Hold");
    check(fb.status.result == Result::Ok, "result = Ok（剥掉 0x80）");
    check(fb.status.target_reached, "target_reached = true");
    check_eq(fb.status.command_age_ms, 20, "命令龄 2 → 20ms");
  }

  section("decode_frame：诊断帧霍尔码与占空比");
  {
    uint8_t raw[8] = {1, 5, 4, 6, 25, 100, 250, 9};   // 占空比单位 ÷4
    const Feedback fb = decode_frame(raw, 8, 14, 11);
    check(fb.kind == Feedback::Kind::Diagnostic, "kind = Diagnostic");
    check_eq(fb.diagnostic.hall_codes[0], 5, "M1 霍尔 = 5");
    check_eq(fb.diagnostic.hall_codes[1], 4, "M2 霍尔 = 4");
    check_eq(fb.diagnostic.hall_codes[2], 6, "M3 霍尔 = 6");
    check_eq(fb.diagnostic.duty_permille[0], 100, "M1 占空比 = 25*4 = 100‰");
    check_eq(fb.diagnostic.duty_permille[1], 400, "M2 占空比 = 100*4 = 400‰");
    check_eq(fb.diagnostic.counter, 9, "counter = 9");
  }

  section("decode_frame：参数帧");
  {
    uint8_t raw[8] = {1, /*seq=*/9, /*id=*/6, /*ch=*/2, 0, 0, static_cast<uint8_t>(Result::Ok), 0};
    const int16_t v = 1000;
    std::memcpy(&raw[4], &v, 2);
    const Feedback fb = decode_frame(raw, 8, 15, 11);
    check(fb.kind == Feedback::Kind::Parameter, "kind = Parameter");
    check_eq(fb.parameter.sequence, 9, "seq = 9");
    check_eq(fb.parameter.param_id, 6, "param_id = 6 (maximum)");
    check_eq(fb.parameter.value, 1000, "value = 1000");
  }

  section("sfmt / to_hex / 名称映射");
  {
    check(sfmt("%d-%s", 42, "x") == "42-x", "sfmt 正常拼接");
    const uint8_t d[3] = {0xAB, 0x01, 0xFF};
    check(to_hex(d, 3) == "AB 01 FF", "to_hex 大写、空格分隔");
    check(std::string(state_name(State::Fault)) == "FAULT", "state_name(Fault)");
    check(std::string(result_name(Result::Range)) == "RANGE", "result_name(Range)");
    check(fault_text(0) == "无故障", "fault_text(0) = \"无故障\"");
    check(!fault_text(kFaultMotor2).empty(), "fault_text(M2) 非空");
    check(fault_text(kFaultSync | kFaultCommTimeout).find('+') != std::string::npos,
          "多故障位用 + 连接");
  }

  std::printf("\n%s：%d 项通过，%d 项失败\n", g_fail == 0 ? "✅ 编解码自测全绿" : "❌ 有失败",
              g_pass, g_fail);
  return g_fail == 0 ? 0 : 1;
}

}  // namespace claw_selftest_codec
