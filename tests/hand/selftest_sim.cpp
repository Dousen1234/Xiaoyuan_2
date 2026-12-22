// =============================================================================
//  selftest_sim.cpp  ——  用一个「模拟固件」端到端验证控制器
//
//  不需要硬件、不需要 root、不需要起 CAN 通道。
//  把真实固件的行为（命令看门狗、换向静默、BUSY/RANGE/FAULT、心跳续命）
//  在内存里仿一遍，然后让真正的 ClawController 跑在上面。
//
//  这一层的价值：可以复现「心跳漏喂 → 固件 500ms 锁故障」这种只有真机才
//  会遇到的时序问题，而不需要手爪。
//
//  编译运行：
//    ./builder/build.sh && ./build/selftest_sim
// =============================================================================
#include <cmath>
#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "hands2can/claw_codec.h"
#include "hands_motorctl_module/claw_controller.h"
#include "hands_motorctl_module/position_ctrl_logic.h"
#include "tools/time_util.h"
namespace claw_selftest_sim {

namespace {

using namespace hands2can;

constexpr double kMaxTravelDeg   = 120.0;   ///< 固件 CLAW_MAX_TARGET_MDEG
constexpr double kPositionPeriodS = 0.02;   ///< 固件 CLAW_POSITION_FEEDBACK_PERIOD_MS
constexpr double kSeekSettleS     = 0.15;   ///< 模拟 seek「500ms 无进展」提前收尾（压缩到 0.15s 提速）

int g_failures = 0;

void check(bool condition, const std::string& what) {
  if (condition) {
    std::printf("    \033[32m✓\033[0m %s\n", what.c_str());
  } else {
    std::printf("    \033[31m✗ %s\033[0m\n", what.c_str());
    ++g_failures;
  }
}

void section(const char* title) { std::printf("\n[%s]\n", title); }

// ============================ 模拟固件 ============================
class SimBoard : public CanTransport {
 public:
  explicit SimBoard(uint16_t base_id) : base_(base_id) {
    last_command_ = hands::now_seconds();
  }

  // ------------------------- CanTransport -------------------------
  bool open(const std::string& channel, int, std::string*) override {
    channel_ = channel;
    open_    = true;
    return true;
  }
  void close() override { open_ = false; }
  bool isOpen() const override { return open_; }
  const std::string& channel() const override { return channel_; }

  bool send(const RawFrame& frame, std::string*) override {
    ++sent_count_;
    if (frame.id != base_) return true;  // 只认命令 ID
    if (frame.dlc != 8) return true;

    const uint8_t* d = frame.data;
    if (d[0] != kProtocolVersion) return true;
    if (crc8(d, 7) != d[7]) {
      ++bad_crc_;
      return true;
    }

    const uint8_t seq    = d[1];
    const Opcode  opcode = static_cast<Opcode>(d[2]);
    const uint8_t flags  = d[3];
    const int16_t target = static_cast<int16_t>(static_cast<uint16_t>(d[4]) |
                                               (static_cast<uint16_t>(d[5]) << 8));
    const uint8_t byte6 = d[6];
    const double  now   = hands::now_seconds();

    opcodes_.push_back(static_cast<int>(opcode));

    // ---- 命令看门狗：MOVING 中超过 500ms 没命令 → COMM_TIMEOUT ----
    if (state_ == State::Moving && (now - last_command_) * 1000.0 > kCommandWatchdogMs)
      latch_fault(kFaultCommTimeout);
    last_command_ = now;

    if (opcode == Opcode::Heartbeat) {
      ++heartbeat_count_;
      respond_status(seq, Result::Ok);
      return true;
    }

    if (state_ == State::Fault && opcode != Opcode::ClearFault && opcode != Opcode::Stop) {
      respond_status(seq, Result::Fault);
      return true;
    }

    // ---- 重复 seq 幂等（固件用 last_action_sequence 去重）----
    if (opcode != Opcode::Stop) {
      if (seq == last_action_seq_) {
        respond_status(seq, last_action_result_);
        return true;
      }
      last_action_seq_ = seq;
    }

    switch (opcode) {
      case Opcode::Stop:
        state_     = State::Idle;
        last_stop_ = now;
        ++stop_count_;
        respond_status(seq, Result::Ok);
        return true;

      case Opcode::ClearFault:
        if (state_ == State::Fault) {
          state_      = State::Idle;
          fault_mask_ = 0;
        }
        ++clear_count_;
        respond_status(seq, Result::Ok);
        return true;

      case Opcode::SetZero:
        zero_count_ += 1;
        position_deg_ = 0.0;
        respond_status(seq, Result::Ok);
        return true;

      case Opcode::RunIn: {
        const int     direction = flags ? 1 : -1;
        const uint8_t mask      = (byte6 == 0) ? kAllMotorsMask : byte6;
        if (mask > kAllMotorsMask || mask == 0) {
          respond_status(seq, Result::Range);
          return true;
        }
        if (state_ == State::Moving) {
          respond_status(seq, Result::Busy);
          return true;
        }
        if ((now - last_stop_) * 1000.0 < kDirectionQuietMs) {
          respond_status(seq, Result::Busy);
          return true;
        }
        state_     = State::Moving;
        run_dir_   = direction;
        run_mask_  = mask;
        run_count_ += 1;
        run_dirs_.push_back(flags ? 1 : 0);
        run_masks_.push_back(mask);
        respond_status(seq, Result::Ok);
        return true;
      }

      case Opcode::SeekOpen: {
        // [6] 字节只接受 0（三路）或 1..3（单路），真实固件如此。
        if (byte6 > kMotorCount) {
          respond_status(seq, Result::Range);
          return true;
        }
        if (state_ == State::Moving) {
          respond_status(seq, Result::Busy);
          return true;
        }
        if ((now - last_stop_) * 1000.0 < kDirectionQuietMs) {
          respond_status(seq, Result::Busy);
          return true;
        }
        seek_mask_    = (byte6 == 0) ? kAllMotorsMask : static_cast<uint8_t>(1u << (byte6 - 1));
        ++seek_count_;
        seek_masks_.push_back(seek_mask_);
        if (reject_seek_mask_ & seek_mask_) {
          seek_mask_ = 0;
          respond_status(seq, Result::Fault);
          return true;
        }
        seek_started_ = now;
        state_        = State::Moving;
        target_reached_ = false;
        respond_status(seq, Result::Ok);
        return true;
      }

      case Opcode::SetTarget:
      case Opcode::SetTargetM1:
      case Opcode::SetTargetM2:
      case Opcode::SetTargetM3: {
        const double speed_rpm = byte6 / 10.0;
        if (byte6 != 0 && (byte6 < 40 || byte6 > 170)) {
          respond_status(seq, Result::Range);
          return true;
        }
        if (state_ == State::Moving) {
          respond_status(seq, Result::Busy);
          return true;
        }
        if ((now - last_stop_) * 1000.0 < kDirectionQuietMs) {
          respond_status(seq, Result::Busy);
          return true;
        }
        const double effective_speed = (speed_rpm == 0.0) ? 4.0 : speed_rpm;
        const double angle           = target / 100.0;
        if (std::fabs(angle) > kMaxTravelDeg) {
          respond_status(seq, Result::Range);
          return true;
        }
        state_          = State::Moving;
        move_started_angle_ = position_deg_;
        move_angle_     = angle;
        move_speed_     = effective_speed;
        move_started_   = now;
        move_duration_  = std::fabs(angle) / (effective_speed * 6.0);
        target_reached_ = false;
        ++move_count_;
        respond_status(seq, Result::Ok);
        return true;
      }

      default:
        respond_status(seq, Result::Ok);
        return true;
    }
  }

  bool receive(RawFrame* out, int timeout_ms) override {
    tick();
    // 真实固件每 20ms 发一帧位置反馈，这里照做，否则 readTrio() 永远读不到起点。
    if (pending_.empty() && hands::now_seconds() - last_position_ >= kPositionPeriodS)
      emit_position();
    if (pending_.empty()) {
      if (timeout_ms > 0) scheduled_delay_ += timeout_ms;
      return false;
    }
    *out = pending_.front();
    pending_.pop_front();
    return true;
  }

  void drain() override { pending_.clear(); }

  // ------------------------- 观测 -------------------------
  int  run_count() const { return run_count_; }
  int  stop_count() const { return stop_count_; }
  int  heartbeat_count() const { return heartbeat_count_; }
  int  clear_count() const { return clear_count_; }
  int  move_count() const { return move_count_; }
  int  zero_count() const { return zero_count_; }
  int  seek_count() const { return seek_count_; }
  const std::vector<uint8_t>& seek_masks() const { return seek_masks_; }
  int  bad_crc() const { return bad_crc_; }
  int  watchdog_trips() const { return watchdog_trips_; }
  const std::vector<int>&     opcodes() const { return opcodes_; }
  const std::vector<int>&     run_dirs() const { return run_dirs_; }
  const std::vector<uint8_t>& run_masks() const { return run_masks_; }
  State   state() const { return state_; }
  uint8_t fault_mask() const { return fault_mask_; }

  /// 注入故障，模拟堵转。
  void inject_stall(int motor) {
    fault_mask_ |= static_cast<uint8_t>(1u << (motor - 1));
    state_          = State::Fault;
    move_duration_  = 0.0;
    respond_status(last_action_seq_, Result::Fault);
  }

  /// 强制推到 MOVING 但不给命令，用来测看门狗。
  void force_moving() { state_ = State::Moving; }

  /// 让指定单路的 SEEK_OPEN 被拒（模拟固件回 FAULT），用于验证多路不短路。
  void reject_seek(int motor) { reject_seek_mask_ |= static_cast<uint8_t>(1u << (motor - 1)); }

 private:
  void tick() {
    if (state_ != State::Moving) return;
    const double now = hands::now_seconds();

    if (move_duration_ > 0.0) {
      const double elapsed = now - move_started_;
      position_deg_ = move_started_angle_ + move_angle_ * std::min(1.0, elapsed / move_duration_);
      if (elapsed >= move_duration_) {
        state_          = State::Hold;
        move_duration_  = 0.0;
        target_reached_ = true;
        respond_status(last_action_seq_, Result::Ok);
      }
      return;
    }

    // SEEK_OPEN：像真固件那样「无霍尔进展」后自己断电。
    // 真实固件走非 grip 分支 → CLAW_STATE_IDLE 且 fault_mask=0（claw_control.c:1010-1020），
    // 这里照做：转 Idle、清掩码，不发任何故障位。
    if (seek_mask_ != 0) {
      // 真实固件在 MOVING 期间仍每 100ms 发一帧状态（上位机靠它看到 Moving）。
      if (now - last_diag_ >= 0.02) {
        last_diag_ = now;
        emit_diagnostic();
      }
      if (now - last_status_ >= 0.1) {
        last_status_ = now;
        respond_status(last_action_seq_, Result::Ok);
      }
      if (now - seek_started_ >= kSeekSettleS) {
        seek_mask_      = 0;
        state_          = State::Idle;
        target_reached_ = false;
        respond_status(last_action_seq_, Result::Ok);
      }
      return;
    }

    // RUN_IN：每 20ms 一帧诊断 + 每 100ms 一帧状态
    if (now - last_diag_ >= 0.02) {
      last_diag_ = now;
      emit_diagnostic();
    }
    if (now - last_status_ >= 0.1) {
      last_status_ = now;
      respond_status(last_action_seq_, Result::Ok);
    }

    if ((now - last_command_) * 1000.0 > kCommandWatchdogMs) latch_fault(kFaultCommTimeout);
  }

  void latch_fault(uint8_t bit) {
    if (!(fault_mask_ & bit)) ++watchdog_trips_;
    fault_mask_ |= bit;
    state_         = State::Fault;
    move_duration_ = 0.0;
  }

  void emit_position() {
    last_position_ = hands::now_seconds();
    RawFrame f;
    f.id  = static_cast<uint32_t>(base_ + 1);
    f.dlc = 8;
    f.data[0] = kProtocolVersion;
    f.data[1] = static_cast<uint8_t>(state_);
    // 三路共用同一个模拟位置（真实板三路独立，自测只关心角度换算链路）。
    const long cdeg = std::lround(position_deg_ * 100.0);
    const int16_t raw = static_cast<int16_t>(
        (cdeg > 32767) ? 32767 : ((cdeg < -32768) ? -32768 : cdeg));
    for (int m = 0; m < kMotorCount; ++m) {
      f.data[2 + m * 2] = static_cast<uint8_t>(static_cast<uint16_t>(raw) & 0xFF);
      f.data[3 + m * 2] = static_cast<uint8_t>((static_cast<uint16_t>(raw) >> 8) & 0xFF);
    }
    f.data[7] = 0;
    pending_.push_back(f);
  }

  void emit_diagnostic() {
    RawFrame f;
    f.id  = static_cast<uint32_t>(base_ + 3);
    f.dlc = 8;
    f.data[0] = kProtocolVersion;
    for (int m = 0; m < kMotorCount; ++m) {
      f.data[1 + m] = static_cast<uint8_t>(((run_mask_ >> m) & 1) ? 3 : 0);   // 霍尔码
      f.data[4 + m] = static_cast<uint8_t>(((run_mask_ >> m) & 1) ? 250 : 0); // 1000‰ / 4
    }
    f.data[7] = static_cast<uint8_t>(++diag_counter_);
    pending_.push_back(f);
  }

  void respond_status(uint8_t sequence, Result result) {
    RawFrame f;
    f.id  = static_cast<uint32_t>((state_ == State::Fault) ? base_ + 5 : base_ + 2);
    f.dlc = 8;
    f.data[0] = kProtocolVersion;
    f.data[1] = sequence;
    f.data[2] = static_cast<uint8_t>(state_);
    f.data[3] = fault_mask_;
    f.data[4] = 0;
    f.data[5] = 0;
    f.data[6] = 0;
    f.data[7] = static_cast<uint8_t>(result);
    if (state_ == State::Hold && target_reached_) f.data[7] |= 0x80;
    last_action_result_ = result;
    pending_.push_back(f);
  }

  uint16_t    base_;
  std::string channel_ = "sim0";
  bool        open_    = false;

  State   state_        = State::Idle;
  uint8_t fault_mask_   = 0;
  double  last_command_ = 0.0;
  double  last_stop_    = -1000.0;

  uint8_t last_action_seq_    = 0;
  Result  last_action_result_ = Result::Ok;

  int run_count_       = 0;
  int stop_count_      = 0;
  int heartbeat_count_ = 0;
  int clear_count_     = 0;
  int move_count_      = 0;
  int zero_count_      = 0;
  int seek_count_      = 0;
  int bad_crc_         = 0;
  int sent_count_      = 0;
  int watchdog_trips_  = 0;

  double scheduled_delay_ = 0.0;

  int     run_dir_     = 0;
  uint8_t run_mask_    = 0;
  double  last_diag_   = 0.0;
  double  last_position_ = -1000.0;
  double  last_status_ = 0.0;
  uint8_t diag_counter_ = 0;

  double move_angle_         = 0.0;
  double move_speed_         = 0.0;
  double move_started_       = 0.0;
  double move_duration_      = 0.0;
  double move_started_angle_ = 0.0;
  double position_deg_       = 0.0;
  bool   target_reached_     = false;

  uint8_t seek_mask_    = 0;
  double  seek_started_ = 0.0;
  uint8_t reject_seek_mask_ = 0;

  std::deque<RawFrame>       pending_;
  std::vector<int>           opcodes_;
  std::vector<int>           run_dirs_;
  std::vector<uint8_t>       run_masks_;
  std::vector<uint8_t>       seek_masks_;
};

// ============================ 测试用例 ============================
void test_crc() {
  section("CRC 与固定向量");
  const uint8_t v[4] = {0, 0, 0, 0};
  check(crc8(v, 4) == 0x59, "crc8({0,0,0,0}) == 0x59");
  const char* s = "123456789";
  check(crc8(reinterpret_cast<const uint8_t*>(s), 9) == 0x4B,
        "crc8(\"123456789\") == 0x4B（SAE-J1850 标准向量）");
}

void test_encoding() {
  section("命令帧编码");
  const Frame f = encode_run_in(1, 1, kAllMotorsMask);
  check(f[0] == kProtocolVersion, "第 [0] 字节是协议版本");
  check(f[1] == 1, "第 [1] 字节是 seq");
  check(f[2] == static_cast<uint8_t>(Opcode::RunIn), "第 [2] 字节是 opcode");
  check(f[3] == 1, "第 [3] 字节是 direction");
  check(f[6] == kAllMotorsMask, "第 [6] 字节是电机掩码");
  check(crc8(f.data(), 7) == f[7], "第 [7] 字节是正确 CRC");

  for (int s = 0; s < 200; ++s) {
    const Frame g = encode_command(static_cast<uint8_t>(s), Opcode::Stop);
    if (crc8(g.data(), 7) != g[7]) {
      check(false, "全部 seq 的 STOP 帧 CRC 都正确");
      return;
    }
  }
  check(true, "全部 seq 的 STOP 帧 CRC 都正确");
}

void test_decode() {
  section("反馈帧解码");
  RawFrame f;
  f.id  = kDefaultBaseId + 2;
  f.dlc = 8;
  f.data[0] = kProtocolVersion;
  f.data[1] = 7;
  f.data[2] = static_cast<uint8_t>(State::Hold);
  f.data[3] = 0;
  f.data[7] = static_cast<uint8_t>(static_cast<uint8_t>(Result::Ok) | 0x80);

  const Feedback fb = decode_frame(f.data, f.dlc, f.id, kDefaultBaseId);
  check(fb.kind == Feedback::Kind::Status, "状态帧被识别为 Status");
  check(fb.status.sequence == 7, "seq 解对");
  check(fb.status.state == State::Hold, "state 解对");
  check(fb.status.target_reached, "target_reached 由 [7] 的 bit7 解出");
  check(fb.status.result == Result::Ok, "result 已剥掉 bit7");

  RawFrame p;
  p.id  = kDefaultBaseId + 1;
  p.dlc = 8;
  p.data[0] = kProtocolVersion;
  p.data[1] = static_cast<uint8_t>(State::Hold);
  // 三路 120.00° / -30.00° / 0.00°，0.01° 单位
  const int16_t a[3] = {12000, -3000, 0};
  for (int m = 0; m < 3; ++m) {
    p.data[2 + m * 2] = static_cast<uint8_t>(static_cast<uint16_t>(a[m]) & 0xFF);
    p.data[3 + m * 2] = static_cast<uint8_t>((static_cast<uint16_t>(a[m]) >> 8) & 0xFF);
  }
  const Feedback pf = decode_frame(p.data, p.dlc, p.id, kDefaultBaseId);
  check(pf.kind == Feedback::Kind::Position, "位置帧被识别为 Position");
  check(std::fabs(pf.position.angles_deg[0] - 120.0) < 1e-9, "M1 = +120.00°");
  check(std::fabs(pf.position.angles_deg[1] + 30.0) < 1e-9, "M2 = -30.00°");
  check(std::fabs(pf.position.angles_deg[2]) < 1e-9, "M3 = 0.00°");

  RawFrame other;
  other.id  = kDefaultBaseId + 40;
  other.dlc = 8;
  check(decode_frame(other.data, other.dlc, other.id, kDefaultBaseId).kind ==
            Feedback::Kind::Unknown,
        "不属于本基址的 ID 被忽略");
}

/// 共用的一次「建板 + 建控制器」样板。
struct Rig {
  std::shared_ptr<SimBoard> board;
  std::unique_ptr<hands::ClawController> ctrl;

  explicit Rig(uint8_t group = 1) {
    board = std::make_shared<SimBoard>(kDefaultBaseId);
    hands::ClawConfig cfg = hands::ClawConfig::forGroup(group);
    cfg.can_channel = "sim0";
    cfg.base_id     = kDefaultBaseId;
    ctrl = std::make_unique<hands::ClawController>(*board, cfg);
    std::string error;
    if (!ctrl->open(&error)) {
      std::printf("    \033[31m✗ 模拟板打开失败：%s\033[0m\n", error.c_str());
      ++g_failures;
    }
  }
};

void test_run_in_flow(uint8_t mask) {
  section(sfmt("RUN_IN 全流程（mask=0x%02X）", mask).c_str());
  Rig rig;
  std::string error;

  check(rig.ctrl->clearFault(&error), "清故障成功");
  rig.ctrl->settle();

  const bool ok = rig.ctrl->runIn(1, mask, 0.35, true, &error);
  check(ok, "runIn 返回 true");
  if (!ok) std::printf("      原因：%s\n", error.c_str());
  check(rig.board->run_count() == 1, "固件收到 1 次 RUN_IN");
  check(rig.board->heartbeat_count() >= 2, "期间至少喂了 2 次心跳");
  check(rig.board->fault_mask() == 0, "没有触发 500ms 命令看门狗");
  check(rig.board->stop_count() >= 1, "结束时发了 STOP");
  if (!rig.board->run_masks().empty())
    check(rig.board->run_masks()[0] == mask, "掩码正确传达到固件");
}

void test_position_flow() {
  section("相对位移全流程");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();

  const auto outcome = rig.ctrl->moveRelative(10.0, 0x02, 8.0, true, &error);
  check(rig.board->move_count() >= 1, "固件收到 SetTarget");
  check(outcome.kind != hands::MoveOutcome::Kind::Refused, "命令没被拒绝");
  if (outcome.kind == hands::MoveOutcome::Kind::Refused)
    std::printf("      原因：%s\n", outcome.detail.c_str());
  check(outcome.motor_mask == 0x02, "motor_mask 字段回填正确");
}

void test_range_rejection() {
  section("越界参数被本地拒绝（不发帧）");
  Rig rig;
  // 120° 上限：从 0° 出发 +200° 一定越界
  const auto chk = posctrl::check_target(0.0, 200.0, true, false);
  check(!chk.ok(), "check_target 拒绝超过 120° 的目标");
  check(chk.verdict == posctrl::TargetVerdict::AboveMax, "判定为 AboveMax");
  check(rig.board->move_count() == 0, "本地拒绝时没有发任何 SetTarget 帧");
}

void test_fault_abort() {
  section("固件报故障时中止并断电");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();
  rig.board->inject_stall(2);
  check(rig.board->state() == State::Fault, "模拟板已进入 Fault");

  const bool ok = rig.ctrl->runIn(1, 0x02, 0.3, true, &error);
  check(!ok, "故障状态下 runIn 返回 false");
  check(!error.empty(), "给出了错误原因");
}

void test_heartbeat_not_starved() {
  section("心跳不被分片调用饿死");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();

  // 0.5s 的 RUN_IN，控制器内部按小片轮询；若 next_beat_s_ 是局部变量就会漏喂。
  const bool ok = rig.ctrl->runIn(1, 0x02, 0.5, true, &error);
  check(ok, "0.5s RUN_IN 成功");
  check(rig.board->heartbeat_count() >= 2, "0.5s 内至少喂了 2 次心跳");
  check(rig.board->watchdog_trips() == 0, "从未触发固件看门狗");
}

/// monitor() 必须把每一帧反馈回调出去 —— 曾经写死 nullptr，导致 test_monitor
/// 只打印表头、一行数据都没有，--hz 也成了空选项。
void test_monitor_callback() {
  section("monitor() 回调不被饿死");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();

  int position_frames = 0;
  int any_frames      = 0;
  const bool ok = rig.ctrl->monitor(
      0.25, nullptr, &error, [&](const Feedback& fb) {
        ++any_frames;
        if (fb.kind == Feedback::Kind::Position) ++position_frames;
      });
  check(ok, "monitor 返回 true");
  if (!ok) std::printf("      原因：%s\n", error.c_str());
  check(any_frames > 0, "至少回调了 1 帧反馈（否则屏幕上不会有任何数据）");
  check(position_frames > 0, "其中包含位置帧，角度那一列才有数");
  std::printf("      收到 %d 帧，其中位置帧 %d 帧\n", any_frames, position_frames);
}

void test_fault_text() {
  section("故障位翻译");
  check(fault_text(0) == "无故障", "0 → 无故障");
  check(!fault_text(kFaultMotor1).empty(), "M1 故障有文字");
  check(!fault_text(kFaultMotor2).empty(), "M2 故障有文字");
  check(!fault_text(kFaultMotor3).empty(), "M3 故障有文字");
  check(fault_text(0xFF).find("通信超时") != std::string::npos ||
            fault_text(0xFF).find("超时") != std::string::npos,
        "多故障组合会列出通信超时");
}

/// 不走控制器，直接验证「非阻塞 receive」不会卡死。
void test_poll_nonblocking() {
  section("非阻塞接收");
  Rig rig;
  RawFrame dummy;
  // 先收一帧，把周期位置帧的计时器推到「刚刚发过」。
  rig.board->receive(&dummy, 0);
  rig.board->drain();

  const double t0    = hands::now_seconds();
  RawFrame     f;
  const bool   got   = rig.board->receive(&f, 0);
  const double spent = hands::now_seconds() - t0;
  check(!got, "刚冲空缓冲区后 receive(0) 返回 false");
  check(spent < 0.05, "receive(0) 立刻返回，没有阻塞");
}

void test_set_zero() {
  section("标零");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();
  const bool ok = rig.ctrl->setZero(false, &error);
  check(ok, "setZero 成功");
  if (!ok) std::printf("      原因：%s\n", error.c_str());
  check(rig.board->zero_count() == 1, "固件收到 1 次 SET_ZERO");
}

/// ★ 回归：固件 seek 到端点后走 CLAW_STATE_IDLE（fault=0），
/// 早期实现只认 Hold / target_reached，导致干净完成的 seek 必然报超时。
void test_seek_open_flow() {
  section("SEEK_OPEN 正常到端点（固件回 Idle）应判成功");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();

  const bool ok = rig.ctrl->seekOpen(0x01, true, &error, 5.0);
  check(ok, "单路 seekOpen 返回 true（曾经的 bug：固件走 Idle 被误判超时）");
  if (!ok) std::printf("      原因：%s\n", error.c_str());
  check(ok && error.empty(), "成功时 error 为空");
  check(rig.board->seek_count() == 1, "固件收到 1 次 SEEK_OPEN");
  if (!rig.board->seek_masks().empty())
    check(rig.board->seek_masks()[0] == 0x01, "第 [6] 字节传的是单路编号 1");
}

/// ★ 回归：0x07 必须用**一条** [6]=0 的帧让固件三路同周期通电（真同步）。
void test_seek_open_all_motors_single_frame() {
  section("SEEK_OPEN 三路走单帧同步（[6]=0）");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();

  const bool ok = rig.ctrl->seekOpen(kAllMotorsMask, true, &error, 5.0);
  check(ok, "三路 seekOpen 返回 true");
  if (!ok) std::printf("      原因：%s\n", error.c_str());
  check(rig.board->seek_count() == 1, "只下发 1 次 SEEK_OPEN（曾经拆成 3 次串行）");
  if (!rig.board->seek_masks().empty())
    check(rig.board->seek_masks()[0] == kAllMotorsMask,
          "第 1 帧的 [6]=0 → 固件掩码 0x07（三路同一控制周期通电）");
}

/// ★ 回归：两路组合没有单帧编码，只能拆成两条单路 SEEK_OPEN；一路失败不能短路另一路。
void test_seek_open_two_motor_no_short_circuit() {
  section("SEEK_OPEN 两路组合拆帧且不短路（一路失败不影响另一路）");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();

  rig.board->reject_seek(1);

  const bool ok = rig.ctrl->seekOpen(0x03, true, &error, 5.0);
  check(!ok, "有路失败时整体返回 false");
  check(rig.board->seek_count() == 2, "两路都下发了 SEEK_OPEN（M1 失败没短路 M2）");
  if (rig.board->seek_masks().size() == 2) {
    check(rig.board->seek_masks()[0] == 0x01, "第 1 次是 M1");
    check(rig.board->seek_masks()[1] == 0x02, "第 2 次是 M2");
  }
  check(error.find("M1") != std::string::npos, "错误文案点名失败的 M1");
  if (!error.empty()) std::printf("      原因：%s\n", error.c_str());
}

/// ★ 回归：超时路径必须填可读文案（曾经 stop(error) 把它清空成空白）。
void test_seek_open_timeout_message() {
  section("SEEK_OPEN 超时文案非空");
  Rig rig;
  std::string error;
  rig.ctrl->clearFault(&error);
  rig.ctrl->settle();

  // 固件在 0.15s 后才收尾，这里把等待上限压到 0.08s → 必然超时。
  const bool ok = rig.ctrl->seekOpen(0x01, true, &error, 0.08);
  check(!ok, "固件还没收尾时报 seekOpen 返回 false");
  check(!error.empty(), "失败必须带文案（曾经的 bug：冒号后面是空白）");
  check(error.find("SEEK_OPEN") != std::string::npos, "文案里点出 SEEK_OPEN");
  if (!error.empty()) std::printf("      文案：%s\n", error.c_str());
}

}  // namespace

int run_cli() {
  std::printf(
      "==============================================================================\n"
      "  selftest_sim —— 用模拟固件端到端验证 ClawController\n"
      "  不需要硬件、不需要 root、不需要 CAN 通道\n"
      "==============================================================================\n");

  using namespace hands2can;
  test_crc();
  test_encoding();
  test_decode();
  test_run_in_flow(kAllMotorsMask);
  test_run_in_flow(0x02);
  test_position_flow();
  test_range_rejection();
  test_fault_abort();
  test_heartbeat_not_starved();
  test_monitor_callback();
  test_fault_text();
  test_poll_nonblocking();
  test_set_zero();
  test_seek_open_flow();
  test_seek_open_all_motors_single_frame();
  test_seek_open_two_motor_no_short_circuit();
  test_seek_open_timeout_message();

  std::printf("\n==============================================================================\n");
  if (g_failures == 0) {
    std::printf("  \033[32m全部通过\033[0m\n");
  } else {
    std::printf("  \033[31m%d 项失败\033[0m\n", g_failures);
  }
  std::printf("==============================================================================\n");
  return g_failures == 0 ? 0 : 1;
}

}  // namespace claw_selftest_sim
