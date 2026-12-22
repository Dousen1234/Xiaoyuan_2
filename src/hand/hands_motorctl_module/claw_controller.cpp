// =============================================================================
//  claw_controller.cpp  ——  手爪电机控制主类的实现
//
//  ★ 从 test_positionctrl.cpp / claw_can.cpp 搬过来的行为，逐条保留：
//    1. 发位移动命令前**有界**冲空接收缓冲区（上限 64 帧）
//    2. 必须先观察到 MOVING，之后才承认 HOLD / target_reached（seen_moving 闸门）
//    3. 诊断帧处理顺序：先 feed_duty 再 feed_hall
//    4. !any_watching() 出口：本该动的电机都被断电了就算结束
//    5. 上位机 500ms 堵转看门狗抢在固件 800ms 前面断电
//    6. 心跳由实例级时钟 next_beat_s_ 驱动，不因分片 pump 而重置
//    7. SocketCan 的 MSG_DONTWAIT 坑（见 socket_can.cpp）
// =============================================================================
#include "claw_controller.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../Data_logger/claw_logger.h"
#include "../hands2can/claw_codec.h"
#include "../tools/time_util.h"
#include "position_ctrl_logic.h"

namespace hands {
namespace {

using hands2can::Feedback;
using hands2can::Opcode;
using hands2can::Result;
using hands2can::State;

namespace pc = posctrl;

/// 把角度三路换算成 posctrl 需要的格式。
void to_array(const TrioAngles& t, double out[3]) {
  for (int i = 0; i < 3; ++i) out[i] = t.deg[i];
}

/// 临时屏蔽 abort 标志的 RAII 守卫。
/// stop()/settle() 这类「保命命令」必须能执行完，不能被自己的 abort 打断；
/// 离开作用域时若进来之前标志是置位的，就把它恢复回去，让外层阻塞循环
/// 仍然能在下一拍退出。
class AbortShield {
 public:
  explicit AbortShield(ClawController& c) : c_(c), saved_(c.clearAbort()) {}
  ~AbortShield() {
    if (saved_) c_.requestAbort();
  }
  AbortShield(const AbortShield&)            = delete;
  AbortShield& operator=(const AbortShield&) = delete;

 private:
  ClawController& c_;
  bool            saved_;
};

/// 被 requestAbort() 打断后的统一收尾：立即断电并等换向静默期，
/// 把执行机构留在静止状态，好让新指令能马上被固件接受（否则会回 BUSY）。
void stopAfterAbort(ClawController& c) {
  std::string ignored;
  c.stop(&ignored);
  c.settle();
}

}  // namespace

// ============================== 构造 / 析构 ==============================
ClawController::ClawController(hands2can::CanTransport& transport, const ClawConfig& config)
    : transport_(&transport), owns_can_(false), config_(config) {}

ClawController::ClawController(const ClawConfig& config)
    : owned_transport_(std::make_unique<hands2can::SocketCan>()),
      transport_(owned_transport_.get()),
      owns_can_(true),
      config_(config) {}

ClawController::~ClawController() {
  // 只有「自持且已打开」才在析构时收尾，避免在借用模式下越权关掉别人的总线。
  if (owns_can_ && can_open_) {
    std::string ignored;
    stop(&ignored);
  }
  close();
}

// ============================== 生命周期 ==============================
bool ClawController::open(std::string* error) {
  if (can_open_) return true;
  if (transport_ == nullptr) {
    if (error) *error = "传输层为空";
    return false;
  }

  if (owns_can_) {
    if (!owned_transport_->open(config_.can_channel, config_.can_bitrate, error)) return false;
  }

  can_open_    = true;
  next_beat_s_ = 0.0;
  // 冲掉打开前积压的陈旧帧，否则第一次 poll 可能读到上一条命令的残留状态。
  transport_->drain();
  return true;
}

void ClawController::close() {
  if (!can_open_) return;
  if (owns_can_ && owned_transport_) owned_transport_->close();
  can_open_ = false;
}

bool ClawController::ensureOpen(std::string* error) const {
  if (!can_open_) {
    if (error) *error = "CAN 通道未打开，请先调用 open()";
    return false;
  }
  return true;
}

void ClawController::checkInterrupt(std::string* error) const {
  // requestAbort() 是一次性标志，这里 exchange 消费掉。
  // 放在 Ctrl+C 之前判断：换向指令比用户中断更早、更具体。
  if (abort_requested_.exchange(false, std::memory_order_acq_rel)) {
    if (error) *error = "动作被新指令中断";
    throw ClawAbort("动作被新指令中断");
  }
  if (hands::interrupted()) {
    if (error) *error = "用户中断（Ctrl+C）";
    throw ClawError("用户中断（Ctrl+C）");
  }
}

// ============================== 发送 ==============================
void ClawController::sendFrame(const hands2can::Frame& frame) {
  hands2can::RawFrame raw{};
  raw.id  = config_.base_id;
  raw.dlc = hands2can::kDlc;
  std::memcpy(raw.data, frame.data(), raw.dlc);

  std::string err;
  if (!transport_->send(raw, &err)) throw ClawError("发送失败：" + err);
}

uint8_t ClawController::command(Opcode opcode, uint8_t flags, int16_t target_cdeg,
                                uint8_t speed_byte) {
  if (!can_open_) throw ClawError("CAN 通道未打开");
  const uint8_t seq = sequence_++;
  sendFrame(hands2can::encode_command(seq, opcode, flags, target_cdeg, speed_byte));
  return seq;
}

void ClawController::heartbeat() {
  // 心跳也要占一个 sequence 号：固件对每个命令都会回状态帧，
  // 复用序列号会让 waitStatus 误匹配到别人的回执。
  command(Opcode::Heartbeat);
  next_beat_s_ = hands::now_seconds() + config_.heartbeat_s;
}

// ============================== 接收 ==============================
std::optional<Feedback> ClawController::poll(int timeout_ms) {
  if (!can_open_ || transport_ == nullptr) return std::nullopt;

  hands2can::RawFrame raw{};
  if (!transport_->receive(&raw, timeout_ms)) return std::nullopt;

  Feedback fb = hands2can::decode_frame(raw.data, raw.dlc, raw.id, config_.base_id);
  if (fb.kind == Feedback::Kind::Unknown) return std::nullopt;

  switch (fb.kind) {
    case Feedback::Kind::Position:   last_position_   = fb.position;   break;
    case Feedback::Kind::Status:
    case Feedback::Kind::Fault:      last_status_     = fb.status;     break;
    case Feedback::Kind::Diagnostic: last_diagnostic_ = fb.diagnostic; break;
    default: break;
  }
  return fb;
}

bool ClawController::waitStatus(uint8_t sequence, double timeout_s,
                                hands2can::StatusFeedback* out, std::string* error) {
  const double deadline = hands::now_seconds() + timeout_s;
  bool         seen_any = false;

  while (hands::now_seconds() < deadline) {
    checkInterrupt(error);
    if (hands::now_seconds() >= next_beat_s_) heartbeat();

    auto fb = poll(50);
    if (!fb) continue;

    if (fb->kind != Feedback::Kind::Status && fb->kind != Feedback::Kind::Fault) continue;
    seen_any = true;
    if (fb->status.sequence != sequence) continue;
    if (out) *out = fb->status;
    return true;
  }

  if (error) {
    *error = seen_any
                 ? hands2can::sfmt("%.1fs 内没收到 seq=%u 的状态帧（收到了别 seq 的）",
                                   timeout_s, sequence)
                 : hands2can::sfmt("%.1fs 内没收到任何状态帧（CAN 没通？基地址 %u 不对？）",
                                   timeout_s, static_cast<unsigned>(config_.base_id));
  }
  return false;
}

bool ClawController::waitParameter(uint8_t sequence, double timeout_s,
                                   hands2can::ParameterFeedback* out, std::string* error) {
  const double deadline = hands::now_seconds() + timeout_s;
  while (hands::now_seconds() < deadline) {
    checkInterrupt(error);
    if (hands::now_seconds() >= next_beat_s_) heartbeat();

    auto fb = poll(50);
    if (!fb) continue;
    if (fb->kind != Feedback::Kind::Parameter) continue;
    if (fb->parameter.sequence != sequence) continue;
    if (out) *out = fb->parameter;
    return true;
  }
  if (error) *error = hands2can::sfmt("%.1fs 内没收到参数帧回执", timeout_s);
  return false;
}

bool ClawController::pump(double seconds, ClawLogger* logger,
                          const std::function<void(const Feedback&)>& on_feedback,
                          std::string* error) {
  const double deadline = hands::now_seconds() + std::max(0.0, seconds);
  while (true) {
    const double now = hands::now_seconds();
    if (now >= deadline) return true;
    checkInterrupt(error);

    if (now >= next_beat_s_) heartbeat();

    const int slice_ms = static_cast<int>(std::clamp((deadline - now) * 1000.0, 1.0, 50.0));
    auto      fb       = poll(slice_ms);
    if (!fb) continue;

    if (logger) logger->log(now, *fb);
    if (on_feedback) on_feedback(*fb);

    if (fb->kind == Feedback::Kind::Status || fb->kind == Feedback::Kind::Fault) {
      if (fb->status.fault_mask != 0 || fb->status.state == State::Fault) {
        if (error)
          *error = hands2can::sfmt("固件报故障 %s",
                                   hands2can::fault_text(fb->status.fault_mask).c_str());
        return false;
      }
    }
  }
}

void ClawController::settle(double seconds) {
  // 保命等待：不能被自己的 abort 打断，退出作用域时自动恢复标志。
  AbortShield shield(*this);
  const double s = (seconds < 0.0) ? config_.direction_settle_s : seconds;
  std::string  ignored;
  pump(s, nullptr, nullptr, &ignored);
}

// ============================== 安全动作 ==============================
bool ClawController::stop(std::string* error) {
  if (!can_open_) {
    if (error) *error = "CAN 通道未打开";
    return false;
  }
  // 保命命令：STOP 必须发出去并拿到回执，不能被 abort 打断。
  AbortShield shield(*this);
  try {
    const uint8_t seq = command(Opcode::Stop);
    hands2can::StatusFeedback st;
    if (!waitStatus(seq, config_.command_ack_timeout_s, &st, error)) return false;
    // STOP 是保命命令：即使固件回 FAULT 也算它收到了，不再加严。
    return true;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

bool ClawController::clearFault(std::string* error) {
  if (!ensureOpen(error)) return false;
  try {
    const uint8_t seq = command(Opcode::ClearFault);
    hands2can::StatusFeedback st;
    if (!waitStatus(seq, config_.feedback_timeout_s, &st, error)) return false;

    // ★ 固件清故障前会校验三路霍尔码。只接部分电机时其余通道霍尔线悬空
    //   （GPIO_NOPULL）会读成 0x07，固件随即拒绝并回 result=FAULT。
    //   只要本来就没有故障锁存，就不该阻塞后续动作。
    if (st.result == Result::Fault && st.fault_mask == 0 && st.state != State::Fault) {
      std::fprintf(stderr,
                   "      ⚠ 固件拒绝清故障（有霍尔通道悬空，码 0x07），"
                   "但 fault_mask=0，继续运行\n");
      return true;
    }
    if (st.fault_mask != 0 || st.state == State::Fault) {
      if (error)
        *error = hands2can::sfmt("CLEAR_FAULT：固件报故障 %s",
                                 hands2can::fault_text(st.fault_mask).c_str());
      return false;
    }
    if (st.result != Result::Ok) {
      if (error)
        *error = hands2can::sfmt("CLEAR_FAULT：固件拒绝，result=%s",
                                 hands2can::result_name(st.result));
      return false;
    }
    return true;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

// ============================== 反馈采样 ==============================
std::optional<TrioAngles> ClawController::readTrio(double timeout_s) {
  const double t = (timeout_s < 0.0) ? config_.feedback_timeout_s : timeout_s;
  const double deadline = hands::now_seconds() + t;
  while (hands::now_seconds() < deadline) {
    auto fb = poll(50);
    if (!fb) continue;
    if (fb->kind != Feedback::Kind::Position) continue;
    TrioAngles out;
    for (int i = 0; i < 3; ++i) {
      out.deg[i]       = fb->position.angles_deg[i];
      out.saturated[i] = pc::position_saturated(out.deg[i]);
    }
    return out;
  }
  return std::nullopt;
}

std::optional<hands2can::DiagnosticFeedback> ClawController::readDiagnostic(double timeout_s) {
  const double t = (timeout_s < 0.0) ? config_.feedback_timeout_s : timeout_s;
  const double deadline = hands::now_seconds() + t;
  while (hands::now_seconds() < deadline) {
    auto fb = poll(50);
    if (!fb) continue;
    if (fb->kind == Feedback::Kind::Diagnostic) return fb->diagnostic;
  }
  return std::nullopt;
}

// ============================== 参数读写 ==============================
bool ClawController::paramGet(uint8_t param_id, int channel, int16_t* value,
                              std::string* error) {
  if (!ensureOpen(error)) return false;
  // channel=0 → 固件的全局参数分支（id 10/11/12/13/15/16）；1..3 → 单路电机。
  if (channel < 0 || channel > 3) {
    if (error) *error = "参数通道必须是 0（全局）或 1..3（单路电机）";
    return false;
  }
  try {
    const uint8_t seq = command(Opcode::ParamGet, param_id, 0, static_cast<uint8_t>(channel));
    hands2can::ParameterFeedback pf;
    if (!waitParameter(seq, config_.feedback_timeout_s, &pf, error)) return false;
    if (pf.result != Result::Ok) {
      if (error)
        *error = hands2can::sfmt("PARAM_GET id=%u ch=%d 被拒，result=%s", param_id, channel,
                                 hands2can::result_name(pf.result));
      return false;
    }
    if (value) *value = pf.value;
    return true;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

bool ClawController::paramSet(uint8_t param_id, int channel, int16_t value,
                              std::string* error) {
  if (!ensureOpen(error)) return false;
  if (channel < 0 || channel > 3) {
    if (error) *error = "参数通道必须是 0（全局）或 1..3（单路电机）";
    return false;
  }
  // 提前拦一道：id=13 是只读组号，固件也会拒，但早点给出可读的提示。
  if (channel == 0 && param_id == hands2can::kParamProfileGroup) {
    if (error) *error = "profile_group(id=13) 是只读参数，不能被改写";
    return false;
  }
  try {
    const uint8_t seq = command(Opcode::ParamSet, param_id, value, static_cast<uint8_t>(channel));
    hands2can::ParameterFeedback pf;
    if (!waitParameter(seq, config_.feedback_timeout_s, &pf, error)) return false;
    if (pf.result != Result::Ok) {
      if (error)
        *error = hands2can::sfmt("PARAM_SET id=%u ch=%d = %d 被拒，result=%s", param_id, channel,
                                 value, hands2can::result_name(pf.result));
      return false;
    }
    return true;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

bool ClawController::paramSnapshot(ParamSnapshot* out, std::string* error) {
  if (!ensureOpen(error)) return false;
  if (out == nullptr) {
    if (error) *error = "out 为空";
    return false;
  }
  *out = ParamSnapshot();
  std::string first_err;
  for (int id = 1; id <= 18; ++id) {
    // id=13 是只读的 profile_group，通道 1..3 都返回同一个值。
    for (int ch = 1; ch <= 3; ++ch) {
      int16_t v  = 0;
      std::string e;
      if (paramGet(static_cast<uint8_t>(id), ch, &v, &e)) {
        out->values[static_cast<size_t>(id)][static_cast<size_t>(ch - 1)] = v;
        out->valid[static_cast<size_t>(id)][static_cast<size_t>(ch - 1)]  = true;
      } else if (first_err.empty()) {
        first_err = hands2can::sfmt("id=%d ch=%d: %s", id, ch, e.c_str());
      }
    }
  }
  if (!first_err.empty()) {
    if (error) *error = "参数快照未完整：" + first_err;
    return false;
  }
  return true;
}

bool ClawController::applyMaxPwm(int motor, int pwm, std::string* error) {
  if (!ensureOpen(error)) return false;
  if (motor < 1 || motor > 3) {
    if (error) *error = "电机号必须是 1..3";
    return false;
  }
  const auto ch = static_cast<int>(motor);

  // 固件校验：1 <= minimum <= maximum，且 startup <= maximum。
  // 所以 pwm < 当前 minimum 一定被拒 —— 先读出来给明确提示。
  int16_t min_now = 0;
  std::string e;
  if (paramGet(hands2can::kParamMinPwm, ch, &min_now, &e) && pwm < min_now) {
    if (error)
      *error = hands2can::sfmt(
          "pwm=%d 小于 M%d 当前的 minimum=%d‰，固件要求 minimum <= maximum。\n"
          "        请改用 >= %d 的值（例如 600）。",
          pwm, motor, min_now, min_now);
    return false;
  }

  // ★ 顺序不能反：先抬 maximum 再抬 startup。
  if (!paramSet(hands2can::kParamMaxPwm, ch, static_cast<int16_t>(pwm), error)) {
    if (error) *error = hands2can::sfmt("固件拒绝设置 M%d 的 maximum=%d（%s）", motor, pwm,
                                        error->c_str());
    return false;
  }
  if (!paramSet(hands2can::kParamStartupPwm, ch, static_cast<int16_t>(pwm), error)) {
    if (error) *error = hands2can::sfmt("固件拒绝设置 M%d 的 startup=%d（要求 <= maximum）", motor,
                                        pwm);
    return false;
  }
  return true;
}

bool ClawController::paramValidate(const ParamSnapshot& snap, std::string* error) const {
  // 按固件 parameter_command() 的跨字段约束逐通道检查。
  struct Rule {
    const char* name;
    int         id;
    int         lo;
    int         hi;
  };
  static const Rule kRules[] = {
      {"kp",             hands2can::kParamKp,            0, 1000},
      {"ki",             hands2can::kParamKi,            0, 1000},
      {"kd",             hands2can::kParamKd,            0, 1000},
      {"integral_limit", hands2can::kParamIntegralLimit, 0,  700},
      {"minimum",        hands2can::kParamMinPwm,        1, 1000},
      {"maximum",        hands2can::kParamMaxPwm,        1, 1000},
      {"startup",        hands2can::kParamStartupPwm,    1, 1000},
      {"startup_counts", hands2can::kParamStartupCounts, 1,  100},
      {"startup_ms",     hands2can::kParamStartupMs,    10,  800},
  };

  for (int ch = 1; ch <= 3; ++ch) {
    for (const Rule& r : kRules) {
      if (!snap.has(r.id, ch)) continue;
      const int v = snap.get(r.id, ch);
      if (v < r.lo || v > r.hi) {
        if (error)
          *error = hands2can::sfmt("M%d 的 %s = %d 超出固件允许范围 %d..%d", ch, r.name, v, r.lo,
                                   r.hi);
        return false;
      }
    }
    if (snap.has(hands2can::kParamMinPwm, ch) && snap.has(hands2can::kParamMaxPwm, ch)) {
      const int lo = snap.get(hands2can::kParamMinPwm, ch);
      const int hi = snap.get(hands2can::kParamMaxPwm, ch);
      if (lo > hi) {
        if (error)
          *error = hands2can::sfmt("M%d 的 minimum=%d > maximum=%d，固件会拒绝", ch, lo, hi);
        return false;
      }
    }
    if (snap.has(hands2can::kParamStartupPwm, ch) && snap.has(hands2can::kParamMaxPwm, ch)) {
      const int st = snap.get(hands2can::kParamStartupPwm, ch);
      const int hi = snap.get(hands2can::kParamMaxPwm, ch);
      if (st > hi) {
        if (error)
          *error = hands2can::sfmt("M%d 的 startup=%d > maximum=%d，固件会拒绝", ch, st, hi);
        return false;
      }
    }
  }
  return true;
}

// ============================== 启动自检 ==============================
bool ClawController::preflight(uint8_t motor_mask, std::string* error) {
  if (!ensureOpen(error)) return false;

  // --- [1/3] 清故障并确认固件在线 ---
  if (!clearFault(error)) return false;
  settle(config_.direction_settle_s);

  // --- [2/3] 校验选中通道的霍尔码 ---
  auto diag = readDiagnostic(3.0);
  if (!diag) {
    if (error)
      *error = "3s 内没收到诊断帧，无法校验霍尔（CAN 没通？固件没跑？基地址不对？）";
    return false;
  }
  std::string bad;
  for (int m = 1; m <= 3; ++m) {
    if ((motor_mask & (1u << (m - 1))) == 0) continue;
    const int code = diag->hall_codes[m - 1];
    if (!pc::hall_code_valid(code)) {
      bad += hands2can::sfmt(" M%d=0x%X", m, code);
    }
  }
  if (!bad.empty()) {
    if (error)
      *error = hands2can::sfmt(
          "选中通道霍尔码非法：%s\n"
          "        （合法值只可能是 1/5/4/6/2/3；0x0 和 0x7 是线悬空或没接的典型读数）\n"
          "        请检查：电机三相线 / 霍尔 5 根线 / 驱动板对应通道是否上电。",
          bad.c_str());
    return false;
  }

  // --- [3/3] 回读 PID 上限，给使用者一个明确的预期 ---
  for (int m = 1; m <= 3; ++m) {
    if ((motor_mask & (1u << (m - 1))) == 0) continue;
    int16_t lo = 0, hi = 0, st = 0;
    std::string e;
    const bool ok = paramGet(hands2can::kParamMinPwm, m, &lo, &e) &&
                    paramGet(hands2can::kParamMaxPwm, m, &hi, &e) &&
                    paramGet(hands2can::kParamStartupPwm, m, &st, &e);
    if (!ok) {
      std::fprintf(stderr, "      ⚠ M%d PID 上限回读失败：%s（继续）\n", m, e.c_str());
      continue;
    }
    std::printf("      M%d PID 上限：minimum=%d‰ maximum=%d‰ startup=%d‰\n", m, lo, hi, st);
    if (lo == hi) {
      std::fprintf(stderr,
                   "      ⚠ M%d 的 min == max == %d‰ → PID 退化成定速开环，"
                   "带负载很可能转不动然后被 500ms 断电。\n"
                   "        需要带负载就先用 --max-pwm 600 抬高上限（group 2 已是 1000）。\n",
                   m, hi);
    }
  }
  return true;
}

// ============================== 一次位移 ==============================
MoveOutcome ClawController::executeOneMove(double delta_deg, const double start_deg[3],
                                           uint8_t mask, double speed_rpm, bool execute,
                                           ClawLogger* logger, std::string* error) {
  MoveOutcome outcome;
  outcome.motor_mask = mask;
  for (int i = 0; i < 3; ++i) {
    outcome.start_deg[i] = start_deg[i];
    outcome.end_deg[i]   = start_deg[i];
  }

  // ★ 先冲掉接收缓冲区里的陈旧帧（必须有界）。
  //   上一轮结束时固件会留下 HOLD + target_reached=1 的状态帧；不冲掉的话，
  //   新命令的第一帧就可能读到它，被误判成「立刻到位」。
  //   ⚠ 无界的 while(poll(0)) 在 poll 退化成阻塞语义时会永久卡死（2026-11-16 实机踩过）。
  for (int guard = 0; guard < 64; ++guard) {
    if (!poll(0).has_value()) break;
  }

  double disp[3]      = {0.0, 0.0, 0.0};
  bool   will_move[3] = {false, false, false};
  pc::displacement_of(start_deg, mask, delta_deg, disp);
  pc::will_move_of(start_deg, mask, delta_deg, will_move);

  if (!execute) {
    outcome.kind   = MoveOutcome::Kind::Skipped;
    outcome.detail = hands2can::sfmt("dry-run：%+.2f° @ %.1f rpm mask=0x%02X", delta_deg,
                                     speed_rpm, mask);
    return outcome;
  }

  // ---- 1. 发命令并确认固件接受 ----
  const uint8_t seq = command(Opcode::SetTarget, hands2can::kFlagRelative,
                              static_cast<int16_t>(std::lround(delta_deg * 100.0)),
                              static_cast<uint8_t>(std::lround(speed_rpm * 10.0)));
  {
    hands2can::StatusFeedback st;
    std::string              e;
    if (!waitStatus(seq, config_.command_ack_timeout_s, &st, &e)) {
      outcome.kind   = MoveOutcome::Kind::Refused;
      outcome.detail = "相对位移命令无回执：" + e;
      if (error) *error = outcome.detail;
      return outcome;
    }
    if (st.fault_mask != 0 || st.state == State::Fault) {
      outcome.kind   = MoveOutcome::Kind::Refused;
      outcome.detail = hands2can::sfmt("固件报故障 %s",
                                      hands2can::fault_text(st.fault_mask).c_str());
      if (error) *error = outcome.detail;
      return outcome;
    }
    if (st.result != Result::Ok) {
      outcome.kind   = MoveOutcome::Kind::Refused;
      outcome.detail = hands2can::sfmt(
          "固件拒绝 result=%s（BUSY=正在动/没静默够, RANGE=越界, INVALID=该路未标定）",
          hands2can::result_name(st.result));
      if (error) *error = outcome.detail;
      return outcome;
    }
  }

  // ---- 2. 监视循环 ----
  const double t0     = hands::now_seconds();
  const double budget = std::min(pc::move_budget_seconds_multi(start_deg, mask, delta_deg,
                                                              speed_rpm),
                                 config_.move_timeout_cap_s);
  double next_print = t0;

  pc::MultiHallWatchdog dog;
  dog.begin(mask, will_move, t0);

  bool reached     = false;
  // ★ 必须先观察到 MOVING 之后才承认 HOLD / target_reached。
  //   冲缓冲只能挡住「命令前」的旧帧；固件周期帧仍可能插在
  //   「命令被接受」与「首次看到 MOVING」之间，多这道闸门可彻底避免误判。
  bool seen_moving = false;

  while (true) {
    const double now = hands::now_seconds();
    checkInterrupt(error);

    if (now >= next_beat_s_) heartbeat();

    for (int guard = 0; guard < 8; ++guard) {
      auto fb = poll(guard == 0 ? 2 : 0);
      if (!fb) break;
      if (logger) logger->log(now, *fb);

      if (fb->kind == Feedback::Kind::Diagnostic) {
        // ★ 顺序很重要：先喂占空比，再喂霍尔。
        //   某一路刚被固件单独断电（占空比 → 0）时，同帧的霍尔当然没变化；
        //   先把 done_ 标上，这一帧就不会被误判成堵转。
        for (int m = 1; m <= 3; ++m)
          dog.feed_duty(m, fb->diagnostic.duty_permille[m - 1], now);
        for (int m = 1; m <= 3; ++m)
          dog.feed_hall(m, fb->diagnostic.hall_codes[m - 1], now);
      } else if (fb->kind == Feedback::Kind::Position) {
        for (int i = 0; i < 3; ++i) outcome.end_deg[i] = fb->position.angles_deg[i];
      } else if (fb->kind == Feedback::Kind::Status || fb->kind == Feedback::Kind::Fault) {
        const auto& s = fb->status;
        if (s.fault_mask != 0 || s.state == State::Fault) {
          outcome.kind   = MoveOutcome::Kind::Refused;
          outcome.detail = hands2can::sfmt("运动中固件报故障 %s",
                                          hands2can::fault_text(s.fault_mask).c_str());
          outcome.elapsed_s  = now - t0;
          outcome.hall_edges = dog.total_edges();
          if (error) *error = outcome.detail;
          return outcome;
        }
        if (s.state == State::Moving) seen_moving = true;
        if (seen_moving && (s.target_reached || s.state == State::Hold)) {
          reached = true;
          break;
        }
      }
    }
    if (reached) break;

    // ★ 所有「本该动」的电机都已被固件单独断电 → 本帧位移实际结束了。
    //   不加这个出口，状态帧一旦丢失就会一直空等到超时。
    if (!dog.any_watching()) {
      reached = true;
      break;
    }

    // ---- ★ 核心安全判定：某路静默 500ms 无有效霍尔变化 → 立即断电 ----
    const int stalled = dog.stalled_motor(now);
    if (stalled != 0) {
      std::fprintf(stderr, "\n    M%d 已静默 %.0f ms 无有效霍尔变化 -> 立即断电\n", stalled,
                   dog.silent_seconds(stalled, now) * 1000.0);
      std::string ignored;
      stop(&ignored);
      outcome.kind          = MoveOutcome::Kind::Stalled;
      outcome.stalled_motor = stalled;
      outcome.elapsed_s     = now - t0;
      outcome.hall_edges    = dog.total_edges();
      outcome.detail        = hands2can::sfmt("M%d 堵转", stalled);
      return outcome;
    }

    // ---- 预算超时 ----
    if (now - t0 > budget) {
      std::fprintf(stderr, "\n    %.1fs 仍未到位 -> 停机\n", now - t0);
      std::string ignored;
      stop(&ignored);
      outcome.kind       = MoveOutcome::Kind::Timeout;
      outcome.elapsed_s  = now - t0;
      outcome.hall_edges = dog.total_edges();
      outcome.detail     = hands2can::sfmt("%.1fs 超时", now - t0);
      return outcome;
    }

    // ---- 进度显示（每 0.2s 一行）----
    if (now >= next_print) {
      std::printf("\r   ");
      for (int m = 1; m <= 3; ++m) {
        if ((mask & (1u << (m - 1))) == 0) continue;
        const double done = outcome.end_deg[m - 1] - start_deg[m - 1];
        std::printf(" M%d %+7.2f°(%5.1f%%)%s", m, outcome.end_deg[m - 1],
                    std::fabs(disp[m - 1]) < 1e-9 ? 100.0 : done / disp[m - 1] * 100.0,
                    dog.done(m) ? "[已停]" : "");
      }
      std::printf("  边沿%d  ", dog.total_edges());
      std::fflush(stdout);
      next_print = now + 0.2;
    }
  }

  std::printf("\r%*s\r", 110, "");
  outcome.kind       = MoveOutcome::Kind::Reached;
  outcome.elapsed_s  = hands::now_seconds() - t0;
  outcome.hall_edges = dog.total_edges();
  outcome.detail     = hands2can::sfmt("到位，用时 %.2fs", outcome.elapsed_s);
  return outcome;
}

// ============================== 模式 1/2：位置控制 ==============================
MoveOutcome ClawController::moveRelative(double delta_deg, uint8_t motor_mask, double speed_rpm,
                                         bool execute, std::string* error) {
  MoveOutcome agg;
  agg.motor_mask = motor_mask;

  if (!ensureOpen(error)) {
    agg.kind   = MoveOutcome::Kind::Skipped;
    agg.detail = error ? *error : "未打开";
    return agg;
  }
  if (motor_mask == 0 || (motor_mask & ~0x07u) != 0) {
    agg.kind   = MoveOutcome::Kind::Skipped;
    agg.detail = hands2can::sfmt("非法掩码 0x%02X（只允许 1..7）", motor_mask);
    if (error) *error = agg.detail;
    return agg;
  }

  // 读当前位置作为起点。
  auto trio = readTrio();
  if (!trio) {
    agg.kind   = MoveOutcome::Kind::Skipped;
    agg.detail = "1s 内没收到位置帧，无法确定起点";
    if (error) *error = agg.detail;
    return agg;
  }
  if (trio->selected_all_saturated(motor_mask)) {
    agg.kind   = MoveOutcome::Kind::Skipped;
    agg.detail =
        hands2can::sfmt("选中各路的位置读数已饱和（贴 ±%.2f°），真实位置不可知。\n"
                        "        必须先 SET_ZERO 才能安全移动。",
                        config_.position_saturation_deg);
    if (error) *error = agg.detail;
    return agg;
  }

  // 行程限幅校验。未标零时下限是 -30°，标零后是 0°。
  const double ref   = pc::frame_reference_deg(trio->deg, motor_mask);
  const auto   check = pc::check_target(ref, delta_deg, zeroed_, false);
  if (!check.ok()) {
    agg.kind   = MoveOutcome::Kind::Skipped;
    agg.detail = hands2can::sfmt("%s（当前 %.2f°，增量 %+.2f°，允许区间 %.1f..%.1f°）",
                                check.verdict_text(), ref, delta_deg, check.allowed_lo,
                                check.allowed_hi);
    if (error) *error = agg.detail;
    return agg;
  }
  if (std::fabs(check.delta_deg) < pc::kMinDeltaDeg) {
    agg.kind   = MoveOutcome::Kind::Skipped;
    agg.detail = hands2can::sfmt("增量 %.3f° 小于最小可动步长 %.3f°（5 个霍尔计数）", delta_deg,
                                pc::kMinDeltaDeg);
    if (error) *error = agg.detail;
    return agg;
  }

  // 固件没有 M1+M2 这类两路组合的单帧 → 拆成多条顺序执行。
  const auto frames = pc::split_move_masks(motor_mask);
  double     starts[3];
  to_array(*trio, starts);

  for (size_t i = 0; i < frames.size(); ++i) {
    const uint8_t one = frames[i];
    MoveOutcome   r;
    try {
      r = executeOneMove(check.delta_deg, starts, one, speed_rpm, execute, logger_, error);
    } catch (const ClawAbort& e) {
      // 被新指令打断：先把电机停下（STOP + 换向静默），再以 Aborted 收场，
      // 让调用方能立刻下发反向指令而不会撞到固件的 BUSY。
      stopAfterAbort(*this);
      agg.kind   = MoveOutcome::Kind::Aborted;
      agg.detail = e.what();
      if (error) *error = agg.detail;
      return agg;
    }

    // 合并到聚合结果：任何一次失败都整体失败。
    if (i == 0) {
      for (int k = 0; k < 3; ++k) agg.start_deg[k] = r.start_deg[k];
    }
    for (int k = 0; k < 3; ++k) agg.end_deg[k] = r.end_deg[k];
    agg.elapsed_s += r.elapsed_s;
    agg.hall_edges += r.hall_edges;
    agg.kind = r.kind;
    if (!r.detail.empty()) agg.detail = r.detail;
    if (r.kind != MoveOutcome::Kind::Reached && r.kind != MoveOutcome::Kind::Skipped) {
      agg.stalled_motor = r.stalled_motor;
      return agg;
    }

    // 换路执行前必须等换向静默期，否则下一条命令回 BUSY。
    if (i + 1 < frames.size()) settle(config_.direction_settle_s);
    // 下一条命令的起点是上一段结束后的实际位置。
    for (int k = 0; k < 3; ++k) starts[k] = r.end_deg[k];
  }
  return agg;
}

MoveOutcome ClawController::moveAbsolute(double target_deg, uint8_t motor_mask, double speed_rpm,
                                         bool execute, std::string* error) {
  if (!ensureOpen(error)) {
    MoveOutcome out;
    out.kind   = MoveOutcome::Kind::Skipped;
    out.detail = error ? *error : "未打开";
    return out;
  }
  auto trio = readTrio();
  if (!trio) {
    MoveOutcome out;
    out.kind   = MoveOutcome::Kind::Skipped;
    out.detail = "1s 内没收到位置帧，无法确定当前位置";
    if (error) *error = out.detail;
    return out;
  }
  // 绝对坐标换算成相对增量，转发给 moveRelative 走同一套安全逻辑。
  const double ref = pc::frame_reference_deg(trio->deg, motor_mask);
  return moveRelative(target_deg - ref, motor_mask, speed_rpm, execute, error);
}

// ============================== 模式 3：跑合 ==============================
bool ClawController::runIn(int direction, uint8_t motor_mask, double seconds, bool execute,
                           std::string* error) {
  if (!ensureOpen(error)) return false;
  if (direction != 0 && direction != 1) {
    if (error) *error = "direction 只能是 0 或 1";
    return false;
  }
  if (motor_mask == 0) motor_mask = hands2can::kAllMotorsMask;
  if ((motor_mask & ~0x07u) != 0) {
    if (error) *error = hands2can::sfmt("非法掩码 0x%02X", motor_mask);
    return false;
  }
  // ★ RUN_IN 不受固件 15s 运动超时约束 —— claw_control.c:1040 的 run_in_active
  //   分支在任何位置判定之前就 return 了。它只需要上位机每 500ms 喂一次心跳
  //   （claw_control.c:957 的 COMM_TIMEOUT 看门狗）。所以这里**不能**套用
  //   move_timeout_cap_s，否则默认 30s 的往复旋转会被莫名截断到 14s。
  if (seconds <= 0.0) {
    if (error) *error = "RUN_IN 时长必须大于 0";
    return false;
  }
  const double capped = seconds;

  if (!execute) {
    std::printf("      [dry-run] RUN_IN dir=%d mask=0x%02X %.1fs @ %d‰\n", direction, motor_mask,
                capped, config_.run_in_duty_permille);
    return true;
  }

  try {
    // RUN_IN 的第 [6] 字节放的是电机掩码（写 0 等价于 7）。
    const uint8_t seq = command(Opcode::RunIn, static_cast<uint8_t>(direction), 0, motor_mask);
    hands2can::StatusFeedback st;
    if (!waitStatus(seq, config_.command_ack_timeout_s, &st, error)) return false;
    if (st.result != Result::Ok) {
      if (error)
        *error = hands2can::sfmt("RUN_IN 被拒，result=%s", hands2can::result_name(st.result));
      return false;
    }

    // 跑到时间到，或固件自己停下来（跑合期间没有位置目标，所以靠时间控）。
    const double deadline = hands::now_seconds() + capped;
    while (hands::now_seconds() < deadline) {
      checkInterrupt(error);
      const double now = hands::now_seconds();
      if (now >= next_beat_s_) heartbeat();
      const int slice_ms =
          static_cast<int>(std::clamp((deadline - now) * 1000.0, 1.0, 50.0));
      auto fb = poll(slice_ms);
      if (!fb) continue;
      if (fb->kind == Feedback::Kind::Status || fb->kind == Feedback::Kind::Fault) {
        if (fb->status.fault_mask != 0 || fb->status.state == State::Fault) {
          std::string ignored;
          stop(&ignored);
          if (error)
            *error = hands2can::sfmt("跑合中固件报故障 %s",
                                     hands2can::fault_text(fb->status.fault_mask).c_str());
          return false;
        }
      }
    }
    stop(error);
    return true;
  } catch (const ClawAbort& e) {
    stopAfterAbort(*this);
    if (error) *error = e.what();
    return false;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

// ============================== 模式 4：点动 ==============================
bool ClawController::jog(int motor, int direction, bool execute, std::string* error) {
  if (!ensureOpen(error)) return false;
  if (motor < 1 || motor > 3) {
    if (error) *error = "电机号必须是 1..3";
    return false;
  }
  if (direction != 0 && direction != 1) {
    if (error) *error = "direction 只能是 0 或 1";
    return false;
  }

  if (!execute) {
    std::printf("      [dry-run] JOG M%d dir=%d（%dms，最多 %d 个霍尔计数）\n", motor, direction,
                config_.jog_duration_ms, config_.jog_max_counts);
    return true;
  }

  try {
    // JOG 的第 [6] 字节放电机号 1..3；DIR 电平放在 flags 里。
    const uint8_t seq = command(Opcode::Jog, static_cast<uint8_t>(direction), 0,
                                static_cast<uint8_t>(motor));
    hands2can::StatusFeedback st;
    if (!waitStatus(seq, config_.command_ack_timeout_s, &st, error)) return false;
    if (st.result != Result::Ok) {
      if (error)
        *error = hands2can::sfmt("JOG 被拒，result=%s"
                                "（BUSY=还在静默期，压住 300ms 以上再试）",
                                hands2can::result_name(st.result));
      return false;
    }
    // 固件自己会在 200ms（+20ms 换向静默）后断电，这里只需等到它停下来。
    std::string ignored;
    pump(config_.direction_quiet_ms / 1000.0, nullptr, nullptr, &ignored);
    return true;
  } catch (const ClawAbort& e) {
    stopAfterAbort(*this);
    if (error) *error = e.what();
    return false;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

// ============================== 模式 5：找张开端 ==============================
bool ClawController::seekOpen(uint8_t motor_mask, bool execute, std::string* error,
                             double wait_timeout_s) {
  if (!ensureOpen(error)) return false;
  if ((motor_mask & ~0x07u) != 0 || motor_mask == 0) {
    if (error) *error = hands2can::sfmt("非法掩码 0x%02X", motor_mask);
    return false;
  }

  // SEEK_OPEN 的 [6] 字节：0 = 三路同时，1..3 = 单路。
  // ★ 0x07 有单帧编码（[6]=0 → 固件 mask=0x07），一条命令让固件在**同一个 10ms
  //   控制周期**里给三路同时 set_pwm()，三指真正同步张开；
  //   只有 0x03/0x05/0x06 这类两路组合没有编码，才必须拆成单路顺序执行。
  const auto parts = pc::split_move_masks(motor_mask);
  // 单路掩码 → [6] 的电机编号（三路掩码由调用处单独处理成 0）。
  const auto motor_code_of = [](uint8_t one_hot) {
    for (int m = 1; m <= 3; ++m)
      if (one_hot == static_cast<uint8_t>(1u << (m - 1))) return static_cast<uint8_t>(m);
    return static_cast<uint8_t>(0);
  };

  if (!execute) {
    if (parts.size() > 1) {
      // 两路组合真跑会拆成多帧单路 SEEK_OPEN，dry-run 也要如实反映
      std::printf("      [dry-run] SEEK_OPEN mask=0x%02X → 拆成 %zu 帧单路（每路 %d‰，%dms 无进展判端）\n",
                  motor_mask, parts.size(),
                  config_.seek_duty_permille, config_.seek_no_progress_ms);
      uint8_t seq = 0;
      for (uint8_t part : parts) {
        const uint8_t motor_code = motor_code_of(part);
        const auto frame = hands2can::encode_command(++seq, Opcode::SeekOpen, 0, 0, motor_code);
        std::printf("        ID=0x%03X opcode=SEEK_OPEN(0x0A) motor=%d  %s\n",
                    static_cast<unsigned>(baseId()), motor_code,
                    hands2can::to_hex(frame).c_str());
      }
      return true;
    }
    std::printf("      [dry-run] SEEK_OPEN mask=0x%02X motor_code=%d（一条帧 %s，每路 %d‰，%dms 无进展判端）\n",
                motor_mask, motor_code_of(motor_mask), pc::mask_text(motor_mask).c_str(),
                config_.seek_duty_permille, config_.seek_no_progress_ms);
    return true;
  }

  try {
    // ★ 两路组合（0x03/0x05/0x06）不短路：每路都跑完再汇总，一路失败不该让
    //   另一路一次都不下发。0x07 与单路都不进这个分支。
    if (parts.size() > 1) {
      std::string combined;
      int failed = 0;
      for (uint8_t part : parts) {
        std::string sub_err;
        if (!seekOpen(part, execute, &sub_err, wait_timeout_s)) {
          ++failed;
          combined += hands2can::sfmt("%s%s：%s", combined.empty() ? "" : "；",
                                      pc::mask_text(part).c_str(),
                                      sub_err.empty() ? "未确认到端点" : sub_err.c_str());
        }
        settle(config_.direction_settle_s);
      }
      if (failed != 0) {
        if (error) *error = combined;
        return false;
      }
      return true;
    }

    // 0x07 → [6]=0（三路同帧同步）；0x01/0x02/0x04 → [6]=1/2/3
    const uint8_t byte6 = (motor_mask == pc::kAllMotorMask) ? 0 : motor_code_of(motor_mask);
    const uint8_t seq   = command(Opcode::SeekOpen, 0, 0, byte6);
    hands2can::StatusFeedback st;
    if (!waitStatus(seq, config_.command_ack_timeout_s, &st, error)) return false;
    if (st.result != Result::Ok) {
      if (error)
        *error = hands2can::sfmt("SEEK_OPEN 被拒，result=%s", hands2can::result_name(st.result));
      return false;
    }

    // 固件在 seek_no_progress_ms 无霍尔进展后自己断电：
    //   grip 路径 → HOLD 且 fault=0（data[7] bit7 不置位）
    //   非 grip 的 seek 路径 → IDLE 且 fault=0（claw_control.c:1010-1020）
    // ★ 所以「Idle」也是正常到端点的收尾状态，只认 Hold 会必然超时。
    //   用 seen_moving 闸门防止「刚发命令时固件还停在 Idle」被误判成功。
    const double wait_s   = (wait_timeout_s >= 0.0)
                                ? wait_timeout_s
                                : config_.seek_timeout_ms / 1000.0 + 1.0;
    const double deadline = hands::now_seconds() + wait_s;
    bool         seen_moving = false;
    State        last_state  = State::Idle;
    uint8_t      last_fault  = 0;
    while (hands::now_seconds() < deadline) {
      checkInterrupt(error);
      const double now = hands::now_seconds();
      if (now >= next_beat_s_) heartbeat();
      auto fb = poll(50);
      if (!fb) continue;
      if (logger_ != nullptr) logger_->log(now, *fb);
      if (fb->kind == Feedback::Kind::Status || fb->kind == Feedback::Kind::Fault) {
        last_state = fb->status.state;
        last_fault = fb->status.fault_mask;
        if (fb->status.state == State::Moving) seen_moving = true;
        if (seen_moving && (fb->status.target_reached || fb->status.state == State::Hold ||
                            fb->status.state == State::Idle))
          return true;
        // 找端时「堵转」是**预期结果**，不算故障。
        if (fb->status.fault_mask != 0) {
          std::printf("      seek 结束（固件侧锁存 %s，属寻端正常现象）\n",
                      hands2can::fault_text(fb->status.fault_mask).c_str());
          return true;
        }
      }
    }
    std::printf("      ⚠ seek 超时，未确认到达机械限位\n");
    {
      std::string ignored;
      stop(&ignored);
    }
    if (error)
      *error = hands2can::sfmt(
          "SEEK_OPEN %s 在 %.1fs 内未确认到端点（最后状态 %s，fault=%s）；"
          "手指可能已张开，用 --once 3 看读数确认",
          pc::mask_text(motor_mask).c_str(), wait_s, hands2can::state_name(last_state),
          hands2can::fault_text(last_fault).c_str());
    return false;
  } catch (const ClawAbort& e) {
    // 反向指令（1→-1 / -1→1）要求立刻改发：先停稳，把「到端点」判成中断而不是
    // 失败，这样调用方可以马上接着下发新动作。
    stopAfterAbort(*this);
    if (error) *error = e.what();
    return false;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

// ============================== 模式 6：夹持 ==============================
bool ClawController::grip(bool execute, std::string* error) {
  if (!ensureOpen(error)) return false;

  if (!execute) {
    std::printf("      [dry-run] GRIP 三路，%d‰ → 堵转后转 %d/%d/%d‰ 保持\n",
                config_.grip_duty[0], config_.hold_duty[0], config_.hold_duty[1],
                config_.hold_duty[2]);
    return true;
  }

  try {
    // GRIP 命令的第 [6] 字节必须为 0（固件要求 speed_drpm == 0）。
    const uint8_t seq = command(Opcode::Grip);
    hands2can::StatusFeedback st;
    if (!waitStatus(seq, config_.command_ack_timeout_s, &st, error)) return false;
    if (st.result == Result::Busy) {
      if (error) *error = "GRIP 被拒：已经在夹持中（BUSY）";
      return false;
    }
    if (st.result != Result::Ok) {
      if (error) *error = hands2can::sfmt("GRIP 被拒，result=%s", hands2can::result_name(st.result));
      return false;
    }

    const double deadline =
        hands::now_seconds() + (config_.grip_timeout_ms + config_.grip_no_progress_ms) / 1000.0;
    while (hands::now_seconds() < deadline) {
      checkInterrupt(error);
      const double now = hands::now_seconds();
      if (now >= next_beat_s_) heartbeat();
      auto fb = poll(50);
      if (!fb) continue;
      if (logger_ != nullptr) logger_->log(now, *fb);
      if (fb->kind == Feedback::Kind::Status || fb->kind == Feedback::Kind::Fault) {
        // 夹到位后固件转 HOLD 并持续用 hold_duty 保压 —— 这就是成功。
        if (fb->status.state == State::Hold || fb->status.target_reached) return true;
        if (fb->status.fault_mask != 0) {
          // 夹持过程中霍尔停止变化是**预期行为**，只有真正的通信/同步故障才算失败。
          const uint8_t real = static_cast<uint8_t>(
              fb->status.fault_mask & (hands2can::kFaultSync | hands2can::kFaultCommTimeout));
          if (real != 0) {
            if (error)
              *error = hands2can::sfmt("夹持中发生真故障 %s",
                                       hands2can::fault_text(real).c_str());
            return false;
          }
          std::printf("      grip 结束（电机端已堵转保持，fault=%s 属正常）\n",
                      hands2can::fault_text(fb->status.fault_mask).c_str());
          return true;
        }
      }
    }
    std::fprintf(stderr, "      ⚠ grip 超时（未收到 HOLD）\n");
    return false;
  } catch (const ClawAbort& e) {
    stopAfterAbort(*this);
    if (error) *error = e.what();
    return false;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

// ============================== 模式 7：标零 ==============================
bool ClawController::setZero(bool require_confirm, std::string* error) {
  if (!ensureOpen(error)) return false;

  if (require_confirm) {
    std::printf(
        "\n"
        "  ┌──────────────────────────────────────────────────────────────┐\n"
        "  │  SET_ZERO 会把**当前物理位置**定义为 0°。                      │\n"
        "  │  ★ 一次清三路，不能只标一路。                                 │\n"
        "  │  ★ 只写 RAM —— 每次上电都要重新标零。                          │\n"
        "  │  标零前请确认三路都在期望的开合位置上。                        │\n"
        "  └──────────────────────────────────────────────────────────────┘\n"
        "  确认请输入大写 SET_ZERO 后回车（其它任何输入都会取消）：");
    std::fflush(stdout);
    char buf[64] = {0};
    if (std::fgets(buf, sizeof(buf), stdin) == nullptr) {
      if (error) *error = "读取确认输入失败";
      return false;
    }
    // 去掉行尾回车
    std::string line(buf);
    while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) line.pop_back();
    if (line != "SET_ZERO") {
      std::printf("  已取消。\n");
      if (error) *error = "用户取消标零";
      return false;
    }
  }

  try {
    // 标零前先停机，避免在运动中改变坐标原点。
    std::string ignored;
    stop(&ignored);
    settle(0.5);

    const uint8_t seq = command(Opcode::SetZero);
    hands2can::StatusFeedback st;
    if (!waitStatus(seq, config_.command_ack_timeout_s, &st, error)) return false;
    if (st.result != Result::Ok) {
      if (error)
        *error = hands2can::sfmt("SET_ZERO 被拒，result=%s", hands2can::result_name(st.result));
      return false;
    }

    // 验证三路都回到 0 附近且不饱和。
    auto trio = readTrio();
    if (!trio) {
      if (error) *error = "标零后 1s 内没收到位置帧，无法验证";
      return false;
    }
    for (int i = 0; i < 3; ++i) {
      if (trio->saturated[i]) {
        if (error)
          *error = hands2can::sfmt("标零后 M%d 仍饱和（%.2f°），固件可能没接受", i + 1,
                                   trio->deg[i]);
        return false;
      }
      if (std::fabs(trio->deg[i]) > 1.0) {
        std::fprintf(stderr, "      ⚠ M%d 标零后读数为 %.2f°（预期 0°）\n", i + 1, trio->deg[i]);
      }
    }
    zeroed_ = true;
    std::printf("  ✅ 标零完成：三路 %.2f° / %.2f° / %.2f°（区间已变为 0..120°）\n", trio->deg[0],
                trio->deg[1], trio->deg[2]);
    return true;
  } catch (const ClawAbort& e) {
    // 标零被中途打断时原点可能只改了一半：先把机构停下，再如实报错，
    // 让上层提示重新标零，而不是当作普通动作失败继续跑轨迹。
    stopAfterAbort(*this);
    if (error) *error = hands2can::sfmt("标零被中断（%s），原点可能不一致，请重新标零", e.what());
    return false;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

// ============================== 状态监控 ==============================
bool ClawController::monitor(double seconds, ClawLogger* logger, std::string* error,
                             const std::function<void(const Feedback&)>& on_feedback) {
  if (!ensureOpen(error)) return false;
  // ★ 只喂心跳、只读反馈，绝不发任何动作命令。
  try {
    return pump(seconds, logger, on_feedback, error);
  } catch (const ClawAbort& e) {
    stopAfterAbort(*this);
    if (error) *error = e.what();
    return false;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}

}  // namespace hands