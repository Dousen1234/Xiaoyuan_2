// =============================================================================
//  claw_controller.h  ——  手爪电机控制主类
//
//  封装风格对齐仓库里的 include/taihu/motor_controller.h：
//    - 所有可调参数集中在 ClawConfig（不在方法签名里散落魔法数字）
//    - 三种构造方式（借用外部传输层 / 自持 SocketCAN）
//    - 全部方法 bool 返回 + std::string* error 输出，不抛异常
//    - execute=false 只做参数校验与计划打印，不开总线、不发帧（dry-run 语义）
//    - 禁用拷贝
//
//  ┌───────────────────────────────────────────────────────────────────────┐
//  │  ★★★  警告：除显式标注 dry-run 的调用外，本类所有方法都会让电机动作  │
//  │  或改写固件 RAM 参数。调用前必须确认：                                │
//  │    1. 手爪运动范围内无人、无夹持物；                                  │
//  │    2. 已用 --dry-run 看过执行计划；                                   │
//  │    3. 已确认 group 号（PARAM_GET id=13）与 PID 上限（id=5/6/7）。      │
//  └───────────────────────────────────────────────────────────────────────┘
//
//  8 种控制模式（对应用户要求「都要」）：
//    1. moveRelative   相对位移（键盘输角度）
//    2. moveAbsolute   绝对坐标（标零后才有意义）
//    3. runIn          跑合：恒定占空比连续转，测机械与霍尔
//    4. jog            点动：单次短脉冲
//    5. seekOpen       找张开端：一路连续撞到机械限位为止
//    6. grip           夹持：PWM 递增 + 堵转保持
//    7. setZero        标零：把当前位置定义为 0°
//    8. paramGet/Set   参数读写（含 snapshot / validate 做全量比对）
//  另有 monitor() 做纯监听、stop()/clearFault() 做安全动作。
// =============================================================================
#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "claw_config.h"

#include "../hands2can/can_transport.h"
#include "../hands2can/claw_protocol.h"
#include "../hands2can/socket_can.h"

namespace hands {

class ClawLogger;   // 前向声明，避免强制包含 claw_logger.h

// ============================== 异常类型 ==============================
/// 只用于「调用方没按契约检查返回值」的编程错误，正常流程一律走 bool 返回。
class ClawError : public std::runtime_error {
 public:
  explicit ClawError(const std::string& what) : std::runtime_error(what) {}
};

/// 由 requestAbort() 主动打断当前阻塞动作时抛出。继承 ClawError 是为了让
/// 现有的 `catch (const std::exception&)` 仍然兜得住，同时让上层能先 catch
/// 它、把结果判成「被新指令中断」而不是「动作失败」。
class ClawAbort : public ClawError {
 public:
  explicit ClawAbort(const std::string& what) : ClawError(what) {}
};

// ============================== 执行结果 ==============================
/// 一次位移的结果。字段与 test_positionctrl 的 MoveOutcome 保持一致，
/// 便于把旧日志/旧测试直接搬过来比对。
struct MoveOutcome {
  enum class Kind {
    Reached,   ///< 固件报 target_reached 或转 HOLD
    Stalled,   ///< 上位机 500ms 看门狗判定某路无有效霍尔变化，已发 STOP
    Timeout,   ///< 超过预算时间仍不到位，已发 STOP
    Refused,   ///< 固件拒绝命令（fault / busy / range / invalid）
    Skipped,   ///< dry-run 或参数校验未通过，根本没有发帧
    Aborted,   ///< 被 requestAbort() 主动打断（换向指令），已停下
  };

  Kind    kind        = Kind::Timeout;
  double  elapsed_s   = 0.0;
  double  start_deg[3] = {0.0, 0.0, 0.0};
  double  end_deg[3]   = {0.0, 0.0, 0.0};
  uint8_t motor_mask   = 0;
  int     hall_edges   = 0;
  int     stalled_motor = 0;   ///< 哪一路堵转（0 = 不是堵转）
  std::string detail;          ///< 供日志用的单行说明

  const char* kind_name() const {
    switch (kind) {
      case Kind::Reached: return "到位";
      case Kind::Stalled: return "堵转已断电";
      case Kind::Timeout: return "超时已停机";
      case Kind::Refused: return "固件拒绝";
      case Kind::Skipped: return "未执行(dry-run)";
      case Kind::Aborted: return "已中断";
    }
    return "?";
  }
};

/// 三路角度快照 + 每路饱和标记。
struct TrioAngles {
  double deg[3]       = {0.0, 0.0, 0.0};
  bool   saturated[3] = {false, false, false};

  bool any_saturated() const {
    for (bool s : saturated) {
      if (s) return true;
    }
    return false;
  }
  /// 选中各路是否**全部**饱和（部分饱和时只需警告那一路，不必整体拒绝）。
  bool selected_all_saturated(uint8_t mask) const {
    bool any = false;
    for (int m = 1; m <= 3; ++m) {
      if ((mask & (1u << (m - 1))) == 0) continue;
      any = true;
      if (!saturated[m - 1]) return false;
    }
    return any;
  }
};

/// 参数快照：18 个参数 ID × 3 通道，按 [id][channel] 索引。
struct ParamSnapshot {
  /// values[id][ch-1]，id 取 1..18，ch 取 1..3。未读到的保持 0。
  std::vector<std::vector<int16_t>> values;
  std::vector<std::vector<bool>>    valid;

  ParamSnapshot() : values(19, std::vector<int16_t>(3, 0)),
                    valid(19, std::vector<bool>(3, false)) {}

  bool has(int id, int channel) const {
    if (id < 0 || id > 18 || channel < 1 || channel > 3) return false;
    return valid[static_cast<size_t>(id)][static_cast<size_t>(channel - 1)];
  }
  int16_t get(int id, int channel) const {
    return values[static_cast<size_t>(id)][static_cast<size_t>(channel - 1)];
  }
};

// ============================== 主类 ==============================
class ClawController {
 public:
  // ---------- 构造 / 析构 ----------
  /// 借用外部传输层。transport 的生命周期由调用方管理。
  ClawController(hands2can::CanTransport& transport, const ClawConfig& config);

  /// 自持 SocketCAN：内部 open/close，析构时先发 STOP 再释放。
  explicit ClawController(const ClawConfig& config);

  ~ClawController();

  ClawController(const ClawController&)            = delete;
  ClawController& operator=(const ClawController&) = delete;

  // ---------- 生命周期与访问 ----------
  const ClawConfig& config() const { return config_; }
  ClawConfig&       config() { return config_; }
  bool              ownsCan() const { return owns_can_; }
  bool              isOpen() const { return can_open_; }
  uint16_t          baseId() const { return config_.base_id; }
  uint8_t           sequence() const { return sequence_; }

  /// 是否已在本上电周期内标过零。
  /// ★ 固件的零点只存 RAM，断电即失效；本标志只是上位机的镜像，
  ///   由 setZero() 成功后置 true，或由调用方用 setZeroed() 手工声明
  ///   （对应命令行 --zeroed：不发帧、只改判定下限）。
  bool zeroed() const { return zeroed_; }
  void setZeroed(bool v) { zeroed_ = v; }

  /// 挂一个日志器，运动会把收到的每一帧都写进去。传 nullptr 解除。
  void setLogger(ClawLogger* logger) { logger_ = logger; }
  ClawLogger* logger() const { return logger_; }

  /// 打开总线。自持模式必须调用；借用模式由传输层自己保证已打开。
  bool open(std::string* error = nullptr);
  void close();

  // ---------- 安全动作 ----------
  /// 发 STOP 立即断电。这是唯一在任何情况下都该成功的命令。
  bool stop(std::string* error = nullptr);
  /// 清故障。只接了部分电机时其余通道霍尔悬空会让固件返回 FAULT，
  /// 此时若 fault_mask 已为 0 则只告警不报错（实机踩过）。
  bool clearFault(std::string* error = nullptr);
  /// 停机后等待换向静默期（固件要求同通道 ≥300ms 无霍尔边沿）。
  void settle(double seconds = -1.0);

  // ---------- 打断当前阻塞动作（多手爪轨迹编排用）----------
  /// 请求中断当前正在阻塞执行的 seekOpen()/grip()/moveRelative() 等动作。
  /// 阻塞循环在下一拍（≤ control_period_ms，默认 10ms）检查到这个标志就抛
  /// ClawAbort 退出，把电机留在已发 STOP 的状态。
  ///
  /// 语义：标志是**一次性**的，被 checkInterrupt() 消费后自动清零。
  /// stop()/settle() 不受它影响（保命命令必须永远能执行成功）。
  ///
  /// 注意：本类整体不是线程安全的（sequence_/next_beat_s_/last_status_ 共享）。
  /// 唯一被设计成跨线程调用的就是这两个函数 —— 底层是 atomic<bool>。
  void requestAbort() noexcept {
    abort_requested_.store(true, std::memory_order_release);
  }
  /// 撤销尚未被消费的中断请求。返回撤销前标志是否已置位。
  bool clearAbort() noexcept {
    return abort_requested_.exchange(false, std::memory_order_acq_rel);
  }
  bool abortPending() const noexcept {
    return abort_requested_.load(std::memory_order_acquire);
  }

  // ---------- 模式 1/2：位置控制 ----------
  /// 相对当前位置转动 delta_deg。mask 只支持 7（三路同时）/1/2/4（单路），
  /// 其它组合会自动拆成多条顺序执行（固件无对应单帧）。
  MoveOutcome moveRelative(double  delta_deg,
                           uint8_t motor_mask,
                           double  speed_rpm,
                           bool    execute,
                           std::string* error = nullptr);

  /// 绝对坐标。标零后区间 [0, 120]，未标零 [-30, 120]。
  MoveOutcome moveAbsolute(double  target_deg,
                           uint8_t motor_mask,
                           double  speed_rpm,
                           bool    execute,
                           std::string* error = nullptr);

  // ---------- 模式 3：跑合 ----------
  /// 恒定 1000‰ 占空比连续转 direction(0/1)，持续 seconds 秒。
  /// ⚠ 固件侧 move_timeout_ms=15s 会锁故障，所以单次不要超过 14s。
  bool runIn(int direction, uint8_t motor_mask, double seconds, bool execute,
             std::string* error = nullptr);

  // ---------- 模式 4：点动 ----------
  /// 单次短脉冲（固件侧 200ms、最多 10 个霍尔计数）。
  bool jog(int motor, int direction, bool execute, std::string* error = nullptr);

  // ---------- 模式 5：找张开端 ----------
  /// 单路连续撞机械限位，固件在 500ms 无霍尔进展后锁存停止。
  /// ★ 三路（0x07）走**一条** `[6]=0` 的帧，固件在同一 10ms 周期内给三路同时通电，
  ///   所以三指是真正同步张开；两路组合（0x03/0x05/0x06）没有单帧编码，才拆帧顺序执行。
  /// ★ 不自动设零 —— 必须人工确认后再调 setZero()。
  /// wait_timeout_s < 0 表示用 config_.seek_timeout_ms + 1s 的默认上限。
  bool seekOpen(uint8_t motor_mask, bool execute, std::string* error = nullptr,
                double wait_timeout_s = -1.0);

  // ---------- 模式 6：夹持 ----------
  /// 不使用位置目标；逐路拉 PWM 到 grip_duty，500ms 无进展切 hold_duty 保持。
  bool grip(bool execute, std::string* error = nullptr);

  // ---------- 模式 7：标零 ----------
  /// ★ 四条语义（固件 claw_control.c:843）：
  ///   ① 不转电机；② 一次清三路，不能只标一路；
  ///   ③ 把当前物理位置定义为 0°；④ 只写 RAM，上电后需重新标。
  /// require_confirm=true 时要求再敲一次 "SET_ZERO" 才真正执行。
  bool setZero(bool require_confirm, std::string* error = nullptr);

  // ---------- 模式 8：参数读写 ----------
  /// channel = 0 表示**全局参数**（固件 parameter_read 的 channel==0 分支：
  /// id 10/11/12/13/15/16），其中 id=13 是只读的 profile_group（组号）。
  /// channel = 1..3 表示单路电机参数。channel < 0 或 > 3 直接返回 false。
  bool paramGet(uint8_t param_id, int channel, int16_t* value,
                std::string* error = nullptr);
  /// ★ channel=0 时固件只允许写 id 10/11/12/15/16；id=13（组号）不可写。
  bool paramSet(uint8_t param_id, int channel, int16_t value,
                std::string* error = nullptr);
  /// 读全部 18 个参数 × 3 通道。任一读失败即返回 false（快照里已读到的仍保留）。
  bool paramSnapshot(ParamSnapshot* out, std::string* error = nullptr);
  /// 把该通道的 max_pwm 与 startup_pwm 一起抬到 pwm（先 max 后 startup，
  /// 因为固件要求 startup <= maximum）。
  bool applyMaxPwm(int motor, int pwm, std::string* error = nullptr);
  /// 校验一组参数是否符合固件的跨字段约束（min<=max、startup<=max 等）。
  bool paramValidate(const ParamSnapshot& snap, std::string* error = nullptr) const;

  // ---------- 状态监控 ----------
  /// 纯监听 seconds 秒：只喂心跳、只读反馈，不发任何动作命令。
  /// on_feedback 每读到一个有效反馈帧就回调一次（可为空 = 不回调）。
  bool monitor(double seconds, ClawLogger* logger = nullptr, std::string* error = nullptr,
               const std::function<void(const hands2can::Feedback&)>& on_feedback = nullptr);
  /// 读一帧位置帧（三路角度）。
  std::optional<TrioAngles> readTrio(double timeout_s = -1.0);
  /// 读一帧诊断帧（三路霍尔码 + 占空比）。
  std::optional<hands2can::DiagnosticFeedback> readDiagnostic(double timeout_s = -1.0);

  std::optional<hands2can::Feedback> poll(int timeout_ms = 50);
  const hands2can::PositionFeedback*   lastPosition() const {
    return last_position_ ? &*last_position_ : nullptr;
  }
  const hands2can::StatusFeedback* lastStatus() const {
    return last_status_ ? &*last_status_ : nullptr;
  }
  const hands2can::DiagnosticFeedback* lastDiagnostic() const {
    return last_diagnostic_ ? &*last_diagnostic_ : nullptr;
  }

  // ---------- 启动自检（对应 test_positionctrl 的 5 步）----------
  /// 清故障 → 校验选中通道霍尔合法 → 回读 PID 参数。
  /// 不通过时返回 false 并填 error，调用方应放弃后续动作。
  bool preflight(uint8_t motor_mask, std::string* error = nullptr);

 private:
  // ---------- 内部实现 ----------
  /// 发一条命令，返回它用的 sequence。
  uint8_t command(hands2can::Opcode opcode,
                  uint8_t          flags       = 0,
                  int16_t          target_cdeg = 0,
                  uint8_t          speed_byte  = 0);
  void    sendFrame(const hands2can::Frame& frame);
  /// 只刷固件里的命令时间戳，不改任何动作状态。
  void    heartbeat();
  /// 等某条 sequence 的状态反馈，被拒/报故障/无回帧都返回 false。
  bool    waitStatus(uint8_t sequence, double timeout_s,
                     hands2can::StatusFeedback* out, std::string* error);
  /// 等参数帧。
  bool    waitParameter(uint8_t sequence, double timeout_s,
                        hands2can::ParameterFeedback* out, std::string* error);
  /// 在 seconds 秒内持续喂心跳并读反馈。
  bool    pump(double seconds, ClawLogger* logger,
               const std::function<void(const hands2can::Feedback&)>& on_feedback,
               std::string* error);
  /// 一次位移的完整执行（内部已处理 500ms 看门狗与预算超时）。
  MoveOutcome executeOneMove(double delta_deg, const double start_deg[3],
                             uint8_t mask, double speed_rpm, bool execute,
                             ClawLogger* logger, std::string* error);
  void    checkInterrupt(std::string* error) const;
  bool    ensureOpen(std::string* error) const;

  // ---------- 成员 ----------
  std::unique_ptr<hands2can::SocketCan>  owned_transport_;
  hands2can::CanTransport*               transport_ = nullptr;
  bool                                   owns_can_  = false;
  bool                                   can_open_  = false;

  ClawConfig config_;
  uint8_t    sequence_    = 0;
  /// 固件零点只存 RAM，这里只做上位机镜像，用于决定行程下限 -30° 还是 0°。
  bool       zeroed_      = false;
  /// 非拥有指针；由测试程序创建与销毁。
  ClawLogger* logger_     = nullptr;
  /// 心跳必须由实例级时钟驱动：若每次 pump() 都重置，以 0.1s 步长分片调用时
  /// 永远攒不满 0.2s，就会漏喂固件 500ms 看门狗导致通信超时故障。
  double     next_beat_s_ = 0.0;

  std::optional<hands2can::PositionFeedback>   last_position_;
  std::optional<hands2can::StatusFeedback>     last_status_;
  std::optional<hands2can::DiagnosticFeedback> last_diagnostic_;

  /// checkInterrupt() 是 const，却被跨线程写 —— 必须 mutable + atomic。
  /// 一次性标志：checkInterrupt() 里用 exchange(false) 消费。
  mutable std::atomic<bool> abort_requested_{false};
};

}  // namespace hands