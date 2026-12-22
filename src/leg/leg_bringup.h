#ifndef LEGS_SINGLE_LEG_BRINGUP_H
#define LEGS_SINGLE_LEG_BRINGUP_H

/**
 * @file leg_bringup.h
 * @brief 单腿「开机自检 + 回 0 位 + 上电放行（+ 手爪自检）」的完整启动流程。
 *
 * 把原先写死在 tools/leg/legs_single_claw_main.cpp main() 里的启动段落整体搬到这里，
 * 让调用方只需要指定「哪一条腿」以及一台已经建好的 LegController，就能走完同一条
 * 被现场验证过的启动路径：
 *
 *   ZERO 门（可选）→ [1/5] 腿臂自检 → [2/5] 解抱闸 + 回 0 规划
 *   → **关节确认门** → [3/5] 慢速回 0 位 → [4/5] 上电 + 放行
 *   → 打开手爪 CAN → **手爪确认门** → 手爪自检 → [7 步完成]
 *
 *   即一条腿（含手爪）全程只有 **2 次**人工确认：关节开始前 1 次、手爪开始前 1 次。
 *   旧的 HOMING / START / ENERGIZE 三道门已合并成「关节确认门」一道：确认之后腿臂
 *   会连续完成 慢速回 0 位 → 上电出力，**中途不再停手**。为了让这一道确认仍然有意
 *   义，解抱闸（0x1C 电流=0，不出力）与回 0 位规划（只读反馈、不动电机）都排到确认
 *   之前，于是「当前位置已越界」这类拒绝会在人确认之前就暴露，确认提示上方紧挨着的
 *   就是即将执行的那份规划表。
 *
 * 关键设计约束（照抄源程序的现场经验，改动前务必读一遍）：
 *   - **腿臂一旦 start() 成功，就必须每 <150 ms 收到一帧 MIT 帧**（参数文档里的
 *     motor_feedback_timeout_s），否则关节进 Faulted 且不可恢复。所以本模块里所有
 *     阻塞等待（手爪往返、键盘确认、日志 IO）都套了 MotorHoldScope 或 idleTick。
 *   - **手爪动作期间腿臂不能停**：ClawController 的 stop()/seekOpen()/monitor() 都会
 *     阻塞数百毫秒到数秒，必须由后台 MotorHolder 线程以控制频率补发保持帧。
 *   - **Ctrl+C 全局生效**：等待键盘时每 5 ms 检查一次 hands::interrupted()。
 *
 * 所有权约定：
 *   - LegController 由调用方创建并持有，本模块只借用（rig.leg 是非拥有指针）。
 *   - ClawController / ClawLogger 由本模块 new 出来，但通过 unique_ptr 交回调用方，
 *     返回后仍可直接用于后续轨迹段（例如手爪日志、跑轨迹时的手爪动作）。
 *   - 失败路径上本模块会调用 leg.shutdown()（与源程序一致）；返回 exit_code != 0 时
 *     调用方不应再使用那条腿。
 *
 * 安全约定：
 *   - 本模块**会**让电机动作（解抱闸、回 0 位、上电、手爪张开与标零）。
 *   - 默认保留全部人工确认门（关节确认门 / 手爪确认门 / ZERO 门）。
 *   - BringUpOptions 里可以把每一道门单独关掉（无人值守场景），关门前请确认
 *     腿周围无人无障碍、且已用 --dry-run 看过计划。
 */

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "Data_logger/claw_logger.h"
#include "hands_motorctl_module/claw_config.h"
#include "hands_motorctl_module/claw_controller.h"
#include "joint_logger.h"
#include "joint_params.h"
#include "leg_controller.h"

namespace leg_bringup {

using legs_single::Clock;
using legs_single::JointLogger;
using legs_single::JointParams;
using legs_single::LegController;
using legs_single::LegFeedback;
using legs_single::LegParams;
using legs_single::LegTarget;

// =============================================================================
//  运行上下文
// =============================================================================
/// 一趟「一条腿 + 可选手爪」的运行上下文。字段与源程序一一对应；
/// loop_time_s / tick / claw_beat_countdown / names / print_divisor 供后续轨迹段复用。
struct Rig {
    LegController* leg = nullptr;           ///< 非拥有，调用方持有
    hands::ClawController* claw = nullptr;  ///< 非拥有，本模块 new 后交给 claw_holder
    hands::ClawLogger* claw_logger = nullptr;
    JointLogger* logger = nullptr;
    const std::vector<std::string>* names = nullptr;

    double control_hz = 200.0;
    long long print_divisor = 4;
    Clock::time_point begin{};
    Clock::time_point previous{};
    Clock::time_point next_tick{};
    long long tick = 0;
    double loop_time_s = 0.0;
    long long claw_beat_countdown = 0;

    bool leg_running = false;   ///< leg->start() 成功之后为真
    bool claw_open = false;     ///< 手爪 CAN 已打开
    bool claw_enabled = false;  ///< --no-claw 时为假
    bool gate_claw = true;      ///< 手爪确认门是否开启（clawSelfCheck ④ 读取）
    bool hold_active = false;   ///< 后台保持线程是否在跑（防嵌套起第二条）
    /// ClawBeatKeeper 正在为该手爪喂心跳。置位期间 clawFeed/clawRefresh/idleTick
    /// 都退化为空操作，避免两个线程同时驱动同一个 ClawController。
    /// 只在起线程之前 / join 之后写，线程运行期间只读。
    bool claw_hold_active = false;
    bool fatal = false;
    std::string fatal_reason;

    LegTarget held_target{};    ///< 冻结的保持目标
};

/// 记一次致命错误（只记第一次）。任意环节发现保持帧失效都应调用它。
void markFatal(Rig& rig, const std::string& reason);

// =============================================================================
//  手爪：喂心跳 / 只读刷新
// =============================================================================
/// 只喂心跳 + 收反馈，绝不发动作命令。整个程序里手爪的所有「等待」都必须用它。
void clawFeed(Rig& rig);

/// 采一小段反馈把 lastStatus/lastPosition 刷到最新（丢弃返回值）。
void clawRefresh(Rig& rig, double seconds);

// =============================================================================
//  后台腿臂保持线程
// =============================================================================
/// 以 rig.control_hz 持续下发 rig.held_target，直到析构（析构会 join）。
/// step() 失败时停止并把原因存进 error()。
class MotorHolder {
public:
    MotorHolder(Rig& rig, const LegTarget& held);
    ~MotorHolder();
    MotorHolder(const MotorHolder&) = delete;
    MotorHolder& operator=(const MotorHolder&) = delete;

    bool ok() const;
    std::string error() const;
    long long ticks() const;

private:
    void loop();

    Rig& rig_;
    LegTarget held_;
    std::thread thread_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> ok_{true};
    std::atomic<long long> ticks_{0};
    mutable std::mutex mutex_;
    std::string error_;
};

/// 只在腿臂已放行（leg->start() 成功）时才启动后台保持线程；未放行时什么都不做。
/// 嵌套构造自动退化为空操作（同一个 Rig 上始终只有一条保持线程）。
class MotorHoldScope {
public:
    explicit MotorHoldScope(Rig& rig);
    ~MotorHoldScope();
    MotorHoldScope(const MotorHoldScope&) = delete;
    MotorHoldScope& operator=(const MotorHoldScope&) = delete;

    bool ok() const;
    std::string error() const;
    long long ticks() const;
    /// 本 Scope 是否真的起了线程。嵌套调用时为假，此时 ticks() 恒为 0。
    bool owns() const;

private:
    Rig& rig_;
    std::unique_ptr<MotorHolder> holder_;
    bool owns_ = false;
};

// =============================================================================
//  后台手爪心跳线程
// =============================================================================
/// 已自检完成、暂时没有主线程调用的手爪：在「手爪 A 自检完成 → 手爪 B 自检完成」
/// 之间可能隔几分钟，中间没人喂心跳，这个类就是那段时间的后台补心跳线程
/// （周期 kHeartbeatSeconds/2 = 100 ms）。
///
/// 注意固件的看门狗口径（App/Src/claw_control.c:957）：
///   (claw_state == CLAW_STATE_MOVING || grip_active) && 超 CLAW_COMMAND_WATCHDOG_MS(500)
/// 才 latch_fault。自检后停在 CLAW_STATE_IDLE，严格按代码即使长时间不发命令也
/// 不会锁 0x80。所以这个类不是「不做就一定炸」的必需品，而是保守兜底：
///   - 真机现场经验上「无人管的手爪」状态不可控；
///   - 轨迹段进入 grip（grip_active 为真）后看门狗才真正生效，主线程若被长时间
///     阻塞，后台心跳仍然能顶住。
///
/// 与 MotorHolder 对称，只是它不管腿臂、只管手爪：
///   - 只在 rig.claw != nullptr && rig.claw_open 时真的起线程；
///   - 线程体只调 settle()（内部 pump → heartbeat），绝不发动作命令，
///     也绝不碰 ClawController 的 abort 语义（settle 自带 AbortShield）；
///   - 线程运行期间 rig.claw_hold_active 为真，clawFeed/clawRefresh/idleTick
///     会自动跳过这个手爪，防止两个线程同时驱动同一个 ClawController。
///
/// 生命周期：必须在调用任何其它会驱动该手爪的阻塞函数（stopClawHeld、手爪动作、
/// 轨迹段）之前先析构（析构会 join 线程并清标志）。
class ClawBeatKeeper {
public:
    explicit ClawBeatKeeper(Rig& rig);
    ~ClawBeatKeeper();
    ClawBeatKeeper(const ClawBeatKeeper&) = delete;
    ClawBeatKeeper& operator=(const ClawBeatKeeper&) = delete;

    /// 本对象是否真的起了线程（手爪未打开时为假）。
    bool owns() const;
    /// 已发的命令轮数（每轮至少一次心跳）。
    long long beats() const;

private:
    void loop();

    Rig& rig_;
    std::thread thread_;
    std::atomic<bool> stop_{false};
    std::atomic<long long> beats_{0};
    bool owns_ = false;
};

/// 纯观察性等待：腿臂已放行时必须同时发保持帧。
void clawRefreshHeld(Rig& rig, double seconds);

/// 停机收尾：ClawController::stop() 内部最长等 1.5 s，必须套保持帧。
void stopClawHeld(Rig& rig);

// =============================================================================
//  键盘等待（等待期间持续喂保持帧与手爪心跳）
// =============================================================================
enum class LineState { Ok, Eof, Interrupted };

/// 待命时的一拍：腿臂保持一帧 + 手爪喂一次心跳。
void idleTick(Rig& rig, bool* leg_fault_reported);

/// 读一行。等待期间每 5 ms 调一次 on_tick。
LineState waitLine(const std::function<void()>& on_tick, const std::string& prompt,
                   std::string* out);

/// 危险动作前的就地确认：读一行，不区分大小写地比对 expected。
bool waitGate(Rig& rig, const char* expected, const char* prompt);

/// 只认 y / Y / yes / YES。
bool confirmNow(Rig& rig, const char* what);

// =============================================================================
//  打印
// =============================================================================
void printJointStates(const LegParams& params, const LegFeedback& feedback);
/// 回 0 位前的体检表：每个关节「现在在哪、要转多少度、方向哪边」。
void printHomingPlan(const LegController& leg);
void printClawStatus(const Rig& rig);
void printCanChecklist(const std::string& channel);
void printClearFaultHints();
/// 读全部合法参数组合并打印占空比一览（调试用，clawSelfCheck 内部调用）。
void printReadableParams(Rig& rig);

/// 按「通道 / 基地址 / profile group」拼出一份手爪配置。
/// forGroup(5..12) 会静默返回 group 1 的副本，这里统一补回 profile_group。
hands::ClawConfig makeClawConfig(const std::string& can, int base_id, int group);

// =============================================================================
//  手爪自检（7 步：通讯 / 清故障 / 读参数 / 确认 / SEEK_OPEN / SET_ZERO / 完成）
// =============================================================================
/// 返回 false 表示自检失败或被人工取消；rig.fatal 表示腿臂保持帧失效。
bool clawSelfCheck(Rig& rig);

// =============================================================================
//  开机自检主流程
// =============================================================================
struct BringUpOptions {
    // ── 腿臂 ────────────────────────────────────────────────────────────
    bool enable_probe = true;  ///< 通道基线探针（对应 --no-probe 的反面）
    bool skip_unlock = false;  ///< 跳过 0x1C 解抱闸（对照实验用）
    /// 跳过「回 0 位」：解抱闸后直接按**当前实测位姿**上电出力，不做 returnToZero。
    /// 用于机器人在非零位起机的场景（例如 B1 已在 180°、要跑一条从当前位姿开始的轨迹）。
    /// 开启后 [3/5] 整段跳过，[4/5] 的「期望起点」取 energize 前的实测反馈。
    bool skip_homing = false;
    bool zero_encoder = false; ///< 是否在开头请求重标编码器零点
    double control_hz = 200.0; ///< 保持帧频率，必须与参数文档 control_hz 一致

    // ── 人工确认门（默认全开）──────────────────────────────────────────
    bool gate_zero = true;   ///< ZERO 门：重标编码器零点（仅 --zero-encoder 时出现）
    bool gate_joint = true;  ///< 关节确认门：取代 HOMING/START/ENERGIZE，确认后连续回 0 位并出力
    bool gate_claw = true;   ///< 手爪确认门：张开到机械限位并标零

    // ── 手爪 ────────────────────────────────────────────────────────────
    bool claw_enabled = true;
    std::string claw_can = "can0";
    int claw_base_id = 11;
    int claw_group = 1;
    bool print_claw_config = true; ///< 打印「手爪配置」段（CAN/基地址/profile/心跳）
};

struct BringUpResult {
    int exit_code = 0;   ///< 0 成功；1 硬件/流程失败；2 人工取消或 Ctrl+C
    std::string message; ///< 失败原因（成功时为空）
    bool interrupted = false;
    bool fatal = false;
    bool claw_open = false;          ///< 返回时手爪 CAN 是否仍打开（成功时恒为真）
    hands::ClawConfig claw_config{}; ///< 生效的手爪配置，供调用方建 ClawLogger
};

/**
 * 跑完一整趟开机自检 + 回 0 位 + 上电放行（+ 手爪自检）。
 *
 * @param rig               调用方建好的上下文，rig.leg 必须已指向一台
 *                          `new LegController(params)` 得到的对象（此时尚未 selfCheck）。
 *                          rig.names / logger 可为空。
 * @param params            rig.leg 对应的参数（用于打印姿态、清错留痕、供电诊断）。
 * @param claw_holder       非空时，内部 new 出来的 ClawController 会移交给它；
 *                          传 nullptr 等价于 --no-claw。可为 nullptr。
 * @param claw_logger_holder 非空时，手爪 CSV logger 会移交给它（本流程不创建，
 *                          仅为保持接口统一；调用方可在返回后自行创建）。
 * @param options           同上。
 * @return exit_code==0 表示腿臂已 Running、手爪（若有）已打开并通过自检，
 *         调用方可以接着跑轨迹。其它情况调用方应直接返回 exit_code。
 */
BringUpResult runBringUp(Rig& rig, const LegParams& params,
                         std::unique_ptr<hands::ClawController>* claw_holder,
                         std::unique_ptr<hands::ClawLogger>* claw_logger_holder,
                         const BringUpOptions& options);

} // namespace leg_bringup

#endif // LEGS_SINGLE_LEG_BRINGUP_H