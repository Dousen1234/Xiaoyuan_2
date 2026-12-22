// =============================================================================
//  leg_bringup.cpp  ——  单腿「开机自检 + 回 0 位 + 上电放行（+ 手爪自检）」
//
//  代码来源：tools/leg/legs_single_claw_main.cpp 的 main() 启动段落与其依赖的
//  十几个辅助函数，逐字搬迁并包进 namespace leg_bringup。除了把 `return N`
//  改写成「填 BringUpResult 后 return」之外，打印文案、时序、门控逻辑全部保持原样，
//  以免真机行为出现未经验证的偏移。
//
//  ★ 时序铁律：腿臂 start() 成功后必须每 <150 ms 收到一帧 MIT 帧，
//    否则关节进 Faulted 且不可恢复。所有阻塞段都必须套 MotorHoldScope / idleTick。
// =============================================================================
#include "leg_bringup.h"

#include <algorithm>
#include <array>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <iostream>
#include <poll.h>
#include <unistd.h>

#include "hands2can/claw_codec.h"
#include "hands_motorctl_module/position_ctrl_logic.h"
#include "tools/cli_common.h"
#include "tools/time_util.h"

namespace leg_bringup {

namespace {

namespace cli = hands::cli;
namespace pc = posctrl;
namespace proto = hands2can;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kControlPeriodS = 0.005;

std::string upperCase(std::string text) {
    for (char& ch : text)
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    return text;
}

} // namespace

// =============================================================================
//  姿态 / 回 0 位规划打印
// =============================================================================
void printJointStates(const LegParams& params, const LegFeedback& feedback) {
    for (const JointParams& joint : params.joints) {
        const unsigned slot = joint.joint_slot;
        if (slot < 1 || slot > 4)
            continue;
        const legs_single::JointFeedback& fb = feedback.joints[slot - 1];
        std::printf("  %-3s 位置 %+9.5f rad（%+8.3f deg）  速度 %+8.4f rad/s"
                    "  电机电流 %+7.4f A  反馈 %s\n",
                    joint.name.c_str(), fb.position_rad, fb.position_rad * kRadToDeg,
                    fb.velocity_rad_s, fb.motor_current_a, fb.valid ? "有效" : "无效");
    }
}

/// 回 0 位前的体检表：把每个关节「现在在哪、要转多少度、方向哪边」列清楚，
/// 让人在敲 START 之前能肉眼确认方向没搞反 —— 这是本流程唯一由人把关的方向检查。
void printHomingPlan(const LegController& leg) {
    const LegFeedback snapshot = leg.snapshot();
    const LegParams& params = leg.params();
    std::printf("  关节   当前位置        目标   需转动        预计时长\n");
    for (const JointParams& joint : params.joints) {
        const unsigned slot = joint.joint_slot;
        if (slot < 1 || slot > 4)
            continue;
        const legs_single::JointController* controller = leg.joint(slot);
        if (!controller)
            continue;
        const double current_deg = snapshot.joints[slot - 1].position_rad * kRadToDeg;
        const double delta_deg = -current_deg;
        std::printf("  %-3s  %+9.3f deg  %+6.1f deg  %+9.3f deg（%s）  %6.2f s\n",
                    joint.name.c_str(), current_deg, 0.0, delta_deg,
                    delta_deg >= 0.0 ? "正向" : "反向", controller->homingDuration());
    }
    std::printf("  本腿统一时间轴 %.2f s（取最慢的关节），速度上限 %.1f deg/s\n",
                leg.homingDuration(), params.joints.front().homing_velocity_deg_per_s);
}

// =============================================================================
//  致命错误 / 手爪喂心跳
// =============================================================================
void markFatal(Rig& rig, const std::string& reason) {
    if (!rig.fatal) {
        rig.fatal = true;
        rig.fatal_reason = reason;
        cli::note("★ %s", reason.c_str());
    }
}

/// 只喂心跳 + 收反馈，绝不发动作命令。整个程序里手爪的所有「等待」都必须用它。
void clawFeed(Rig& rig) {
    if (rig.claw == nullptr || !rig.claw_open)
        return;
    // 已有后台 ClawBeatKeeper 在驱动这个手爪：两个线程同时进 ClawController
    // 会把 next_beat_s_ / last_*_ 踩坏，这里必须让位。
    if (rig.claw_hold_active)
        return;
    try {
        rig.claw->settle(0.001);
    } catch (const std::exception&) {
        // 中断异常交给外层循环判断；这里只保证心跳不中断
    }
}

/// 采一小段反馈把 lastStatus/lastPosition 刷到最新（丢弃返回值）。
void clawRefresh(Rig& rig, double seconds) {
    if (rig.claw == nullptr || !rig.claw_open)
        return;
    if (rig.claw_hold_active)
        return;
    try {
        std::string ignored;
        rig.claw->monitor(seconds, rig.claw_logger, &ignored);
    } catch (const std::exception&) {
    }
}

// =============================================================================
//  后台腿臂保持线程：手爪阻塞动作期间以控制频率下发 MIT 帧
// =============================================================================
MotorHolder::MotorHolder(Rig& rig, const LegTarget& held) : rig_(rig), held_(held) {
    thread_ = std::thread([this] { loop(); });
}

MotorHolder::~MotorHolder() {
    stop_.store(true);
    if (thread_.joinable())
        thread_.join();
}

bool MotorHolder::ok() const { return ok_.load(); }

std::string MotorHolder::error() const {
    std::lock_guard<std::mutex> lk(mutex_);
    return error_;
}

long long MotorHolder::ticks() const { return ticks_.load(); }

void MotorHolder::loop() {
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / rig_.control_hz));
    auto next = Clock::now();
    while (!stop_.load()) {
        LegFeedback feedback;
        legs_single::LegTelemetry telemetry;
        if (!rig_.leg->step(held_, 1.0 / rig_.control_hz, &feedback, &telemetry)) {
            std::string reason;
            rig_.leg->faulted(&reason);
            {
                std::lock_guard<std::mutex> lk(mutex_);
                error_ = reason.empty() ? "leg->step 失败（原因未知）" : reason;
            }
            ok_.store(false);
            return;
        }
        if (rig_.logger != nullptr) {
            std::vector<legs_single::JointLogRow> rows(4);
            for (unsigned slot = 1; slot <= 4; ++slot) {
                const std::size_t index = slot - 1;
                rows[index].target_position_rad = held_.at(slot).position_rad;
                rows[index].actual_position_rad = feedback.at(slot).position_rad;
                rows[index].actual_motor_position_rad = feedback.at(slot).motor_position_rad;
                rows[index].actual_velocity_rad_s = feedback.at(slot).velocity_rad_s;
                rows[index].safe_motor_torque_nm = telemetry.at(slot).safe_motor_torque_nm;
            }
            const double t = std::chrono::duration<double>(Clock::now() - rig_.begin).count();
            rig_.logger->update(t, rows);
        }
        ticks_.fetch_add(1);
        next += period;
        std::this_thread::sleep_until(next);
        const auto now = Clock::now();
        if (next + period * 5 < now) // 落后 5 拍就重新对齐，不补发
            next = now;
    }
}

/// 只在腿臂已放行（leg->start() 成功）时才启动后台保持线程。
/// 未放行时 JointController::step() 会直接返回 false，起线程只会误报故障。
MotorHoldScope::MotorHoldScope(Rig& rig) : rig_(rig) {
    if (rig.leg_running && !rig.hold_active) {
        holder_ = std::make_unique<MotorHolder>(rig, rig.held_target);
        rig.hold_active = true;
        owns_ = true;
    }
}

MotorHoldScope::~MotorHoldScope() {
    // 先让后台线程 join 退出，再清标志。顺序反过来的话，在「标志已清、线程还在跑」
    // 的窗口里新建一个 Scope 会误判成「没人持有」而再起第二条线程，帧率翻倍。
    holder_.reset();
    if (owns_)
        rig_.hold_active = false;
}

bool MotorHoldScope::ok() const { return holder_ ? holder_->ok() : true; }

std::string MotorHoldScope::error() const {
    return holder_ ? holder_->error() : std::string();
}

long long MotorHoldScope::ticks() const { return holder_ ? holder_->ticks() : 0; }

bool MotorHoldScope::owns() const { return owns_; }

// =============================================================================
//  后台手爪心跳线程
// =============================================================================
ClawBeatKeeper::ClawBeatKeeper(Rig& rig) : rig_(rig) {
    if (rig_.claw == nullptr || !rig_.claw_open || rig_.claw_hold_active)
        return;
    rig_.claw_hold_active = true;
    owns_ = true;
    thread_ = std::thread([this] { loop(); });
}

ClawBeatKeeper::~ClawBeatKeeper() {
    stop_.store(true);
    if (thread_.joinable())
        thread_.join();
    // 先 join 再清标志：顺序反了会让 clawFeed 在「标志已清、线程还在跑」的
    // 窗口里重新驱动同一个手爪。
    if (owns_)
        rig_.claw_hold_active = false;
}

bool ClawBeatKeeper::owns() const { return owns_; }

long long ClawBeatKeeper::beats() const { return beats_.load(); }

void ClawBeatKeeper::loop() {
    // 一拍 = config().heartbeat_s 的一半（= 100 ms）。settle() 内部就是 pump()：
    // 它按 next_beat_s_ 到点发心跳、顺手把反馈帧收干净，所以 heartbeat_s 本身
    // 已经是固件 500 ms 看门狗的安全值，再对半是留余量（最坏 200 ms 一次心跳）。
    // pump() 里的 receive() 带超时阻塞在内核里，不是忙等。
    const double period_s = std::max(0.02, rig_.claw->config().heartbeat_s * 0.5);
    const auto period =
        std::chrono::duration_cast<Clock::duration>(std::chrono::duration<double>(period_s));
    while (!stop_.load()) {
        const auto before = Clock::now();
        try {
            // settle() 自带 AbortShield，不会偷走主线程的 abort 语义。
            rig_.claw->settle(period_s);
            beats_.fetch_add(1);
        } catch (const std::exception&) {
            // 手爪掉线 / Ctrl+C 都不在这里刷屏：
            // 轨迹段会重新检查 lastStatus()，中断由主线程负责收尾。
        }
        // settle() 抛异常时不到一拍就返回了，这里补齐。
        // 没有这句的话 Ctrl+C 之后（interrupted() 恒为真，settle 每拍立刻抛）
        // 整个线程会变成 100% CPU 空转，直到主线程来析构它。
        if (Clock::now() - before < period)
            std::this_thread::sleep_until(before + period);
    }
}

/// 纯观察性等待：腿臂已放行时必须同时发保持帧，否则刷新的这几百毫秒里
/// 位置环没有任何指令，力矩会掉。
void clawRefreshHeld(Rig& rig, double seconds) {
    MotorHoldScope holder(rig);
    clawRefresh(rig, seconds);
    if (!holder.ok())
        markFatal(rig, "手爪刷新期间腿臂保持失败：" + holder.error());
}

/// 停机收尾：ClawController::stop() 内部 waitStatus 最长等 1.5 s，
/// 腿臂已放行时同样会撞上 150 ms 的电机反馈超时，所以必须套保持帧。
/// 收尾阶段不再关心保持线程的成败（反正马上就要 shutdown 腿臂），
/// 只把失败原因打到 stderr 方便排查。
void stopClawHeld(Rig& rig) {
    if (rig.claw_hold_active) {
        // 时序错了：ClawBeatKeeper 还在跑。两个线程同时驱动同一个
        // ClawController 会把 next_beat_s_ / last_*_ 踩坏，而这里发的又是
        // 保命 STOP 命令。宁可不发也不要发出撕裂的帧。
        std::fprintf(stderr,
                     "★ 收尾停手爪被跳过：该手爪还有心跳线程在跑，"
                     "请先析构 ClawBeatKeeper 再调用 stopClawHeld()\n");
        return;
    }
    std::string ignored;
    MotorHoldScope holder(rig);
    try {
        rig.claw->stop(&ignored);
    } catch (const std::exception&) {
    }
    if (!holder.ok()) {
        std::fprintf(stderr, "收尾停手爪期间腿臂保持失败：%s\n", holder.error().c_str());
    }
}

// =============================================================================
//  键盘等待
// =============================================================================
namespace {

bool readLine(std::string* out) {
    char buf[512];
    if (std::fgets(buf, sizeof(buf), stdin) == nullptr)
        return false;
    std::string s(buf);
    while (!s.empty() && (s.back() == '\n' || s.back() == '\r'))
        s.pop_back();
    const std::size_t b = s.find_first_not_of(" \t");
    if (b == std::string::npos) {
        s.clear();
    } else {
        const std::size_t e = s.find_last_not_of(" \t");
        s = s.substr(b, e - b + 1);
    }
    *out = s;
    return true;
}

} // namespace

/// 待命时的一拍：腿臂保持一帧 + 手爪喂一次心跳。
void idleTick(Rig& rig, bool* leg_fault_reported) {
    // hold_active 时后台线程已在控制频率发保持帧，主线程只管手爪心跳
    if (rig.leg_running && !rig.hold_active) {
        LegFeedback feedback;
        legs_single::LegTelemetry telemetry;
        if (!rig.leg->step(rig.held_target, kControlPeriodS, &feedback, &telemetry)) {
            std::string reason;
            rig.leg->faulted(&reason);
            if (leg_fault_reported != nullptr && !*leg_fault_reported) {
                *leg_fault_reported = true;
                cli::note("★ 待命保持失败：%s", reason.c_str());
            }
            rig.leg_running = false;
            markFatal(rig, "待命期间腿臂保持失败：" + reason);
        }
    }
    clawFeed(rig);
}

/// 读一行。等待期间每 5 ms 喂一次腿臂保持帧与手爪心跳。
LineState waitLine(const std::function<void()>& on_tick, const std::string& prompt,
                   std::string* out) {
    std::printf("%s", prompt.c_str());
    std::fflush(stdout);
    while (!hands::interrupted()) {
        struct pollfd pfd {};
        pfd.fd = STDIN_FILENO;
        pfd.events = POLLIN;
        const int rc = ::poll(&pfd, 1, 5);
        if (rc < 0) {
            if (errno == EINTR)
                continue;
            return LineState::Eof;
        }
        if (rc == 0) {
            if (on_tick)
                on_tick();
            continue;
        }
        return readLine(out) ? LineState::Ok : LineState::Eof;
    }
    return LineState::Interrupted;
}

/// 危险动作前的就地确认：只认指定关键字（不区分大小写）。
bool waitGate(Rig& rig, const char* expected, const char* prompt) {
    bool dummy = false;
    std::string line;
    const LineState ls = waitLine([&] { idleTick(rig, &dummy); }, prompt, &line);
    if (ls != LineState::Ok) {
        std::printf("\n");
        return false;
    }
    return upperCase(line) == expected;
}

/// 只认 y / Y / yes / YES。
bool confirmNow(Rig& rig, const char* what) {
    bool dummy = false;
    std::string line;
    const LineState ls =
        waitLine([&] { idleTick(rig, &dummy); },
                 proto::sfmt("  ⚠ 即将%s。输入 y 回车执行，其它任何输入都取消: ", what), &line);
    if (ls != LineState::Ok) {
        std::printf("\n");
        return false;
    }
    return line == "y" || line == "Y" || line == "yes" || line == "YES";
}

// =============================================================================
//  手爪状态打印
// =============================================================================
void printClawStatus(const Rig& rig) {
    if (rig.claw == nullptr || !rig.claw_open) {
        cli::note("手爪状态   : （未打开）");
        return;
    }
    const auto* st = rig.claw->lastStatus();
    if (st == nullptr) {
        cli::note("手爪状态   : （还没收到状态帧）");
    } else {
        cli::note("手爪状态   : %s  故障位 0x%02X（%s）  上条结果 %s  到位 %s",
                  proto::state_name(st->state), st->fault_mask,
                  proto::fault_text(st->fault_mask).c_str(), proto::result_name(st->result),
                  st->target_reached ? "是" : "否");
        cli::note("             同步误差 %.2f°  命令年龄 %d ms", st->sync_error_deg,
                  st->command_age_ms);
    }
    const auto* pos = rig.claw->lastPosition();
    if (pos == nullptr) {
        cli::note("手爪角度   : （没收到位置帧）");
    } else {
        std::printf("  手爪角度   : M1 %.2f°%s  M2 %.2f°%s  M3 %.2f°%s\n", pos->angles_deg[0],
                    pc::position_saturated(pos->angles_deg[0]) ? "(饱和)" : "",
                    pos->angles_deg[1],
                    pc::position_saturated(pos->angles_deg[1]) ? "(饱和)" : "",
                    pos->angles_deg[2],
                    pc::position_saturated(pos->angles_deg[2]) ? "(饱和)" : "");
    }
    const auto* dg = rig.claw->lastDiagnostic();
    if (dg != nullptr) {
        std::printf("  手爪占空比 : M1 %4d‰  M2 %4d‰  M3 %4d‰\n", dg->duty_permille[0],
                    dg->duty_permille[1], dg->duty_permille[2]);
    }
}

void printCanChecklist(const std::string& channel) {
    cli::note("排查清单：");
    cli::note("  1) 由你自己执行确认总线是否已配置并 up：");
    cli::note("     sudo ip link set %s type can bitrate 1000000", channel.c_str());
    cli::note("     sudo ip link set %s up", channel.c_str());
    cli::note("     ip -details link show %s", channel.c_str());
    cli::note("  2) 120Ω 终端电阻只应装在总线两端，不能每块板都装");
    cli::note("  3) 手爪驱动板是否上电、板载 LED 是否在闪");
    cli::note("  4) 手爪基地址是否正确（当前见 --claw-base-id）");
}

void printClearFaultHints() {
    cli::note("排查清单：");
    cli::note("  1) CAN 是否真的通（本程序前面已收到状态帧，说明基本通）");
    cli::note("  2) 只接了部分电机时，悬空通道霍尔读成 0x07 会让固件回 result=FAULT");
    cli::note("  3) 检查电机线 / 霍尔线是否插紧，尤其刚拆装过的通道");
    cli::note("  4) 清不掉故障时不要强行发动作命令");
}

// =============================================================================
//  手爪参数读取
// =============================================================================
namespace {

struct ParamMeta {
    uint8_t id;
    const char* name;
    const char* unit;
    int min_v;
    int max_v;
};

const ParamMeta kParamMeta[] = {
    {1, "kp（比例）", "x10", 0, 500},
    {2, "ki（积分）", "x10", 0, 500},
    {3, "kd（微分）", "x10", 0, 500},
    {4, "integral_limit", "", 0, 700},
    {5, "minimum PWM", "‰", 0, 1000},
    {6, "maximum PWM", "‰", 1, 1000},
    {7, "startup PWM", "‰", 0, 1000},
    {8, "startup_counts", "counts", 1, 100},
    {9, "startup_ms", "ms", 10, 800},
    {10, "global_seek PWM", "‰", 0, 1000},
    {11, "seek_stall_ms", "ms", 100, 2000},
    {12, "seek_timeout_ms", "ms", 2500, 15000},
    {13, "profile_group（只读）", "", 1, 12},
    {14, "grip PWM", "‰", 0, 1000},
    {15, "grip_stall_ms", "ms", 100, 2000},
    {16, "grip_timeout_ms", "ms", 2500, 15000},
    {17, "seek PWM", "‰", 0, 1000},
    {18, "hold PWM", "‰", 0, 1000},
};

const ParamMeta* metaOf(uint8_t id) {
    for (const ParamMeta& meta : kParamMeta) {
        if (meta.id == id)
            return &meta;
    }
    return nullptr;
}

void printDutyRow(const char* label, int v1, int v2, int v3) {
    std::printf("  %-20s", label);
    const int values[3] = {v1, v2, v3};
    for (int i = 0; i < 3; ++i) {
        if (values[i] < 0)
            std::printf(" %8s", "—");
        else
            std::printf(" %8d", values[i]);
    }
    std::printf("\n");
}

} // namespace

/// 读全部合法参数组合。固件 parameter_read() 有配对规则：
///   ch=0 只认 id 10/11/12/13/15/16；ch=1..3 只认 id 1..9/14/17/18。
/// 错配组合固件回 result=INVALID，所以这里只发合法组合。
void printReadableParams(Rig& rig) {
    cli::section("手爪电机参数读取（只发固件支持的合法组合）");
    if (rig.claw == nullptr || !rig.claw_open) {
        cli::note("手爪未打开，跳过。");
        return;
    }
    const uint8_t kGlobalIds[] = {10, 11, 12, 13, 15, 16};
    const uint8_t kPerMotorIds[] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 14, 17, 18};
    int global_ok = 0;
    int global_total = 0;
    int per_ok = 0;
    int per_total = 0;
    std::string global_failed;
    std::string per_failed;

    MotorHoldScope hold_guard(rig);
    int16_t seek_global = -1;
    int16_t seek_pwm[3] = {-1, -1, -1};
    int16_t grip_pwm[3] = {-1, -1, -1};
    int16_t hold_pwm[3] = {-1, -1, -1};

    std::printf("\n[1] 全局参数：channel=0（三路共用同一个值）\n");
    std::printf("%-4s %-26s %-8s %10s\n", "ID", "参数", "单位", "值");
    cli::rule();
    for (uint8_t id : kGlobalIds) {
        ++global_total;
        int16_t v = 0;
        std::string err;
        bool ok = false;
        try {
            ok = rig.claw->paramGet(id, 0, &v, &err);
        } catch (const std::exception& ex) {
            err = ex.what();
        }
        const ParamMeta* meta = metaOf(id);
        std::printf("%-4u %-26s %-8s", id, meta ? meta->name : "?", meta ? meta->unit : "?");
        if (ok) {
            ++global_ok;
            const bool out = meta != nullptr && (v < meta->min_v || v > meta->max_v);
            std::printf(" %9d%s\n", static_cast<int>(v), out ? "!" : " ");
            if (id == 10)
                seek_global = v;
        } else {
            std::printf(" %10s\n", "—");
            if (!global_failed.empty())
                global_failed += ", ";
            global_failed += std::to_string(static_cast<unsigned>(id));
        }
        clawFeed(rig);
    }
    cli::rule();

    std::printf("\n[2] 单路参数：channel=1..3（M1/M2/M3 三列）\n");
    std::printf("%-4s %-26s %-8s %10s %10s %10s\n", "ID", "参数", "单位", "M1", "M2", "M3");
    cli::rule();
    for (uint8_t id : kPerMotorIds) {
        const ParamMeta* meta = metaOf(id);
        std::printf("%-4u %-26s %-8s", id, meta ? meta->name : "?", meta ? meta->unit : "?");
        for (int ch = 1; ch <= 3; ++ch) {
            ++per_total;
            int16_t v = 0;
            std::string err;
            bool ok = false;
            try {
                ok = rig.claw->paramGet(id, ch, &v, &err);
            } catch (const std::exception& ex) {
                err = ex.what();
            }
            if (ok) {
                ++per_ok;
                const bool out = meta != nullptr && (v < meta->min_v || v > meta->max_v);
                std::printf(" %9d%s", static_cast<int>(v), out ? "!" : " ");
                if (id == 17)
                    seek_pwm[ch - 1] = v;
                else if (id == 14)
                    grip_pwm[ch - 1] = v;
                else if (id == 18)
                    hold_pwm[ch - 1] = v;
            } else {
                std::printf(" %10s", "—");
                if (!per_failed.empty())
                    per_failed += ", ";
                per_failed += "id=" + std::to_string(static_cast<unsigned>(id)) +
                              " ch=" + std::to_string(ch);
            }
            clawFeed(rig);
        }
        std::printf("\n");
    }
    cli::rule();
    std::printf("  「!」= 超出建议区间（固件可能仍接受，但行为不一定符合预期）\n\n");

    std::printf("[3] 占空比一览（‰，1000‰ = 满占空）\n");
    std::printf("  %-20s %8s %8s %8s\n", "purpose", "M1", "M2", "M3");
    cli::rule();
    printDutyRow("seek_global(id=10)", seek_global, seek_global, seek_global);
    printDutyRow("seek_pwm(id=17)", seek_pwm[0], seek_pwm[1], seek_pwm[2]);
    printDutyRow("grip_pwm(id=14)", grip_pwm[0], grip_pwm[1], grip_pwm[2]);
    printDutyRow("hold_pwm(id=18)", hold_pwm[0], hold_pwm[1], hold_pwm[2]);
    cli::rule();
    cli::note("seek_pwm  : SEEK_OPEN 每路的驱动占空比");
    cli::note("grip_pwm  : GRIP 每路的驱动占空比（未触发 startup 时）");
    cli::note("hold_pwm  : 夹到位后保压用的占空比");
    cli::note("★ 这些都是固件 RAM 里的值，掉电恢复默认；改它们不需要重新烧录。");
    std::printf("\n  可读性：全局 %d/%d 项，单路 %d/%d 格（合计 %d/%d 格）\n", global_ok,
                global_total, per_ok, per_total, global_ok + per_ok, global_total + per_total);
    if (!global_failed.empty())
        cli::note("全局读失败 id：%s", global_failed.c_str());
    if (!per_failed.empty())
        cli::note("单路读失败：%s", per_failed.c_str());
    if (!hold_guard.ok())
        markFatal(rig, "读手爪参数期间腿臂保持失败：" + hold_guard.error());
}

// =============================================================================
//  手爪配置拼装
// =============================================================================
hands::ClawConfig makeClawConfig(const std::string& can, int base_id, int group) {
    hands::ClawConfig cfg = hands::ClawConfig::forGroup(group);
    cfg.can_channel = can;
    cfg.base_id = static_cast<uint16_t>(base_id);
    // forGroup(5..12) 会静默返回 group1 的整份副本，这里显式再赋一次
    cfg.profile_group = group;
    return cfg;
}

// =============================================================================
//  手爪开机自检（与 leg_claw_cycle 的 7 段流程一致）
// =============================================================================
bool clawSelfCheck(Rig& rig) {
    cli::section("手爪开机自检");
    const hands::ClawConfig& cfg = rig.claw->config();
    std::string err;

    // 自检里全是阻塞往返：clearFault(1.0 s)、stop(1.5 s)、settle(0.35 s)、
    // seekOpen(~6 s)、setZero(内含 settle 0.5 s)、waitLine(无限等待)……
    // 腿臂电机的 motor_feedback_timeout_s 只有 150 ms，这些区间一旦不发 MIT 帧，
    // 关节就会被判「电机反馈超时」进入 Faulted，而 JointController::step() 在
    // Faulted 之后永远返回 false —— 不可恢复，只能重启程序。
    // 所以在函数入口就起常驻保持线程，一次覆盖全流程；内部各处的
    // MotorHoldScope 看到 hold_active 已为真会自动退化成空操作，不会重复起线程。
    MotorHoldScope selfcheck_holder(rig);
    auto noteHoldError = [&](const char* label) {
        if (!selfcheck_holder.ok())
            markFatal(rig, std::string(label) + "期间腿臂保持失败：" + selfcheck_holder.error());
    };

    // ---- ① 通讯检查 ----
    cli::note("① 通讯检查（0.6s 内应收到状态帧）...");
    clawRefreshHeld(rig, 0.6);
    if (rig.fatal)
        return false;
    if (rig.claw->lastStatus() == nullptr) {
        cli::note("✗ %.1fs 内没收到任何状态帧 → 通讯不通", 0.6);
        printCanChecklist(cfg.can_channel);
        return false;
    }
    cli::note("✓ 已收到状态帧，通讯正常");
    printClawStatus(rig);

    // ---- ② 清除错误码 ----
    cli::note("② 发送清除错误码（0x03），最多重试 3 次 ...");
    bool cleared = false;
    for (int attempt = 1; attempt <= 3; ++attempt) {
        std::string e;
        bool ret = false;
        try {
            ret = rig.claw->clearFault(&e);
        } catch (const std::exception& ex) {
            e = ex.what();
        }
        if (ret) {
            cleared = true;
            cli::note("✓ 第 %d 次清故障成功", attempt);
            break;
        }
        cli::note("  第 %d 次清故障失败：%s", attempt, e.c_str());
        clawRefreshHeld(rig, 0.4);
        clawFeed(rig);
        if (rig.fatal)
            return false;
    }
    if (!cleared) {
        cli::note("✗ 3 次都没清掉故障");
        printClearFaultHints();
    }

    // ---- ③ 读取电机参数 ----
    cli::note("③ 读取手爪电机参数（占空比等）...");
    printReadableParams(rig);
    if (rig.fatal)
        return false;
    if (!cleared) {
        cli::note("✗ 故障没清掉，自检中止（不会发任何动作命令）");
        return false;
    }

    // ---- ④ 键盘确认 ----
    if (rig.gate_claw) {
        cli::note("④ 需要键盘确认后才会让三指张开（并把这个位置标为 0°）");
        if (!confirmNow(rig, "让三指张开到机械限位并在此标零")) {
            cli::note("已取消手爪自检。");
            return false;
        }
    } else {
        cli::note("④ 手爪确认门已关闭（gate_claw=false），直接张开并标零");
    }
    if (rig.fatal)
        return false;

    // ---- ⑤ SEEK_OPEN ----
    cli::note("⑤ SEEK_OPEN（0x0A，三路同帧同步）...");
    double claw_dt = 0.0;
    bool open_ok = false;
    {
        std::string e;
        try {
            std::string ignored;
            rig.claw->stop(&ignored);
            rig.claw->settle(cfg.direction_settle_s);
        } catch (const std::exception& ex) {
            e = ex.what();
        }
        const double wait_s = cfg.seek_timeout_ms / 1000.0 + 1.0;
        const auto t0 = Clock::now();
        if (e.empty()) {
            try {
                open_ok = rig.claw->seekOpen(pc::kAllMotorMask, true, &e, wait_s);
            } catch (const std::exception& ex) {
                open_ok = false;
                e = ex.what();
            }
            noteHoldError("张开");
            cli::note("  张开期间腿臂保持帧 %lld 帧（自检全程累计）", selfcheck_holder.ticks());
        }
        claw_dt = std::chrono::duration<double>(Clock::now() - t0).count();
        err = e; // 失败原因带出去，下面的「张开失败」提示才有内容
        if (rig.fatal)
            return false;

        // 命令在 0.3s 内就被拒绝 → 大概率是残留故障，清一次再试
        if (!open_ok && claw_dt < 0.3) {
            cli::note("  SEEK_OPEN 在 %.2fs 就被拒绝 → 命令没被接受（%s），清故障重试一次",
                      claw_dt, e.c_str());
            clawRefreshHeld(rig, 0.2);
            if (rig.fatal)
                return false;
            std::string e2;
            try {
                rig.claw->clearFault(&e2);
                rig.claw->stop(&e2);
                rig.claw->settle(cfg.direction_settle_s);
            } catch (const std::exception& ex) {
                e2 = ex.what();
            }
            e.clear();
            const auto t1 = Clock::now();
            {
                try {
                    open_ok = rig.claw->seekOpen(pc::kAllMotorMask, true, &e, wait_s);
                } catch (const std::exception& ex) {
                    open_ok = false;
                    e = ex.what();
                }
                noteHoldError("重试张开");
            }
            claw_dt = std::chrono::duration<double>(Clock::now() - t1).count();
            err = e;
            if (rig.fatal)
                return false;
        }
    }
    clawRefreshHeld(rig, 0.4);
    if (rig.fatal)
        return false;
    if (open_ok) {
        cli::note("✓ 三指已张开到机械限位（耗时 %.2fs）", claw_dt);
    } else {
        cli::note("✗ 张开失败（耗时 %.2fs）：%s", claw_dt, err.c_str());
        cli::note("  在这个位置继续标零会让零点偏低，请自行判断机械状态");
        // 这道确认只走「张开失败」的异常分支，属于失败恢复确认而非常规流程门，
        // 因此不受 gate_claw 影响，永远保留。
        if (!confirmNow(rig, "在这个位置继续标零（不推荐）")) {
            cli::note("已取消手爪自检。");
            return false;
        }
        if (rig.fatal)
            return false;
    }
    printClawStatus(rig);

    // ---- ⑥ 标零 ----
    cli::note("⑥ SET_ZERO（0x04），把这个位置记为 0° ...");
    {
        std::string e;
        bool zero_ok = false;
        {
            try {
                zero_ok = rig.claw->setZero(false, &e);
            } catch (const std::exception& ex) {
                zero_ok = false;
                e = ex.what();
            }
            if (!selfcheck_holder.ok()) {
                markFatal(rig, "标零期间腿臂保持失败：" + selfcheck_holder.error());
                return false;
            }
        }
        if (!zero_ok) {
            cli::note("✗ 标零失败：%s", e.c_str());
            return false;
        }
        rig.claw->setZeroed(true);
        clawFeed(rig);
        clawRefreshHeld(rig, 0.4);
        if (rig.fatal)
            return false;
        const auto* pos = rig.claw->lastPosition();
        if (pos != nullptr) {
            cli::note("✓ 标零完成，三路读数：M1 %.2f°  M2 %.2f°  M3 %.2f°", pos->angles_deg[0],
                      pos->angles_deg[1], pos->angles_deg[2]);
            for (int m = 0; m < 3; ++m) {
                if (pc::position_saturated(pos->angles_deg[m]))
                    cli::note("  ★ M%d 读数已饱和，标零结果不可信", m + 1);
            }
        } else {
            cli::note("✓ 标零命令已执行（没读到位置帧复核）");
        }
    }
    printClawStatus(rig);

    // ---- ⑦ 完成 ----
    cli::note("⑦ 手爪自检完成（此时三指处于张开态，后续第一段会保持这个状态）");
    bool dummy = false;
    std::string line;
    if (waitLine([&] { idleTick(rig, &dummy); }, "  按回车继续 ... ", &line) != LineState::Ok)
        return false;
    // printReadableParams 内部那个 MotorHoldScope 已经被这里的常驻 Scope 覆盖成空操作，
    // 它自己的 ok() 检查因此永不触发；整段自检的保持帧成败统一在这里兜一次。
    noteHoldError("手爪自检");
    return !rig.fatal;
}

// =============================================================================
//  开机自检主流程
// =============================================================================
namespace {

/// 中止收尾：清手爪 → shutdown 腿臂，并把结果翻成 BringUpResult。
/// 所有 `return N` 都走这个出口，保证手爪/腿臂的收尾顺序与源程序完全一致。
BringUpResult finishAbort(Rig& rig, std::unique_ptr<hands::ClawController>* claw_holder,
                          int exit_code, std::string message) {
    BringUpResult result;
    result.exit_code = exit_code;
    result.message = std::move(message);
    result.fatal = rig.fatal;
    result.interrupted = hands::interrupted();
    if (rig.claw_open && rig.claw != nullptr) {
        stopClawHeld(rig);
        rig.claw->close();
        rig.claw_open = false;
    }
    result.claw_open = rig.claw_open;
    if (claw_holder != nullptr && *claw_holder && !rig.claw_open)
        claw_holder->reset();
    rig.claw = nullptr; // 手爪对象可能在调用方返回后立刻析构，悬空指针必须清掉
    if (rig.leg != nullptr)
        rig.leg->shutdown();
    return result;
}

} // namespace

BringUpResult runBringUp(Rig& rig, const LegParams& params,
                         std::unique_ptr<hands::ClawController>* claw_holder,
                         std::unique_ptr<hands::ClawLogger>* claw_logger_holder,
                         const BringUpOptions& options) {
    (void)claw_logger_holder; // 本流程不创建手爪 logger，由调用方在返回后自建

    const bool claw_enabled = options.claw_enabled && claw_holder != nullptr;
    rig.claw_enabled = claw_enabled;
    rig.gate_claw = options.gate_claw;
    rig.control_hz = options.control_hz;
    rig.held_target = LegTarget{};

    // ── 手爪配置 ─────────────────────────────────────────────────
    const hands::ClawConfig claw_config =
        makeClawConfig(options.claw_can, options.claw_base_id, options.claw_group);

    if (claw_enabled && options.print_claw_config) {
        const std::string& leg_can = params.joints.empty() ? std::string() : params.joints.front().can_interface;
        cli::section("手爪配置");
        cli::note("CAN 通道   : %s（必须与腿臂 %s 是同一条总线）", claw_config.can_channel.c_str(),
                  leg_can.c_str());
        cli::note("基地址     : %u（占用 ID %u..%u）", static_cast<unsigned>(claw_config.base_id),
                  static_cast<unsigned>(claw_config.base_id),
                  static_cast<unsigned>(claw_config.base_id) + 5U);
        cli::note("profile    : group %d（group 1 的 min_pwm == max_pwm == 100‰，"
                  "带机械负载可能转不动）", claw_config.profile_group);
        cli::note("心跳       : %.2f s（固件看门狗 %.0f ms）", claw_config.heartbeat_s,
                  static_cast<double>(claw_config.command_watchdog_ms));
        cli::note("腿臂 ID 1..4 与手爪 ID %u..%u 不冲突",
                  static_cast<unsigned>(claw_config.base_id),
                  static_cast<unsigned>(claw_config.base_id) + 5U);
        if (claw_config.can_channel != leg_can) {
            cli::note("⚠ 手爪通道 (%s) 与腿臂通道 (%s) 不同，那就不在一条总线上；"
                      "本程序仍会各开各的 socket。",
                      claw_config.can_channel.c_str(), leg_can.c_str());
        }
    }

    LegController::PrepareOptions prepare;
    prepare.setStartPositions(std::vector<double>(4, 0.0));
    prepare.enable_probe = options.enable_probe;
    prepare.skip_unlock = options.skip_unlock;
    prepare.zero_encoder = false; // 真正的取值在下面的人工确认之后再定

    if (options.zero_encoder) {
        if (!options.gate_zero) {
            prepare.zero_encoder = true;
        } else if (!waitGate(rig, "ZERO",
                             "是否重新标定编码器 0 点？标零会写入编码器 Flash。\n"
                             "输入 ZERO=重新标零，其他输入沿用已有零点：")) {
            std::printf("已取消标零，沿用已有零点。\n");
        } else {
            prepare.zero_encoder = true;
        }
    } else {
        std::printf("不重新标零（沿用编码器已有零点）。\n");
    }

    std::string error;

    // ── [1/5] 腿臂自检 ──────────────────────────────────────────
    std::printf("\n[1/5] 腿臂自检：写 MIT 模式、打开编码器、等首帧、通道基线探针……\n");
    if (!rig.leg->selfCheck(prepare, &error)) {
        std::fprintf(stderr, "自检失败：%s\n", error.c_str());
        return finishAbort(rig, claw_holder, 1, "自检失败：" + error);
    }
    std::printf("自检通过。当前姿态（尚未解抱闸，电机不出力）：\n");
    printJointStates(params, rig.leg->snapshot());

    // 清错留痕：selfCheck() ⓪ 步对每个关节都发过 0x0B（DLC=1）并复核过 0x0A。
    // 这一段必须打出来 —— 「清了什么、清没清掉」是判断驱动器到底肯不肯出力的第一手证据。
    for (const JointParams& joint : params.joints) {
        legs_single::JointController* jc = rig.leg->joint(joint.joint_slot);
        if (!jc || jc->clearReport().empty())
            continue;
        std::printf("\n── 关节 %s 开机清错（0x0B）──\n", joint.name.c_str());
        std::printf("%s", jc->clearReport().c_str());
    }

    // 解抱闸前就断电/欠压，是最容易被误判成「参数错」的一类故障：
    // 命令照常写入、反馈照常回读、位移恒为零。这里先把供电和错误位摊开。
    // 注意：本循环只读不写 —— 清错已在 selfCheck() 做过，这里再发 0x0B 只会让两边结论打架。
    for (const JointParams& joint : params.joints) {
        legs_single::JointController* jc = rig.leg->joint(joint.joint_slot);
        if (!jc)
            continue;
        std::string report;
        if (!jc->diagnosePowerAndFault(&report)) {
            std::fprintf(stderr, "\n%s", report.c_str());
            std::fprintf(stderr,
                         "自检失败：关节 %s 供电或故障状态异常（活动欠压 / 新出现错误位都会让"
                         "驱动器闭锁输出级：命令照常写入、电流恒为零）\n",
                         joint.name.c_str());
            return finishAbort(rig, claw_holder, 1,
                               "自检失败：关节 " + joint.name + " 供电或故障状态异常");
        }
        std::printf("\n%s", report.c_str());
        std::printf("  解抱闸前通道探针    ：%s\n",
                    jc->probeBeforeAlive() ? "有电流（输出级在工作）"
                                           : "无电流（此时是去使能状态的正常表现）");
    }

    // ── 人工确认门（关节）：取代原来的 HOMING / START / ENERGIZE 三道 ──────
    // 确认之后腿臂会连续完成 慢速回 0 位 → 上电出力，一路跑到「0 位静止 + 已出力」，
    // 中途不再停手。为了让这一道门仍然有意义，把两个不危险的前置动作排到确认之前：
    //   · 解抱闸（0x1C 电流=0，电机不出力、腿可手动推动）；
    //   · 回 0 位规划（只读反馈算时长，不动电机）。
    // 于是「当前位置已越界」这类拒绝会在人确认之前就暴露，而确认提示上方紧挨着的
    // 就是即将执行的那份规划表 —— 人看到的方向/角度就是真正要跑的那一份。
    if (hands::interrupted()) {
        std::printf("收到中断，未解抱闸。\n");
        return finishAbort(rig, claw_holder, 2, "收到中断，未解抱闸");
    }

    // ── [2/5] 解抱闸 + 回 0 位规划 ──────────────────────────────
    std::printf("\n[2/5] 解抱闸：写入 0x1C 电流=0（重发 %d 次）、复核 MIT 模式、"
                "逐关节验证出力通道……\n", options.skip_unlock ? 0 : 3);
    if (options.skip_unlock)
        std::printf("  ★ --skip-unlock：本次跳过 0x1C，仅用 MIT 力矩帧（对照实验）\n");
    if (!rig.leg->releaseBrake(&error, options.skip_unlock)) {
        std::fprintf(stderr, "解抱闸失败：%s\n", error.c_str());
        return finishAbort(rig, claw_holder, 1, "解抱闸失败：" + error);
    }
    std::printf("解抱闸完成（电机仍未出力，腿可以手动推动）。\n");

    // 回 0 位规划只读反馈算时长，不动电机。放在确认门之前：位置越界这类拒绝会在
    // 人确认之前就暴露；规划成功后立刻打印体检表，人看到的方向就是即将执行的那份。
    if (options.skip_homing)
    {
        // --no-homing：不回 0，按当前位姿直接上电。必须先把当前姿态摊开给人看，
        // 因为这是唯一一次「人能看到它到底在哪」的机会。
        std::printf("\n★ 已指定 --no-homing：跳过回 0 位，将按**当前实测位姿**直接上电出力。\n");
        std::printf("当前姿态（上电后会被原地保持，然后由轨迹接管）：\n");
        printJointStates(params, rig.leg->snapshot());
    }
    else if (!rig.leg->planHoming(&error)) {
        std::fprintf(stderr, "回 0 位规划被拒绝：%s\n"
                             "请按提示人工把腿摆回关节活动范围内，然后重新运行本程序。\n",
                     error.c_str());
        return finishAbort(rig, claw_holder, 1, "回 0 位规划被拒绝：" + error);
    }
    else
    {
        std::printf("\n回 0 位规划（尚未运动）：\n");
        printHomingPlan(*rig.leg);
    }

    if (hands::interrupted()) {
        std::printf("收到中断，未开始回 0 位。\n");
        return finishAbort(rig, claw_holder, 2, "收到中断，未开始回 0 位");
    }

    if (options.gate_joint &&
        !confirmNow(rig,
                    options.skip_homing
                        ? "让腿臂开始动作：**不回 0 位**，按当前位姿直接上电出力"
                          "（此后腿臂会原地保持并开始出力，中途不再停手）"
                        : "让腿臂开始动作：慢速回 0 位 → 上电出力"
                          "（此后腿臂会一路跑到 0 位静止并开始出力，中途不再停手）")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        return finishAbort(rig, claw_holder, 2, "已取消，电机仍处于解抱闸状态");
    }

    // ── [3/5] 慢速回 0 位 ───────────────────────────────────────
    if (options.skip_homing)
    {
        std::printf("\n[3/5] 已跳过回 0 位（--no-homing）。腿臂停在当前姿态：\n");
        printJointStates(params, rig.leg->snapshot());
    }
    else {
    std::printf("\n[3/5] 慢速回 0 位：五次多项式轨迹，绝对走最短路径，不绕整周……\n");
    const double homing_total_s = rig.leg->homingDuration();
    auto last_progress_print = Clock::now();
    const bool homing_ok = rig.leg->returnToZero(
        [&](double elapsed_s, double total_s, const std::array<double, 4>& progress) {
            const auto now = Clock::now();
            // 限流到 10Hz：控制频率全刷会把终端刷爆，也看不出变化。
            if (now - last_progress_print < std::chrono::milliseconds(100) && elapsed_s < total_s)
                return;
            last_progress_print = now;
            const LegFeedback current = rig.leg->snapshot();
            std::printf("\r回 0 位 t=%6.2f/%6.2f s", elapsed_s, total_s);
            for (const JointParams& joint : params.joints) {
                const unsigned slot = joint.joint_slot;
                if (slot < 1 || slot > 4)
                    continue;
                std::printf("  %s %+8.3f°(%3.0f%%)", joint.name.c_str(),
                            current.joints[slot - 1].position_rad * kRadToDeg,
                            progress[slot - 1] * 100.0);
            }
            std::fflush(stdout);
        },
        &error);
    std::printf("\n");
    if (!homing_ok) {
        std::fprintf(stderr, "回 0 位失败：%s\n", error.c_str());
        return finishAbort(rig, claw_holder, 1, "回 0 位失败：" + error);
    }
    std::printf("回 0 位完成（统一时间轴 %.2f s）。当前姿态：\n", homing_total_s);
    printJointStates(params, rig.leg->snapshot());
    }   // end else (skip_homing)

    if (hands::interrupted()) {
        std::printf("收到中断，未上电。\n");
        return finishAbort(rig, claw_holder, 2, "收到中断，未上电");
    }

    // ── [4/5] 上电 + 放行 + 手爪自检 ────────────────────────────
    std::printf("\n[4/5] 腿臂上电：复核 MIT 模式、出力探针、启动对齐……\n");
    // 回 0 之后实际位置≈0，把「期望起点」显式改成 0，而不是轨迹首点。
    // --no-homing 时不能用 0：当前位置就是起点，energize 的启动对齐检查要对得上。
    if (options.skip_homing)
    {
        const LegFeedback fb = rig.leg->snapshot();
        std::vector<double> start(4, 0.0);
        for (int i = 0; i < 4; ++i)
            start[i] = fb.joints[i].position_rad;
        prepare.setStartPositions(start);
        std::printf("  期望起点 = 当前实测：");
        for (int i = 0; i < 4; ++i)
            std::printf(" %+7.2f°", start[i] * kRadToDeg);
        std::printf("\n");
    }
    else
    {
        prepare.setStartPositions(std::vector<double>(4, 0.0));
    }
    if (!rig.leg->energize(prepare, &error)) {
        std::fprintf(stderr, "上电/对齐失败：%s\n", error.c_str());
        return finishAbort(rig, claw_holder, 1, "上电/对齐失败：" + error);
    }
    std::printf(options.skip_homing ? "上电完成，4 个关节已在**当前位姿**静止：\n"
                                    : "上电完成，4 个关节已在 0 位静止：\n");
    printJointStates(params, rig.leg->snapshot());

    // 先 leg->start() 再开手爪：手爪自检里有几十秒的阻塞往返，
    // 只有腿臂处于 Running 状态，后台线程/待命拍发的 MIT 帧才有效。
    if (!rig.leg->start(&error)) {
        std::fprintf(stderr, "腿部放行失败：%s\n", error.c_str());
        return finishAbort(rig, claw_holder, 1, "腿部放行失败：" + error);
    }
    rig.leg_running = true;
    // ⚠ 保持帧目标就是后台线程每拍发给腿的 q_ref。默认 LegTarget{} 是**全 0**：
    //   回零流程下没问题（位置本来就是 0），但 --no-homing 时若实机在 180°，
    //   保持帧会要求它去 0° ⇒ 跟踪误差瞬间 179°，手爪自检期间判「保持失败」并停机
    //   （实测报错：关节 B1 跟踪误差 179.084829° 超过 10°）。
    //   所以跳过回零时必须把保持目标钉在当前实测位姿。
    if (options.skip_homing)
    {
        const LegFeedback hold_fb = rig.leg->snapshot();
        for (int i = 0; i < 4; ++i)
        {
            rig.held_target.joints[i].position_rad = hold_fb.joints[i].position_rad;
            rig.held_target.joints[i].velocity_rad_s = 0.0;
        }
        std::printf("腿臂已放行（%0.f Hz 保持**当前位姿**）：", options.control_hz);
        for (int i = 0; i < 4; ++i)
            std::printf(" %+7.2f°", hold_fb.joints[i].position_rad * kRadToDeg);
        std::printf("\n");
    }
    else
    {
        rig.held_target = LegTarget{};
        std::printf("腿臂已放行（%0.f Hz 保持 0 位）。\n", options.control_hz);
    }
    rig.begin = Clock::now();
    rig.previous = rig.begin;
    rig.next_tick = rig.begin;

    if (claw_enabled) {
        auto claw = std::make_unique<hands::ClawController>(claw_config);
        std::printf("\n打开手爪 CAN（%s，基地址 %u）……\n", claw_config.can_channel.c_str(),
                    static_cast<unsigned>(claw_config.base_id));
        std::string claw_error;
        bool opened = false;
        try {
            opened = claw->open(&claw_error);
        } catch (const std::exception& ex) {
            claw_error = ex.what();
        }
        if (!opened) {
            std::fprintf(stderr, "手爪 CAN 打开失败：%s\n", claw_error.c_str());
            printCanChecklist(claw_config.can_channel);
            return finishAbort(rig, claw_holder, 1, "手爪 CAN 打开失败：" + claw_error);
        }
        rig.claw = claw.get();
        rig.claw_open = true;
        // clawSelfCheck 内部自己持有常驻保持线程；它返回后线程会立刻析构，
        // 所以接下来的 claw->stop()（最长 1.5 s）必须再套一层，否则又会超时。
        if (!clawSelfCheck(rig)) {
            std::fprintf(stderr, "手爪自检未通过，已中止（腿臂会被停机）。\n");
            return finishAbort(rig, claw_holder, rig.fatal ? 1 : 2, "手爪自检未通过");
        }
        *claw_holder = std::move(claw);
    } else {
        std::printf("\n已指定 --no-claw：跳过手爪自检与手爪段落。\n");
    }

    if (rig.fatal || hands::interrupted()) {
        std::printf("中止：%s\n", rig.fatal ? rig.fatal_reason.c_str() : "收到中断");
        return finishAbort(rig, claw_holder, rig.fatal ? 1 : 2,
                           rig.fatal ? rig.fatal_reason : std::string("收到中断"));
    }

    BringUpResult result;
    result.exit_code = 0;
    result.fatal = rig.fatal;
    result.interrupted = hands::interrupted();
    result.claw_open = rig.claw_open;
    result.claw_config = claw_config;
    return result;
}

} // namespace leg_bringup