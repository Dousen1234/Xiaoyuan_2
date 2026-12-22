// =============================================================================
//  legs_single_claw_main —— 腿臂四关节（MIT 闭环）+ 三指手爪 协同控制
//
//  与 legs_single_main 的区别：
//    · 轨迹不再来自 CSV，改为代码内的六段规划（--seg-seconds 可改每段时长）；
//    · 同一条 can0 上除腿臂 4 个电机外还挂了三指手爪（基地址默认 11）；
//    · 开机自检 = 腿臂四关节自检 + 手爪 7 段自检；
//    · 手爪开/闭段落时长不固定：静默 N s → 手爪动作 → 等动作彻底完成 → 静默 N s。
//
//  六段轨迹（A1=Y1, A2=P1, A3=P2, A4=Y2，下表都是关节端角度）：
//    第一段 10 s ：Y1/Y2 保持 0；P1 0→+90°；P2 0→−90°；手爪保持张开（自检后的状态）
//    第二段 变长 ：腿臂全部保持；静默 1 s → 手爪闭合 → 闭合彻底完成 → 静默 1 s
//    第三段 10 s ：P1/P2 保持；Y1 0→+90°；Y2 0→−90°；手爪保持闭合
//    第四段 10 s ：Y1/Y2 保持；P1 +90°→0；P2 −90°→0；手爪保持闭合
//    第五段 变长 ：腿臂全部保持；静默 1 s → 手爪张开 → 张开彻底完成 → 静默 1 s
//    第六段 10 s ：P1/P2 保持；Y1 +90°→0；Y2 −90°→0；手爪保持张开
//
//  数据流：
//    200 Hz 控制环 → leg->step()（MIT 力矩帧走 can0）→ 50 Hz 状态回报（终端）
//                                                  → 10 Hz 腿臂 CSV（JointLogger 线程）
//    手爪帧同走 can0，由独立的 hands2can::SocketCan 收发；手爪 CSV 由 ClawLogger 写。
//
//  安全约定：
//    1. 加 --dry-run 时只打印六段计划，绝不开 CAN、绝不开编码器串口、绝不发任何帧。
//    2. 每个危险动作前都有就地回车确认（HOMING / START / ENERGIZE / 手爪自检 / RUN）。
//    3. 手爪阻塞动作期间由后台线程以 200 Hz 保持腿臂 MIT 帧，绝不让腿臂掉力矩。
//    4. Ctrl+C / SIGTERM / stdin EOF → 先停手爪（STOP 0x02）再停腿臂，然后退出。
// =============================================================================

#include <algorithm>
#include <array>
#include <atomic>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <iostream>
#include <memory>
#include <mutex>
#include <poll.h>
#include <string>
#include <thread>
#include <unistd.h>
#include <vector>

#include "joint_logger.h"
#include "joint_params.h"
#include "leg_controller.h"

#include "Data_logger/claw_logger.h"
#include "hands2can/claw_codec.h"
#include "hands2can/claw_protocol.h"
#include "hands_motorctl_module/claw_config.h"
#include "hands_motorctl_module/claw_controller.h"
#include "hands_motorctl_module/position_ctrl_logic.h"
#include "tools/cli_common.h"
#include "tools/time_util.h"

namespace {

using namespace legs_single;

namespace cli = hands::cli;
namespace pc = posctrl;
namespace proto = hands2can;

constexpr double kStatusHz = 50.0;
constexpr double kLogHz = 10.0;
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kControlPeriodS = 0.005;

/// 腿臂段里也要给手爪喂心跳（固件命令看门狗 500 ms）。
/// 200 Hz 下每 50 拍喂一次 = 250 ms，留一倍余量。
constexpr long long kClawBeatTicks = 50;

std::string trim(const std::string& text) {
    const std::size_t begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos)
        return std::string();
    const std::size_t end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::string upperCase(std::string text) {
    for (char& ch : text)
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    return text;
}

void printUsage() {
    std::printf(
        "用法：legs_single_claw_main [选项]\n"
        "\n"
        "腿臂四关节（MIT 闭环）+ 三指手爪协同控制。六段轨迹写在代码里，\n"
        "手爪开/闭两段的时长取决于手爪自身动作耗时。\n"
        "\n"
        "通用选项：\n"
        "  --params <path>        关节参数文档（默认 legs_joint_params.json）\n"
        "  --leg <name>           腿名（默认 A）\n"
        "  --log <path>           腿臂 CSV（默认 legs_single_claw_leg.csv，每次运行覆盖）\n"
        "  --claw-log <path>      手爪 CSV（默认 legs_single_claw_claw.csv，每次运行覆盖）\n"
        "  --encoder-device <dev> 覆盖所有带编码器关节的串口\n"
        "  --seg-seconds <s>      第一/三/四/六段的时长（默认 10）\n"
        "  --quiet-seconds <s>    手爪动作前后的静默时长（默认 1）\n"
        "  --zero-encoder         运行中人工确认后重新标定编码器 0 点\n"
        "  --no-probe             跳过力矩通道基线探针\n"
        "  --skip-unlock          跳过 0x1C 电流=0 解抱闸（仅用 MIT 力矩帧，A/B 对照用）\n"
        "  --dry-run              只打印计划，不开 CAN、不开编码器、不运动\n"
        "  --help, -h             显示本帮助\n"
        "\n"
        "手爪选项：\n"
        "  --claw-can <ch>        手爪 CAN 通道（默认 can0，必须与腿臂同一条总线）\n"
        "  --claw-base-id <n>     手爪基地址（默认 11，合法 11..120）\n"
        "  --claw-group <n>       固件 profile group（默认 1，合法 1..12）\n"
        "  --no-claw              不接手爪，只跑四段腿臂轨迹\n"
        "\n"
        "交互确认：自检完成后依次输入 HOMING → START → ENERGIZE → RUN，\n"
        "手爪自检内部还有一次 y 确认（张开到限位并标零）。\n");
}

struct Options {
    std::string params_path = "legs_joint_params.json";
    std::string leg_name = "A";
    std::string log_path = "legs_single_claw_leg.csv";
    std::string claw_log_path = "legs_single_claw_claw.csv";
    std::string encoder_device;
    std::string claw_can = "can0";
    int claw_base_id = 11;
    int claw_group = 1;
    double seg_seconds = 10.0;
    double quiet_seconds = 1.0;
    bool zero_encoder = false;
    bool enable_probe = true;
    bool no_claw = false;
    /// 跳过 0x1C 电流=0 解抱闸，只用 MIT 力矩帧（A/B 对照用）。
    /// 若解抱闸后不出力、跳过后恢复出力，即证明 0x1C 把驱动器切出了可控状态。
    bool skip_unlock = false;
    bool dry_run = false;
};

struct ParseResult {
    bool ok = false;
    bool exit_now = false;
    int exit_code = 0;
};

/// 需要取一个开关值的选项，缺值时直接报错，避免静默用默认值跑偏。
bool takeValue(int argc, char** argv, int* index, const char* option, std::string* out) {
    if (*index + 1 >= argc) {
        std::fprintf(stderr, "选项 %s 缺少参数值\n", option);
        return false;
    }
    ++(*index);
    *out = argv[*index];
    return true;
}

/// 数值开关专用：`atof` 会把 "abc" 静默当成 0，必须显式拦下。
bool takeNumber(int argc, char** argv, int* index, const char* option, double* out) {
    std::string text;
    if (!takeValue(argc, argv, index, option, &text))
        return false;
    const char* begin = text.c_str();
    char* end = nullptr;
    const double value = std::strtod(begin, &end);
    if (end == begin || *end != '\0') {
        std::fprintf(stderr, "选项 %s 的值 \"%s\" 不是合法数字\n", option, text.c_str());
        return false;
    }
    *out = value;
    return true;
}

bool takeInt(int argc, char** argv, int* index, const char* option, int* out) {
    double value = 0.0;
    if (!takeNumber(argc, argv, index, option, &value))
        return false;
    if (value != std::floor(value)) {
        std::fprintf(stderr, "选项 %s 必须是整数\n", option);
        return false;
    }
    *out = static_cast<int>(value);
    return true;
}

ParseResult parseOptions(int argc, char** argv, Options* options) {
    ParseResult result;
    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--help" || arg == "-h") {
            printUsage();
            result.exit_now = true;
            return result;
        }
        if (arg == "--params") {
            if (!takeValue(argc, argv, &i, "--params", &options->params_path))
                return result;
        } else if (arg == "--leg") {
            std::string value;
            if (!takeValue(argc, argv, &i, "--leg", &value))
                return result;
            options->leg_name = upperCase(trim(value));
        } else if (arg == "--log") {
            if (!takeValue(argc, argv, &i, "--log", &options->log_path))
                return result;
        } else if (arg == "--claw-log") {
            if (!takeValue(argc, argv, &i, "--claw-log", &options->claw_log_path))
                return result;
        } else if (arg == "--encoder-device") {
            if (!takeValue(argc, argv, &i, "--encoder-device", &options->encoder_device))
                return result;
        } else if (arg == "--claw-can") {
            if (!takeValue(argc, argv, &i, "--claw-can", &options->claw_can))
                return result;
        } else if (arg == "--claw-base-id") {
            if (!takeInt(argc, argv, &i, "--claw-base-id", &options->claw_base_id))
                return result;
            if (options->claw_base_id < proto::kBaseIdMin ||
                options->claw_base_id > proto::kBaseIdMax) {
                std::fprintf(stderr, "--claw-base-id 必须在 %u..%u 之间\n",
                             static_cast<unsigned>(proto::kBaseIdMin),
                             static_cast<unsigned>(proto::kBaseIdMax));
                return result;
            }
        } else if (arg == "--claw-group") {
            if (!takeInt(argc, argv, &i, "--claw-group", &options->claw_group))
                return result;
            if (options->claw_group < 1 || options->claw_group > 12) {
                std::fprintf(stderr, "--claw-group 必须在 1..12 之间\n");
                return result;
            }
        } else if (arg == "--seg-seconds") {
            if (!takeNumber(argc, argv, &i, "--seg-seconds", &options->seg_seconds))
                return result;
            if (options->seg_seconds <= 0.0) {
                std::fprintf(stderr, "--seg-seconds 必须为正数\n");
                return result;
            }
        } else if (arg == "--quiet-seconds") {
            if (!takeNumber(argc, argv, &i, "--quiet-seconds", &options->quiet_seconds))
                return result;
            if (options->quiet_seconds < 0.0) {
                std::fprintf(stderr, "--quiet-seconds 不能为负\n");
                return result;
            }
        } else if (arg == "--zero-encoder") {
            options->zero_encoder = true;
        } else if (arg == "--no-probe") {
            options->enable_probe = false;
        } else if (arg == "--no-claw") {
            options->no_claw = true;
        } else if (arg == "--skip-unlock") {
            options->skip_unlock = true;
        } else if (arg == "--dry-run") {
            options->dry_run = true;
        } else {
            std::fprintf(stderr, "未知选项：%s（用 --help 查看用法）\n", arg.c_str());
            return result;
        }
    }
    result.ok = true;
    return result;
}

const LegParams* findLeg(const LegsConfig& config, const std::string& name) {
    for (const LegParams& leg : config.legs) {
        if (leg.name == name)
            return &leg;
    }
    return nullptr;
}

void printJointStates(const LegParams& params, const LegFeedback& feedback) {
    for (const JointParams& joint : params.joints) {
        const unsigned slot = joint.joint_slot;
        if (slot < 1 || slot > 4)
            continue;
        const JointFeedback& fb = feedback.joints[slot - 1];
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
        const JointController* controller = leg.joint(slot);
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
//  五次多项式
// =============================================================================
double quintic(double u) {
    u = std::clamp(u, 0.0, 1.0);
    return u * u * u * (6.0 * u * u - 15.0 * u + 10.0);
}

/// ds/du 再除以总时长 → 每秒的归一化速率，乘位移量就是关节速度。
/// 不填 velocity_rad_s 的话 kd 阻尼项等于失效，遇到扰动会晃。
double quinticRate(double u, double total_s) {
    if (total_s <= 0.0)
        return 0.0;
    u = std::clamp(u, 0.0, 1.0);
    const double u2 = u * u;
    const double m = 1.0 - u;
    return 30.0 * u2 * m * m / total_s;
}

// =============================================================================
//  运行上下文
// =============================================================================
struct SegmentPlan {
    const char* label = "";
    std::array<double, 4> from_rad{};
    std::array<double, 4> to_rad{};
    double duration_s = 10.0;
};

struct Rig {
    LegController* leg = nullptr;
    hands::ClawController* claw = nullptr;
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
    bool hold_active = false;   ///< 后台保持线程是否在跑（防嵌套起第二条）
    bool fatal = false;
    std::string fatal_reason;

    LegTarget held_target{};    ///< 冻结的保持目标
};

void markFatal(Rig& rig, const std::string& reason) {
    if (!rig.fatal) {
        rig.fatal = true;
        rig.fatal_reason = reason;
        cli::note("★ %s", reason.c_str());
    }
}

// =============================================================================
//  手爪：喂心跳 / 只读刷新
// =============================================================================
/// 只喂心跳 + 收反馈，绝不发动作命令。整个程序里手爪的所有「等待」都必须用它。
void clawFeed(Rig& rig) {
    if (rig.claw == nullptr || !rig.claw_open)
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
    try {
        std::string ignored;
        rig.claw->monitor(seconds, rig.claw_logger, &ignored);
    } catch (const std::exception&) {
    }
}

// =============================================================================
//  后台腿臂保持线程：手爪阻塞动作期间以 200 Hz 下发 MIT 帧
// =============================================================================
class MotorHolder {
public:
    MotorHolder(Rig& rig, const LegTarget& held) : rig_(rig), held_(held) {
        thread_ = std::thread([this] { loop(); });
    }
    ~MotorHolder() {
        stop_.store(true);
        if (thread_.joinable())
            thread_.join();
    }
    MotorHolder(const MotorHolder&) = delete;
    MotorHolder& operator=(const MotorHolder&) = delete;

    bool ok() const { return ok_.load(); }

    std::string error() const {
        std::lock_guard<std::mutex> lk(mutex_);
        return error_;
    }

    long long ticks() const { return ticks_.load(); }

private:
    void loop() {
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / rig_.control_hz));
        auto next = Clock::now();
        while (!stop_.load()) {
            LegFeedback feedback;
            LegTelemetry telemetry;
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
                std::vector<JointLogRow> rows(4);
                for (unsigned slot = 1; slot <= 4; ++slot) {
                    const std::size_t index = slot - 1;
                    rows[index].target_position_rad = held_.at(slot).position_rad;
                    rows[index].actual_position_rad = feedback.at(slot).position_rad;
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
            if (next + period * 5 < now)   // 落后 5 拍就重新对齐，不补发
                next = now;
        }
    }

    Rig& rig_;
    LegTarget held_;
    std::thread thread_;
    std::atomic<bool> stop_{false};
    std::atomic<bool> ok_{true};
    std::atomic<long long> ticks_{0};
    mutable std::mutex mutex_;
    std::string error_;
};

/// 只在腿臂已放行（leg->start() 成功）时才启动后台保持线程。
/// 未放行时 JointController::step() 会直接返回 false，起线程只会误报故障。
class MotorHoldScope {
public:
    explicit MotorHoldScope(Rig& rig) : rig_(rig) {
        if (rig.leg_running && !rig.hold_active) {
            holder_ = std::make_unique<MotorHolder>(rig, rig.held_target);
            rig.hold_active = true;
            owns_ = true;
        }
    }
    ~MotorHoldScope() {
        // 先让后台线程 join 退出，再清标志。顺序反过来的话，在「标志已清、线程还在跑」
        // 的窗口里新建一个 Scope 会误判成「没人持有」而再起第二条线程，帧率翻倍。
        holder_.reset();
        if (owns_)
            rig_.hold_active = false;
    }
    MotorHoldScope(const MotorHoldScope&) = delete;
    MotorHoldScope& operator=(const MotorHoldScope&) = delete;

    bool ok() const { return holder_ ? holder_->ok() : true; }
    std::string error() const { return holder_ ? holder_->error() : std::string(); }
    long long ticks() const { return holder_ ? holder_->ticks() : 0; }
    /// 本 Scope 是否真的起了线程。嵌套调用时为假，此时 ticks() 恒为 0，
    /// 打印「保持 N 帧」会误导，用这个判断跳过。
    bool owns() const { return owns_; }

private:
    Rig& rig_;
    std::unique_ptr<MotorHolder> holder_;
    bool owns_ = false;
};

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
//  键盘输入（等待期间必须同时喂腿臂保持帧和手爪心跳）
// =============================================================================
enum class LineState { Ok, Eof, Interrupted };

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

/// 待命时的一拍：腿臂保持一帧 + 手爪喂一次心跳。
void idleTick(Rig& rig, bool* leg_fault_reported) {
    // hold_active 时后台线程已在 200 Hz 发保持帧，主线程只管手爪心跳
    if (rig.leg_running && !rig.hold_active) {
        LegFeedback feedback;
        LegTelemetry telemetry;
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
    const LineState ls =
        waitLine([&] { idleTick(rig, &dummy); }, prompt, &line);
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
    cli::note("④ 需要键盘确认后才会让三指张开（并把这个位置标为 0°）");
    if (!confirmNow(rig, "让三指张开到机械限位并在此标零")) {
        cli::note("已取消手爪自检。");
        return false;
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
        err = e;   // 失败原因带出去，下面的「张开失败」提示才有内容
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
//  手爪动作（阻塞期间由 MotorHolder 保持腿臂）
// =============================================================================
enum class ClawAction { Grip, Open };

bool runClawAction(Rig& rig, ClawAction action) {
    const bool grip = (action == ClawAction::Grip);
    const char* what = grip ? "闭合" : "张开";
    cli::section(grip ? "第二段 · 手爪闭合（GRIP 0x0D）"
                      : "第五段 · 手爪张开（SEEK_OPEN 0x0A，三路同帧同步）");
    const hands::ClawConfig& cfg = rig.claw->config();

    // 整段函数都可能有阻塞往返（clawRefreshHeld / clearFault / stop / settle / grip /
    // seekOpen 各自 100 ms~5 s）。腿臂电机反馈超时阈值只有 150 ms，中间任何一段不发
    // MIT 帧都会把关节打进 Faulted，而 step() 在 Faulted 之后永远返回 false（不可恢复）。
    // 所以从函数第一行就持有保持线程，后续各处的嵌套 Scope 会自动变成空操作。
    MotorHoldScope func_holder(rig);

    // 残留故障先清掉（上一段夹紧后霍尔抖动可能已把固件打成 FAULT）
    clawRefreshHeld(rig, 0.2);
    if (rig.fatal)
        return false;
    const auto* st = rig.claw->lastStatus();
    if (st != nullptr && st->state == proto::State::Fault) {
        cli::note("检测到 FAULT 态，先清故障 ...");
        std::string e;
        bool cleared = false;
        try {
            cleared = rig.claw->clearFault(&e);
        } catch (const std::exception& ex) {
            e = ex.what();
        }
        if (!cleared) {
            cli::note("✗ 清故障失败：%s", e.c_str());
            printClearFaultHints();
            return false;
        }
        clawRefreshHeld(rig, 0.3);
        if (rig.fatal)
            return false;
    }

    bool ok = false;
    double dt = 0.0;
    std::string e;
    {
        const auto t0 = Clock::now();
        try {
            std::string ignored;
            rig.claw->stop(&ignored);
            rig.claw->settle(cfg.direction_settle_s);
            if (grip) {
                ok = rig.claw->grip(true, &e);
            } else {
                ok = rig.claw->seekOpen(pc::kAllMotorMask, true, &e,
                                        cfg.seek_timeout_ms / 1000.0 + 1.0);
            }
        } catch (const std::exception& ex) {
            ok = false;
            e = ex.what();
        }
        dt = std::chrono::duration<double>(Clock::now() - t0).count();
        // 动作结束后补采一小段，让手爪 CSV 里留下落定后的状态
        try {
            std::string ignored;
            rig.claw->monitor(0.4, rig.claw_logger, &ignored);
        } catch (const std::exception&) {
        }
        if (!func_holder.ok())
            markFatal(rig, std::string("手爪") + what + "期间腿臂保持失败：" + func_holder.error());
        cli::note("  %s期间腿臂保持帧 %lld 帧", what, func_holder.ticks());
    }
    if (rig.fatal)
        return false;

    if (ok) {
        std::printf("  ✓ 三指已%s（耗时 %.2f s）\n", what, dt);
    } else {
        std::printf("  ✗ 三指%s失败（耗时 %.2f s）：%s\n", what, dt, e.c_str());
        if (dt < 0.3) {
            cli::note("耗时极短 → 命令被固件拒绝，手指完全没动");
            cli::note("  故障位 0x01/0x02/0x04 = 单路电机故障；0x40/0x80 = 同步/通信超时");
        } else {
            cli::note("耗时接近等待窗 → 命令被接受但没检测到霍尔边沿");
            cli::note("  可能原因：已到端 / 占空比不够 / 霍尔线松 / 被物体挡住");
        }
    }
    printClawStatus(rig);
    return ok;
}

// =============================================================================
//  控制块
// =============================================================================
/// 跑一个有界控制块：从 0 到 span 秒，每拍按 target_at(t_local) 下发。
/// 返回 false 表示触发保护停机或收到中断。
bool runBlock(Rig& rig, double span,
              const std::function<void(double, LegTarget*)>& target_at) {
    if (span <= 0.0)
        return !rig.fatal;
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / rig.control_hz));
    const auto reacquire = period * 5;
    const Clock::time_point block_begin = Clock::now();

    while (!rig.fatal && !hands::interrupted()) {
        rig.next_tick += period;
        std::this_thread::sleep_until(rig.next_tick);

        const auto now = Clock::now();
        // 调度被抢占导致落后超过 5 个周期时重新对齐，否则会连发一串帧去「补课」。
        if (rig.next_tick + reacquire < now)
            rig.next_tick = now;

        const double dt = std::chrono::duration<double>(now - rig.previous).count();
        rig.previous = now;
        const double t_local = std::chrono::duration<double>(now - block_begin).count();
        if (t_local >= span)
            break;
        rig.loop_time_s = std::chrono::duration<double>(now - rig.begin).count();

        LegTarget target;
        target_at(t_local, &target);
        rig.held_target = target;

        LegFeedback feedback;
        LegTelemetry telemetry;
        if (!rig.leg->step(target, dt, &feedback, &telemetry)) {
            std::string reason;
            rig.leg->faulted(&reason);
            std::printf("\n[保护停机] %s\n", reason.c_str());
            rig.fatal = true;
            rig.fatal_reason = reason;
            break;
        }

        if (rig.logger != nullptr) {
            std::vector<JointLogRow> rows(4);
            for (unsigned slot = 1; slot <= 4; ++slot) {
                const std::size_t index = slot - 1;
                rows[index].target_position_rad = target.at(slot).position_rad;
                rows[index].actual_position_rad = feedback.at(slot).position_rad;
                rows[index].actual_velocity_rad_s = feedback.at(slot).velocity_rad_s;
                rows[index].safe_motor_torque_nm = telemetry.at(slot).safe_motor_torque_nm;
            }
            rig.logger->update(rig.loop_time_s, rows);
        }

        // 手爪固件 500 ms 命令看门狗：腿臂段里也必须持续喂心跳。
        if (rig.claw_open && --rig.claw_beat_countdown <= 0) {
            rig.claw_beat_countdown = kClawBeatTicks;
            clawFeed(rig);
        }

        if (rig.tick % rig.print_divisor == 0 && rig.names != nullptr) {
            std::printf("\r t=%7.3f", rig.loop_time_s);
            for (unsigned slot = 1; slot <= 4; ++slot) {
                std::printf(" | %s %+7.4f/%+7.4f", rig.names->at(slot - 1).c_str(),
                            target.at(slot).position_rad, feedback.at(slot).position_rad);
            }
            std::fflush(stdout);
        }
        ++rig.tick;
    }
    std::printf("\n");
    return !rig.fatal && !hands::interrupted();
}

bool runQuintic(Rig& rig, const SegmentPlan& seg) {
    cli::section(seg.label);
    cli::note("时长 %.2f s，五次多项式（首末速度/加速度均为 0）", seg.duration_s);
    for (unsigned slot = 1; slot <= 4; ++slot) {
        std::printf("    %-3s %+9.3f° → %+9.3f°\n",
                    rig.names != nullptr ? rig.names->at(slot - 1).c_str() : "?",
                    seg.from_rad[slot - 1] * kRadToDeg, seg.to_rad[slot - 1] * kRadToDeg);
    }
    if (rig.fatal || hands::interrupted())
        return false;

    const SegmentPlan captured = seg;
    const auto target_at = [captured](double t_local, LegTarget* target) {
        const double u = captured.duration_s > 0.0 ? (t_local / captured.duration_s) : 1.0;
        const double s = quintic(u);
        const double rate = quinticRate(u, captured.duration_s);
        for (unsigned slot = 1; slot <= 4; ++slot) {
            const double delta = captured.to_rad[slot - 1] - captured.from_rad[slot - 1];
            target->at(slot).position_rad = captured.from_rad[slot - 1] + s * delta;
            target->at(slot).velocity_rad_s = rate * delta;
        }
    };
    return runBlock(rig, seg.duration_s, target_at);
}

/// 手爪动作前后的「静默」块：腿臂全部保持当前位置，手爪只喂心跳 + 收反馈写日志。
bool clawQuiet(Rig& rig, double seconds, const char* label) {
    if (seconds <= 0.0)
        return !rig.fatal;
    cli::section(label);
    cli::note("腿臂四关节保持不动 %.2f s", seconds);

    if (rig.claw_open) {
        MotorHoldScope holder(rig);
        const auto t0 = Clock::now();
        while (!rig.fatal && !hands::interrupted()) {
            const double elapsed = std::chrono::duration<double>(Clock::now() - t0).count();
            const double remain = seconds - elapsed;
            if (remain <= 0.0)
                break;
            try {
                std::string ignored;
                rig.claw->monitor(std::min(remain, 0.2), rig.claw_logger, &ignored);
            } catch (const std::exception&) {
                // 中断或固件报故障：静默期本身不致命，把时间走满即可
            }
        }
        if (!holder.ok())
            markFatal(rig, std::string(label) + " 期间腿臂保持失败：" + holder.error());
        return !rig.fatal && !hands::interrupted();
    }

    // 没开手爪：走普通 MIT 保持块
    const LegTarget held = rig.held_target;
    return runBlock(rig, seconds, [held](double, LegTarget* target) { *target = held; });
}

// =============================================================================
//  计划打印
// =============================================================================
void printPlan(const SegmentPlan plan[4], double seg_s, double quiet_s, bool claw_enabled) {
    cli::section("六段轨迹计划");
    if (!claw_enabled) {
        cli::note("★ 已指定 --no-claw：只跑第一/三/四/六段，跳过手爪段落。");
    }
    std::printf("  段   标称起止(s)              内容\n");
    cli::rule();
    // 标称时间轴：手爪段只计入两段静默，动作本身耗时实机决定（所以用 ≈ 标注）。
    double t = 0.0;
    int segment_no = 1;
    for (int i = 0; i < 4; ++i) {
        std::printf("  %d    %8.3f → %8.3f    %s\n", segment_no, t, t + seg_s, plan[i].label);
        t += seg_s;
        ++segment_no;
        if (claw_enabled && (i == 0 || i == 2)) {
            const char* claw_action = (i == 0) ? "手爪闭合" : "手爪张开";
            std::printf("  %d    %8.3f ≈  %8.3f+   静默 %.1f s → %s → 彻底完成后静默 %.1f s\n",
                        segment_no, t, t + 2.0 * quiet_s, quiet_s, claw_action, quiet_s);
            t += 2.0 * quiet_s;
            ++segment_no;
        }
    }
    cli::rule();
    if (claw_enabled) {
        cli::note("第二段、第五段标称值只含两段静默，手爪动作本身耗时实机决定（GRIP 上限 5.5 s，"
                  "SEEK_OPEN 上限 %.0f s）。", 6.0);
    }
    cli::note("四段五次多项式各 %.2f s，峰值速度 = 1.875·Δ/%.2f s。", seg_s, seg_s);
}

} // namespace

// =============================================================================
//  主流程
// =============================================================================
int main(int argc, char** argv) {
    // 只装一套信号处理：hands::install_interrupt_handler() 用 sigaction，
    // 会把 std::signal 注册的处理器覆盖掉。所以统一用 hands::interrupted() 判断。
    hands::install_interrupt_handler();

    Options options;
    const ParseResult parsed = parseOptions(argc, argv, &options);
    if (parsed.exit_now)
        return parsed.exit_code;
    if (!parsed.ok)
        return 1;

    std::printf("=== legs_single_claw 腿臂四关节 + 三指手爪协同控制 ===\n");

    // ── 参数文档 ─────────────────────────────────────────────────
    LegsConfig config;
    try {
        config = loadLegsConfig(options.params_path);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "参数加载失败：%s\n", e.what());
        return 1;
    }
    std::printf("参数文档：%s（%zu 条腿 / %zu 个关节）\n", options.params_path.c_str(),
                config.legs.size(), config.allJoints().size());

    const LegParams* selected = findLeg(config, options.leg_name);
    if (!selected) {
        std::fprintf(stderr, "参数文档里没有腿 \"%s\"。可用：", options.leg_name.c_str());
        for (const LegParams& leg : config.legs)
            std::fprintf(stderr, " %s", leg.name.c_str());
        std::fprintf(stderr, "\n");
        return 1;
    }

    // 拷贝一份再改：编码器串口是运行时覆盖项，不能污染内存里的参数文档。
    LegParams leg_params = *selected;
    if (!options.encoder_device.empty()) {
        for (JointParams& joint : leg_params.joints) {
            if (joint.has_encoder)
                joint.encoder_device = options.encoder_device;
        }
        try {
            leg_params.validate();
        } catch (const std::exception& e) {
            std::fprintf(stderr, "覆盖编码器串口后参数校验失败：%s\n", e.what());
            return 1;
        }
        std::printf("编码器串口已覆盖为 %s\n", options.encoder_device.c_str());
    }

    std::printf("本次运行腿 %s（CAN %s）：\n", leg_params.name.c_str(),
                leg_params.can_interface.c_str());
    for (const JointParams& joint : leg_params.joints)
        std::printf("  %s\n", describeJoint(joint).c_str());

    LegsConfig effective = config;
    for (LegParams& leg : effective.legs) {
        if (leg.name == leg_params.name) {
            leg = leg_params;
            break;
        }
    }
    unsigned same_leg_conflicts = 0;
    for (const std::string& line : effective.encoderSharingConflicts()) {
        if (line.rfind("关节 " + leg_params.name, 0) == 0) {
            if (same_leg_conflicts == 0)
                std::printf("\n⚠ 本腿编码器冲突（同时闭环会失败，必须改参数文档）：\n");
            std::printf("  %s\n", line.c_str());
            ++same_leg_conflicts;
        }
    }

    const std::string& can_interface = leg_params.can_interface;
    if (can_interface.empty()) {
        std::fprintf(stderr, "腿 %s 的 can_interface 为空\n", leg_params.name.c_str());
        return 1;
    }

    // ── 控制节拍 ─────────────────────────────────────────────────
    const double control_hz = leg_params.joints.front().control_hz;
    for (const JointParams& joint : leg_params.joints) {
        if (std::abs(joint.control_hz - control_hz) > 1e-9) {
            std::fprintf(stderr, "关节 %s 的 control_hz=%.3f 与 %s 的 %.3f 不一致\n",
                         joint.name.c_str(), joint.control_hz,
                         leg_params.joints.front().name.c_str(), control_hz);
            return 1;
        }
    }
    if (control_hz <= 0.0) {
        std::fprintf(stderr, "control_hz 必须为正\n");
        return 1;
    }

    std::vector<std::string> joint_names;
    for (const JointParams& joint : leg_params.joints)
        joint_names.push_back(joint.name);

    // ── 六段轨迹 ─────────────────────────────────────────────────
    // 槽位顺序即参数文档顺序：A1/A2/A3/A4 = Y1/P1/P2/Y2
    const double q = 90.0 * kDegToRad;
    const double seg_s = options.seg_seconds;
    SegmentPlan plan[4];
    plan[0].label = "第一段 · 腿臂展开：Y1/Y2 保持 0，P1 0→+90°，P2 0→−90°（手爪保持张开）";
    plan[0].from_rad = {0.0, 0.0, 0.0, 0.0};
    plan[0].to_rad = {0.0, q, -q, 0.0};
    plan[0].duration_s = seg_s;

    plan[1].label = "第三段 · 髋部摆动：Y1 0→+90°，Y2 0→−90°，P1/P2 保持（手爪保持闭合）";
    plan[1].from_rad = {0.0, q, -q, 0.0};
    plan[1].to_rad = {q, q, -q, -q};
    plan[1].duration_s = seg_s;

    plan[2].label = "第四段 · 腿臂收回：P1 +90°→0，P2 −90°→0，Y1/Y2 保持（手爪保持闭合）";
    plan[2].from_rad = {q, q, -q, -q};
    plan[2].to_rad = {q, 0.0, 0.0, -q};
    plan[2].duration_s = seg_s;

    plan[3].label = "第六段 · 髋部回中：Y1 +90°→0，Y2 −90°→0，P1/P2 保持（手爪保持张开）";
    plan[3].from_rad = {q, 0.0, 0.0, -q};
    plan[3].to_rad = {0.0, 0.0, 0.0, 0.0};
    plan[3].duration_s = seg_s;

    const bool claw_enabled = !options.no_claw;

    // 关节限位预检：轨迹端点必须落在限位内，否则第一步就会被保护停机。
    for (const SegmentPlan& seg : plan) {
        for (unsigned slot = 1; slot <= 4; ++slot) {
            if (slot > leg_params.joints.size())
                break;
            const JointParams& joint = leg_params.joints[slot - 1];
            const double from_deg = seg.from_rad[slot - 1] * kRadToDeg;
            const double to_deg = seg.to_rad[slot - 1] * kRadToDeg;
            const double low = std::min(from_deg, to_deg);
            const double high = std::max(from_deg, to_deg);
            if (low < joint.joint_position_min_deg - 1e-6 ||
                high > joint.joint_position_max_deg + 1e-6) {
                std::fprintf(stderr,
                             "轨迹越界：%s 在「%s」要求 [%+.2f°, %+.2f°]，"
                             "而参数文档限位是 [%+.2f°, %+.2f°]\n",
                             joint.name.c_str(), seg.label, low, high,
                             joint.joint_position_min_deg, joint.joint_position_max_deg);
                return 1;
            }
            const double margin = std::min(joint.joint_position_max_deg - high,
                                           low - joint.joint_position_min_deg);
            if (margin < 15.0)
                std::printf("  ⚠ %s 在本段只留 %.1f° 限位余量（%+0.2f° 对 [%+.1f°, %+.1f°]）\n",
                            joint.name.c_str(), margin, high > -low ? high : low,
                            joint.joint_position_min_deg, joint.joint_position_max_deg);
        }
    }

    printPlan(plan, seg_s, options.quiet_seconds, claw_enabled);

    // ── 手爪配置 ─────────────────────────────────────────────────
    hands::ClawConfig claw_config = hands::ClawConfig::forGroup(options.claw_group);
    claw_config.can_channel = options.claw_can;
    claw_config.base_id = static_cast<uint16_t>(options.claw_base_id);
    claw_config.profile_group = options.claw_group;

    if (claw_enabled) {
        cli::section("手爪配置");
        cli::note("CAN 通道   : %s（必须与腿臂 %s 是同一条总线）", claw_config.can_channel.c_str(),
                  can_interface.c_str());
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
        if (claw_config.can_channel != can_interface) {
            cli::note("⚠ 手爪通道 (%s) 与腿臂通道 (%s) 不同，那就不在一条总线上；"
                      "本程序仍会各开各的 socket。",
                      claw_config.can_channel.c_str(), can_interface.c_str());
        }
    }

    std::printf("\n控制频率=%.2f Hz  状态回报=%.0f Hz  腿臂日志=%.0f Hz\n", control_hz, kStatusHz,
                kLogHz);
    std::printf("腿臂日志：%s（每次运行覆盖）\n", options.log_path.c_str());
    if (claw_enabled)
        std::printf("手爪日志：%s（每次运行覆盖）\n", options.claw_log_path.c_str());

    if (options.dry_run) {
        std::printf("\ndry-run：未打开 CAN、未打开编码器、未解抱闸、未运动、未与手爪通讯。\n");
        return 0;
    }

    // ── 构造控制器（此时只登记关节，不打开 CAN）────────────────────
    auto leg = std::make_unique<LegController>(leg_params);
    std::unique_ptr<hands::ClawController> claw;
    std::unique_ptr<hands::ClawLogger> claw_logger;

    Rig rig;
    rig.leg = leg.get();
    rig.names = &joint_names;
    rig.control_hz = control_hz;
    rig.print_divisor = std::max<long long>(1, std::llround(control_hz / kStatusHz));
    rig.claw_enabled = claw_enabled;
    rig.held_target = LegTarget{};

    LegController::PrepareOptions prepare;
    prepare.setStartPositions(std::vector<double>(4, 0.0));
    prepare.enable_probe = options.enable_probe;
    prepare.skip_unlock = options.skip_unlock;
    prepare.zero_encoder = false;   // 真正的取值在下面的人工确认之后再定

    if (options.zero_encoder) {
        if (!waitGate(rig, "ZERO",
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
    if (!leg->selfCheck(prepare, &error)) {
        std::fprintf(stderr, "自检失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("自检通过。当前姿态（尚未解抱闸，电机不出力）：\n");
    printJointStates(leg_params, leg->snapshot());

    // 清错留痕：selfCheck() ⓪ 步对每个关节都发过 0x0B（DLC=1）并复核过 0x0A。
    // 这一段必须打出来 —— 「清了什么、清没清掉」是判断驱动器到底肯不肯出力的第一手证据。
    for (const JointParams& joint : leg_params.joints) {
        JointController* jc = leg->joint(joint.joint_slot);
        if (!jc || jc->clearReport().empty())
            continue;
        std::printf("\n── 关节 %s 开机清错（0x0B）──\n", joint.name.c_str());
        std::printf("%s", jc->clearReport().c_str());
    }

    // 解抱闸前就断电/欠压，是最容易被误判成「参数错」的一类故障：
    // 命令照常写入、反馈照常回读、位移恒为零。这里先把供电和错误位摊开。
    // 注意：本循环只读不写 —— 清错已在 selfCheck() 做过，这里再发 0x0B 只会让两边结论打架。
    for (const JointParams& joint : leg_params.joints) {
        JointController* jc = leg->joint(joint.joint_slot);
        if (!jc)
            continue;
        std::string report;
        if (!jc->diagnosePowerAndFault(&report)) {
            std::fprintf(stderr, "\n%s", report.c_str());
            std::fprintf(stderr,
                         "自检失败：关节 %s 供电或故障状态异常（活动欠压 / 新出现错误位都会让"
                         "驱动器闭锁输出级：命令照常写入、电流恒为零）\n",
                         joint.name.c_str());
            leg->shutdown();
            return 1;
        }
        std::printf("\n%s", report.c_str());
        std::printf("  解抱闸前通道探针    ：%s\n",
                    jc->probeBeforeAlive() ? "有电流（输出级在工作）"
                                           : "无电流（此时是去使能状态的正常表现）");
    }

    if (hands::interrupted()) {
        std::printf("收到中断，未解抱闸。\n");
        leg->shutdown();
        return 2;
    }

    // ── 人工确认门 1：允许解抱闸 ────────────────────────────────
    if (!waitGate(rig, "HOMING",
                  "\n输入 HOMING 解抱闸并准备回 0 位（解抱闸后腿可以手动推动）；其他输入取消：")) {
        std::printf("已取消，未解抱闸，未运动。\n");
        leg->shutdown();
        return 2;
    }

    // ── [2/5] 解抱闸 + 回 0 位规划 ──────────────────────────────
    std::printf("\n[2/5] 解抱闸：写入 0x1C 电流=0（重发 %d 次）、复核 MIT 模式、"
                "逐关节验证出力通道……\n", options.skip_unlock ? 0 : 3);
    if (options.skip_unlock)
        std::printf("  ★ --skip-unlock：本次跳过 0x1C，仅用 MIT 力矩帧（对照实验）\n");
    if (!leg->releaseBrake(&error, options.skip_unlock)) {
        std::fprintf(stderr, "解抱闸失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("解抱闸完成（电机仍未出力，腿可以手动推动）。\n");

    if (!leg->planHoming(&error)) {
        std::fprintf(stderr, "回 0 位规划被拒绝：%s\n"
                             "请按提示人工把腿摆回关节活动范围内，然后重新运行本程序。\n",
                     error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("\n回 0 位规划（尚未运动）：\n");
    printHomingPlan(*leg);

    if (hands::interrupted()) {
        std::printf("收到中断，未开始回 0 位。\n");
        leg->shutdown();
        return 2;
    }

    // ── 人工确认门 2：允许关节开始运动 ──────────────────────────
    if (!waitGate(rig, "START",
                  "\n输入 START 开始慢速回 0 位（请确认上表方向正确、腿周围无人无障碍）；"
                  "其他输入取消：")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        leg->shutdown();
        return 2;
    }

    // ── [3/5] 慢速回 0 位 ───────────────────────────────────────
    std::printf("\n[3/5] 慢速回 0 位：五次多项式轨迹，绝对走最短路径，不绕整周……\n");
    const double homing_total_s = leg->homingDuration();
    auto last_progress_print = Clock::now();
    const bool homing_ok = leg->returnToZero(
        [&](double elapsed_s, double total_s, const std::array<double, 4>& progress) {
            const auto now = Clock::now();
            // 限流到 10Hz：200Hz 全刷会把终端刷爆，也看不出变化。
            if (now - last_progress_print < std::chrono::milliseconds(100) && elapsed_s < total_s)
                return;
            last_progress_print = now;
            const LegFeedback current = leg->snapshot();
            std::printf("\r回 0 位 t=%6.2f/%6.2f s", elapsed_s, total_s);
            for (const JointParams& joint : leg_params.joints) {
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
        leg->shutdown();
        return 1;
    }
    std::printf("回 0 位完成（统一时间轴 %.2f s）。当前姿态：\n", homing_total_s);
    printJointStates(leg_params, leg->snapshot());

    if (hands::interrupted()) {
        std::printf("收到中断，未上电。\n");
        leg->shutdown();
        return 2;
    }

    // ── 人工确认门 3：允许驱动器出力 ────────────────────────────
    if (!waitGate(rig, "ENERGIZE",
                  "\n输入 ENERGIZE 做出力自检并上电（此后电机可以出力）；其他输入取消：")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        leg->shutdown();
        return 2;
    }

    // ── [4/5] 上电 + 放行 + 手爪自检 ────────────────────────────
    std::printf("\n[4/5] 腿臂上电：复核 MIT 模式、出力探针、启动对齐……\n");
    // 回 0 之后实际位置≈0，把「期望起点」显式改成 0，而不是轨迹首点。
    prepare.setStartPositions(std::vector<double>(4, 0.0));
    if (!leg->energize(prepare, &error)) {
        std::fprintf(stderr, "上电/对齐失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("上电完成，4 个关节已在 0 位静止：\n");
    printJointStates(leg_params, leg->snapshot());

    // 先 leg->start() 再开手爪：手爪自检里有几十秒的阻塞往返，
    // 只有腿臂处于 Running 状态，后台线程/待命拍发的 MIT 帧才有效。
    if (!leg->start(&error)) {
        std::fprintf(stderr, "腿部放行失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    rig.leg_running = true;
    rig.held_target = LegTarget{};
    rig.begin = Clock::now();
    rig.previous = rig.begin;
    rig.next_tick = rig.begin;
    std::printf("腿臂已放行（%0.f Hz 保持 0 位）。\n", control_hz);

    if (claw_enabled) {
        claw = std::make_unique<hands::ClawController>(claw_config);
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
            leg->shutdown();
            return 1;
        }
        rig.claw = claw.get();
        rig.claw_open = true;
        // clawSelfCheck 内部自己持有常驻保持线程；它返回后线程会立刻析构，
        // 所以接下来的 claw->stop()（最长 1.5 s）必须再套一层，否则又会超时。
        if (!clawSelfCheck(rig)) {
            std::fprintf(stderr, "手爪自检未通过，已中止（腿臂会被停机）。\n");
            stopClawHeld(rig);
            claw->close();
            rig.claw_open = false;
            leg->shutdown();
            return rig.fatal ? 1 : 2;
        }
    } else {
        std::printf("\n已指定 --no-claw：跳过手爪自检与手爪段落。\n");
    }

    if (rig.fatal || hands::interrupted()) {
        std::printf("中止：%s\n", rig.fatal ? rig.fatal_reason.c_str() : "收到中断");
        if (rig.claw_open) {
            stopClawHeld(rig);
            rig.claw->close();
            rig.claw_open = false;
        }
        leg->shutdown();
        return rig.fatal ? 1 : 2;
    }

    // ── 人工确认门 4：放行六段轨迹 ──────────────────────────────
    if (!waitGate(rig, "RUN",
                  "\n输入 RUN 开始按六段轨迹运动（首段从 0 位出发；请确认腿/手爪周围无人无障碍）；"
                  "其他输入取消：")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        if (rig.claw_open) {
            stopClawHeld(rig);
            rig.claw->close();
            rig.claw_open = false;
        }
        leg->shutdown();
        return 2;
    }
    if (rig.fatal || hands::interrupted()) {
        if (rig.claw_open) {
            stopClawHeld(rig);
            rig.claw->close();
            rig.claw_open = false;
        }
        leg->shutdown();
        return rig.fatal ? 1 : 2;
    }

    // ── [5/5] 日志 + 六段状态机 ─────────────────────────────────
    // 日志文件在放行之前就打开：MIT 模式下驱动器对命令帧有超时判据，
    // 不能把「建目录 + 截断文件 + 写表头」的磁盘 I/O 插在就绪和第一帧力矩之间。
    JointLogger logger(options.log_path, joint_names, kLogHz);
    if (!logger.open(&error)) {
        std::fprintf(stderr, "腿臂日志打开失败：%s\n", error.c_str());
        if (rig.claw_open) {
            stopClawHeld(rig);
            rig.claw->close();
            rig.claw_open = false;
        }
        leg->shutdown();
        return 1;
    }
    rig.logger = &logger;

    if (rig.claw_open) {
        claw_logger = std::make_unique<hands::ClawLogger>(options.claw_log_path,
                                                         claw_config.base_id);
        if (!claw_logger->isOpen()) {
            std::fprintf(stderr, "手爪日志打不开：%s（继续，但不写手爪 CSV）\n",
                         options.claw_log_path.c_str());
            claw_logger.reset();
        }
        rig.claw_logger = claw_logger.get();
    }

    logger.start();
    rig.begin = Clock::now();
    rig.previous = rig.begin;
    rig.next_tick = rig.begin;
    rig.tick = 0;
    rig.claw_beat_countdown = 0;

    std::printf("\n[5/5] 进入 %.0f Hz 控制环，开始六段轨迹（Ctrl-C 立即停机）\n", control_hz);

    bool ok = true;

    // 第一段
    if (ok)
        ok = runQuintic(rig, plan[0]);

    // 第二段：静默 → 闭合 → 静默
    if (ok && claw_enabled) {
        ok = clawQuiet(rig, options.quiet_seconds, "第二段 A · 静默（腿臂保持）");
        if (ok)
            ok = runClawAction(rig, ClawAction::Grip);
        if (ok)
            ok = clawQuiet(rig, options.quiet_seconds, "第二段 B · 闭合后静默");
    }

    // 第三段
    if (ok)
        ok = runQuintic(rig, plan[1]);

    // 第四段
    if (ok)
        ok = runQuintic(rig, plan[2]);

    // 第五段：静默 → 张开 → 静默
    if (ok && claw_enabled) {
        ok = clawQuiet(rig, options.quiet_seconds, "第五段 A · 静默（腿臂保持）");
        if (ok)
            ok = runClawAction(rig, ClawAction::Open);
        if (ok)
            ok = clawQuiet(rig, options.quiet_seconds, "第五段 B · 张开后静默");
    }

    // 第六段
    if (ok)
        ok = runQuintic(rig, plan[3]);

    // ── 收尾 ────────────────────────────────────────────────────
    // 循环实际耗时在停机动作之前取，否则统计里会混进 logger.stop() 与 shutdown() 的耗时。
    const double loop_elapsed_s =
        std::chrono::duration<double>(Clock::now() - rig.begin).count();

    // 先停手爪（保命），再停腿臂；顺序与 claw_menu / leg_claw_cycle 一致。
    if (rig.claw_open) {
        stopClawHeld(rig);
        rig.claw->setLogger(nullptr);
        rig.claw->close();
        rig.claw_open = false;
    }
    if (claw_logger != nullptr) {
        claw_logger->close();
    }
    rig.claw = nullptr;
    rig.claw_logger = nullptr;

    // 先停日志线程再停机：停机过程不再产生有意义的目标值，写进去只会是噪声。
    logger.stop();
    rig.logger = nullptr;
    leg->shutdown();

    std::printf("\n=== 运行结束 ===\n");
    std::printf("控制拍数=%lld  期望 %.1f Hz，实际 %.2f Hz\n", rig.tick, control_hz,
                loop_elapsed_s > 0.0 ? static_cast<double>(rig.tick) / loop_elapsed_s : 0.0);
    std::printf("腿臂日志行数=%llu  →  %s\n", logger.writtenRows(), options.log_path.c_str());
    if (claw_logger != nullptr || claw_enabled)
        std::printf("手爪日志      →  %s\n", options.claw_log_path.c_str());
    std::printf("CAN 统计：%s\n", leg->bus().statsLine().c_str());

    for (const JointParams& joint : leg_params.joints) {
        const JointController* controller = leg->joint(joint.joint_slot);
        if (!controller)
            continue;
        std::printf("  %-3s 未使能帧=%lld  峰值电机电流=%.4f A  峰值关节力矩=%.4f Nm %s\n",
                    joint.name.c_str(), controller->unpoweredFrames(),
                    controller->peakMotorCurrent(), controller->peakJointTorque(),
                    jointStateName(controller->state()));
    }

    if (rig.fatal) {
        std::fprintf(stderr, "运行中止：%s\n", rig.fatal_reason.c_str());
        return 1;
    }
    if (!ok) {
        std::printf("（轨迹未跑完，已停机）\n");
        return 2;
    }
    if (hands::interrupted()) {
        std::printf("（收到中断信号，已停机）\n");
        return 2;
    }
    std::printf("六段轨迹全部完成。\n");
    return 0;
}