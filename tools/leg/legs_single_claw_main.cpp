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
//    2. 每个危险动作前都有就地确认（关节确认 y / 手爪确认 y / RUN）；
//       关节确认后连续完成 解抱闸 → 回 0 位 → 上电出力，中途不再停手。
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

#include "joint_params.h"
#include "leg_bringup.h"
#include "leg_controller.h"
#include "single_leg.h"

#include "hands2can/claw_codec.h"
#include "hands2can/claw_protocol.h"
#include "hands_motorctl_module/claw_config.h"
#include "tools/cli_common.h"
#include "tools/time_util.h"

namespace {

using namespace legs_single;
using namespace leg_bringup;

namespace cli = hands::cli;
namespace proto = hands2can;

constexpr double kLogHz = 10.0;
constexpr double kStatusHz = 50.0;
constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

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
        "  --params <path>        关节参数文档（默认自动搜索 legs_joint_params.json）\n"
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
        "交互确认：关节开始前输入 y（解抱闸 → 回 0 位 → 上电出力连续完成），\n"
        "手爪开始前再输入 y（张开到限位并标零），自检完成后输入 RUN 开始运动。\n");
}

struct Options {
    std::string params_path = "legs_joint_params.json";
    /// 用户是否显式给了 --params。未给时按 paramsFileCandidates() 自动搜索。
    bool params_path_given = false;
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
            options->params_path_given = true;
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

// =============================================================================
//  控制块：一律走 SingleLeg::tick()，日志 / 手爪心跳 / 状态行都由类内部处理
// =============================================================================

/// 控制环的固定周期步进器：绝对时刻 sleep_until + 落后重对齐（不补发）。
class TickClock {
public:
    explicit TickClock(double hz)
        : period_(std::chrono::duration_cast<Clock::duration>(
              std::chrono::duration<double>(hz > 0.0 ? 1.0 / hz : 0.005))),
          reacquire_(period_ * 5),
          next_(Clock::now()) {}

    /// 睡到下一个周期点，返回刚才这一拍实际用的周期（秒）。
    double wait() {
        next_ += period_;
        std::this_thread::sleep_until(next_);
        const auto now = Clock::now();
        if (next_ + reacquire_ < now)
            next_ = now;
        const double dt = std::chrono::duration<double>(now - previous_).count();
        previous_ = now;
        return dt > 0.0 ? dt : std::chrono::duration<double>(period_).count();
    }

    Clock::time_point previous() const { return previous_; }

private:
    Clock::duration period_;
    Clock::duration reacquire_;
    Clock::time_point next_;
    Clock::time_point previous_ = Clock::now();
};

/// 跑一个有界控制块：从 0 到 span 秒，每拍按 target_at(t_local) 下发。
/// 返回 false 表示触发保护停机或收到中断。
bool runBlock(SingleLeg& leg, double span,
              const std::function<void(double, LegTarget*)>& target_at) {
    if (span <= 0.0)
        return !leg.fatal();

    TickClock clock(leg.controlHz());
    const Clock::time_point block_begin = Clock::now();

    while (!leg.fatal() && !hands::interrupted()) {
        const double dt = clock.wait();
        const double t_local = std::chrono::duration<double>(Clock::now() - block_begin).count();
        if (t_local >= span)
            break;

        LegTarget target;
        target_at(t_local, &target);
        if (!leg.tick(target, dt, t_local, nullptr, nullptr))
            break;
    }
    return !leg.fatal() && !hands::interrupted();
}

bool runQuintic(SingleLeg& leg, const SegmentPlan& seg) {
    cli::section(seg.label);
    cli::note("时长 %.2f s，五次多项式（首末速度/加速度均为 0）", seg.duration_s);
    const std::vector<std::string>& names = leg.jointNames();
    for (unsigned slot = 1; slot <= 4; ++slot) {
        std::printf("    %-3s %+9.3f° → %+9.3f°\n",
                    slot <= names.size() ? names[slot - 1].c_str() : "?",
                    seg.from_rad[slot - 1] * kRadToDeg, seg.to_rad[slot - 1] * kRadToDeg);
    }
    if (leg.fatal() || hands::interrupted())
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
    return runBlock(leg, seg.duration_s, target_at);
}

/// 手爪动作前后的「静默」块：腿臂全部保持当前位置，手爪只喂心跳 + 收反馈写日志。
/// 走 runBlock 的空目标，日志与控制周期和正常段完全一致。
bool clawQuiet(SingleLeg& leg, double seconds, const char* label) {
    if (seconds <= 0.0)
        return !leg.fatal();
    cli::section(label);
    cli::note("腿臂四关节保持不动 %.2f s", seconds);

    const LegTarget held = leg.rig().held_target;
    return runBlock(leg, seconds, [held](double, LegTarget* target) { *target = held; });
}

/// 在控制环里边保持腿臂边等某个条件成立，最多等 max_seconds。
/// 返回 false 表示保护停机、中断或超时。
bool runWhile(SingleLeg& leg, const std::function<bool(SingleLeg&)>& done,
              double max_seconds = 60.0) {
    TickClock clock(leg.controlHz());
    const Clock::time_point begin = Clock::now();
    const LegTarget held = leg.rig().held_target;

    while (!leg.fatal() && !hands::interrupted()) {
        if (done(leg))
            break;
        const double elapsed = std::chrono::duration<double>(Clock::now() - begin).count();
        if (elapsed >= max_seconds) {
            std::printf("\n[超时] 等待条件超过 %.1f s\n", max_seconds);
            return false;
        }
        const double dt = clock.wait();
        if (!leg.tick(held, dt, leg.elapsedS(), nullptr, nullptr))
            break;
    }
    return !leg.fatal() && !hands::interrupted();
}

/// 手爪动作段：先把动作排给 worker 线程，再在同一个控制环里边走边等它结束。
///
/// 关键点：SingleLeg 的手爪动作是异步的，主线程不能停 tick —— 一停腿臂就掉帧进
/// 不可恢复的 Faulted。所以这里跑一个空目标的 runBlock，每拍检查 clawBusy()。
bool runClawAction(SingleLeg& leg, int code) {
    const bool grip = (code < 0);
    const char* what = grip ? "闭合" : "张开";
    cli::section(grip ? "第二段 · 手爪闭合（GRIP 0x0D）"
                      : "第五段 · 手爪张开（SEEK_OPEN 0x0A，三路同帧同步）");

    if (!leg.clawEnabled()) {
        cli::note("已用 --no-claw 关闭手爪，跳过本段");
        return !leg.fatal();
    }

    const hands::ClawConfig& cfg = leg.clawConfig();
    cli::note("腿臂四关节保持不动，手爪%s：关节运动不受影响，时间轴不暂停", what);
    cli::note("方向切换前静默 %.2f s，动作结束后再静默 %.2f s",
              cfg.direction_settle_s, 0.4);

    if (!leg.requestClawAction(code)) {
        cli::note("★ 手爪动作下发失败（手爪未使能或尚未打开）");
        return false;
    }

    const auto action_begin = Clock::now();
    const bool ok = runWhile(leg, [](SingleLeg& l) { return l.clawBusy(); });
    const double spent = std::chrono::duration<double>(Clock::now() - action_begin).count();

    if (!ok)
        return false;
    if (leg.lastClawOk()) {
        std::printf("  ✓ 三指已%s（耗时 %.2f s）\n", what, spent);
        return true;
    }
    std::printf("  ✗ 三指%s未成功（耗时 %.2f s）\n", what, spent);
    return false;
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

    // 未显式给 --params 时按 paramsFileCandidates() 回退自动搜索，
    // 避免「不在项目根运行就找不到文档」。必须在构造 SingleLeg 之前做完。
    if (!options.params_path_given) {
        const std::string located = locateParamsFile();
        if (located.empty()) {
            std::fprintf(stderr, "找不到参数文档，已依次尝试：%s\n",
                         describeParamsSearch().c_str());
            std::fprintf(stderr, "请从项目根运行，或用 --params <path> 显式指定。\n");
            return 1;
        }
        options.params_path = located;
    }

    const bool claw_enabled = !options.no_claw;

    // ── 构造 SingleLeg（此时只登记关节，不打开 CAN、不开编码器串口）──
    SingleLeg::Options leg_options;
    leg_options.params_path = options.params_path;
    leg_options.leg_name = options.leg_name;
    leg_options.claw_enabled = claw_enabled;
    leg_options.claw_can = options.claw_can;
    leg_options.claw_base_id = options.claw_base_id;
    leg_options.claw_group = options.claw_group;
    leg_options.encoder_device = options.encoder_device;
    leg_options.log_path = options.log_path;
    leg_options.claw_log_path = options.claw_log_path;
    leg_options.log_hz = kLogHz;
    leg_options.control_hz = 0.0;      // 0 = 取参数文档里的 control_hz
    leg_options.status_hz = kStatusHz;
    leg_options.print_status = true;
    leg_options.bringup.enable_probe = options.enable_probe;
    leg_options.bringup.skip_unlock = options.skip_unlock;
    leg_options.bringup.zero_encoder = options.zero_encoder;
    // 「手爪配置」段在下面（dry-run 之前）单独打印，自检里不再重复
    leg_options.bringup.print_claw_config = false;

    std::unique_ptr<SingleLeg> leg_holder;
    try {
        leg_holder = std::make_unique<SingleLeg>(leg_options);
    } catch (const std::exception& e) {
        std::fprintf(stderr, "%s\n", e.what());
        return 1;
    }
    SingleLeg& leg = *leg_holder;

    const LegParams& leg_params = leg.params();
    const double control_hz = leg.controlHz();
    const std::string& can_interface = leg_params.can_interface;

    std::printf("参数文档：%s\n", options.params_path.c_str());
    std::printf("本次运行腿 %s（CAN %s）：\n", leg_params.name.c_str(), can_interface.c_str());
    for (const JointParams& joint : leg_params.joints)
        std::printf("  %s\n", describeJoint(joint).c_str());
    if (!options.encoder_device.empty())
        std::printf("编码器串口已覆盖为 %s\n", options.encoder_device.c_str());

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

    // ── 手爪配置（dry-run 也要打印，供上机前核对）──────────────────
    if (claw_enabled) {
        const hands::ClawConfig preview =
            leg_bringup::makeClawConfig(options.claw_can.empty() ? can_interface : options.claw_can,
                                        options.claw_base_id, options.claw_group);
        cli::section("手爪配置");
        cli::note("CAN 通道   : %s（必须与腿臂 %s 是同一条总线）", preview.can_channel.c_str(),
                  can_interface.c_str());
        cli::note("基地址     : %u（占用 ID %u..%u）", static_cast<unsigned>(preview.base_id),
                  static_cast<unsigned>(preview.base_id),
                  static_cast<unsigned>(preview.base_id) + 5U);
        cli::note("profile    : group %d（group 1 的 min_pwm == max_pwm == 100‰，"
                  "带机械负载可能转不动）", preview.profile_group);
        cli::note("心跳       : %.2f s（固件看门狗 %.0f ms）", preview.heartbeat_s,
                  static_cast<double>(preview.command_watchdog_ms));
        cli::note("腿臂 ID 1..4 与手爪 ID %u..%u 不冲突",
                  static_cast<unsigned>(preview.base_id),
                  static_cast<unsigned>(preview.base_id) + 5U);
        if (preview.can_channel != can_interface) {
            cli::note("⚠ 手爪通道 (%s) 与腿臂通道 (%s) 不同，那就不在一条总线上；"
                      "本程序仍会各开各的 socket。",
                      preview.can_channel.c_str(), can_interface.c_str());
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

    // ── 开机自检（腿臂自检 → 解抱闸 → 回 0 位 → 上电放行 → 手爪自检）──
    // 返回成功后 SingleLeg 自动进入待命保活，腿臂持续收到 MIT 帧、手爪持续收到心跳。
    std::string error;
    const leg_bringup::BringUpResult bringup = leg.bringUp();
    if (bringup.exit_code != 0) {
        if (!bringup.message.empty())
            std::fprintf(stderr, "%s\n", bringup.message.c_str());
        return bringup.exit_code;
    }
    // ── 人工确认门：放行六段轨迹（自检流程之后唯一剩的一道门）────
    // 此时 SingleLeg 处于待命保活态：腿臂持续收 MIT 帧，手爪持续收心跳，
    // 所以等待用户输入多久都不会掉帧。
    if (!waitGate(leg.rig(), "RUN",
                  "\n输入 RUN 开始按六段轨迹运动（首段从 0 位出发；请确认腿/手爪周围无人无障碍）；"
                  "其他输入取消：")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        leg.shutdown();
        return 2;
    }
    if (leg.fatal() || hands::interrupted()) {
        const bool was_fatal = leg.fatal();
        if (was_fatal)
            std::fprintf(stderr, "自检/放行期间出错：%s\n", leg.fatalReason().c_str());
        leg.shutdown();
        return was_fatal ? 1 : 2;
    }

    // ── [5/5] 日志 + 六段状态机 ─────────────────────────────────
    // beginRun() 内部先打开日志（建目录 / 截断 / 写表头）再停待命线程，
    // 磁盘 I/O 不会插在「就绪」和第一帧力矩之间。
    if (!leg.beginRun(&error)) {
        std::fprintf(stderr, "腿臂日志打开失败：%s\n", error.c_str());
        leg.shutdown();
        return 1;
    }

    std::printf("\n[5/5] 进入 %.0f Hz 控制环，开始六段轨迹（Ctrl-C 立即停机）\n", control_hz);

    bool ok = true;

    // 第一段
    if (ok)
        ok = runQuintic(leg, plan[0]);

    // 第二段：静默 → 闭合 → 静默
    if (ok && claw_enabled) {
        ok = clawQuiet(leg, options.quiet_seconds, "第二段 A · 静默（腿臂保持）");
        if (ok)
            ok = runClawAction(leg, -1);
        if (ok)
            ok = clawQuiet(leg, options.quiet_seconds, "第二段 B · 闭合后静默");
    }

    // 第三段
    if (ok)
        ok = runQuintic(leg, plan[1]);

    // 第四段
    if (ok)
        ok = runQuintic(leg, plan[2]);

    // 第五段：静默 → 张开 → 静默
    if (ok && claw_enabled) {
        ok = clawQuiet(leg, options.quiet_seconds, "第五段 A · 静默（腿臂保持）");
        if (ok)
            ok = runClawAction(leg, +1);
        if (ok)
            ok = clawQuiet(leg, options.quiet_seconds, "第五段 B · 张开后静默");
    }

    // 第六段
    if (ok)
        ok = runQuintic(leg, plan[3]);

    // ── 收尾 ────────────────────────────────────────────────────
    // 循环实际耗时在停机动作之前取，否则统计里会混进 shutdown 的耗时。
    const double loop_elapsed_s = leg.elapsedS();
    const long long ticks = leg.rig().tick;
    const unsigned long long log_rows = leg.loggedRows();

    // endRun() 内部：掐断未完成的手爪动作 → 停手爪 → 重启待命保活 → 关日志。
    leg.endRun();
    leg.shutdown();

    std::printf("\n=== 运行结束 ===\n");
    std::printf("控制拍数=%lld  期望 %.1f Hz，实际 %.2f Hz\n", ticks, control_hz,
                loop_elapsed_s > 0.0 ? static_cast<double>(ticks) / loop_elapsed_s : 0.0);
    std::printf("腿臂日志行数=%llu  →  %s\n", log_rows, options.log_path.c_str());
    if (claw_enabled)
        std::printf("手爪日志      →  %s\n", options.claw_log_path.c_str());
    std::printf("CAN 统计：%s\n", leg.leg().bus().statsLine().c_str());

    for (const JointParams& joint : leg_params.joints) {
        const JointController* controller = leg.leg().joint(joint.joint_slot);
        if (!controller)
            continue;
        std::printf("  %-3s 未使能帧=%lld  峰值电机电流=%.4f A  峰值关节力矩=%.4f Nm %s\n",
                    joint.name.c_str(), controller->unpoweredFrames(),
                    controller->peakMotorCurrent(), controller->peakJointTorque(),
                    jointStateName(controller->state()));
    }

    if (leg.fatal()) {
        std::fprintf(stderr, "运行中止：%s\n", leg.fatalReason().c_str());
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
