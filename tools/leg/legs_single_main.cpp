// 腿部四关节（Y1/P1/P2/Y2）统一闭环控制的测试主程序。
//
// 数据流（与最终交付形态一致，只把「另一个程序的实时下发」换成「CSV 回放」）：
//
//   轨迹源 50Hz ──► 主循环 200Hz 线性插值取目标 ──► LegController::step()
//                                            │        （4 关节各自算 MIT 纯力矩帧）
//                                            ├──► 每 4 拍（=50Hz）打印状态到终端
//                                            └──► 每拍覆盖日志单槽
//                                                      └──► 日志线程 10Hz 落盘 CSV
//
// 五段启动流程，每段之间都要人工敲确认码，绝不会无人确认就让电机出力：
//
//   [1/4] selfCheck()     → 写 MIT 模式、开编码器、等首帧、通道基线探针（不解抱闸、不出力）
//         确认门 HOMING    → 允许解抱闸；解抱闸后腿可以被手动推动
//   [2/4] releaseBrake() → 只松抱闸（0x1C 电流=0 + 复核 0x71），不下发力矩帧
//         planHoming()    → 只读当前角、算时长（不运动），把「要转多少度、多久」摆给人看
//         确认门 START     → 允许关节开始运动
//   [3/4] returnToZero() → 4 个关节同步走五次多项式轨迹回 0 位，实时打印角度与进度
//         确认门 ENERGIZE  → 允许驱动器出力
//   [4/4] energize()     → 复核 MIT 模式 + 出力自检 + 启动对齐（此后电机可以出力）
//         确认门 RUN       → 放行，进入 200Hz 控制环
//   start()              → Ready → Running，开始下发力矩
//
// 本程序不会在无人确认的情况下让电机出力。
#include <algorithm>
#include <cctype>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <iomanip>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "joint_logger.h"
#include "joint_params.h"
#include "leg_controller.h"
#include "trajectory_source.h"

namespace {

using namespace legs_single;

/// 50Hz 状态回报在终端上的刷新频率。最终交付时这里是「按 50Hz 走 CAN/网络发出去」。
constexpr double kStatusHz = 50.0;
/// 日志落盘频率（用户要求 10Hz）。
constexpr double kLogHz = 10.0;

volatile std::sig_atomic_t g_stop_requested = 0;

void onSignal(int) {
    g_stop_requested = 1;
}

std::string trim(const std::string& text) {
    std::size_t begin = 0;
    std::size_t end = text.size();
    while (begin < end && std::isspace(static_cast<unsigned char>(text[begin])) != 0)
        ++begin;
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1])) != 0)
        --end;
    return text.substr(begin, end - begin);
}

std::string upperCase(std::string text) {
    for (char& c : text)
        c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return text;
}

void printUsage() {
    std::printf(
        "用法：legs_single_main [选项]\n"
        "\n"
        "  --params <path>          参数文档（默认自动搜索 legs_joint_params.json）\n"
        "  --trajectory <path>      50Hz 轨迹 CSV（必填，除非 --dry-run）。\n"
        "                           格式 time_s,A1,A2,A3,A4；Xlsx 需先用 Python 转成 CSV\n"
        "  --leg <A|B|C|D>          本次运行哪条腿（默认 A）。本轮只支持单腿\n"
        "  --log <path>             CSV 日志路径（默认 legs_single_log.csv，每次覆盖）\n"
        "  --duration <s>           覆盖轨迹段时长（超过原时长则末点保持）\n"
        "  --hold-end <s>           运动结束后原地保持时间（默认 1.0 s）\n"
        "  --encoder-device <dev>   覆盖本条腿 P 关节的编码器串口（如 /dev/ttyUSB1）\n"
        "  --zero-encoder           P 关节重新标零（会写编码器 Flash，运行前需再敲 ZERO）\n"
        "  --no-probe               跳过通道自检探针（不建议，等于放弃「驱动器能否出力」的判据）\n"
        "  --skip-unlock            跳过 0x1C 电流=0 解抱闸（仅用 MIT 力矩帧，A/B 对照用）\n"
        "  --dry-run                只校验参数与轨迹并打印执行计划，不开 CAN、不发任何帧\n"
        "  --help                   显示本帮助\n"
        "\n"
        "交互确认：自检完成后输入 ENERGIZE 解抱闸，就绪后输入 RUN 开始运动。\n"
        "任何 Ctrl-C / SIGTERM 都会让控制环立刻停机并发停止帧。\n");
}

struct Options {
    std::string params_path = "legs_joint_params.json";
    /// 用户是否显式给了 --params。未给时按 paramsFileCandidates() 自动搜索。
    bool params_path_given = false;
    std::string trajectory_path;
    std::string leg_name = "A";
    std::string log_path = "legs_single_log.csv";
    std::string encoder_device;
    double duration_override = -1.0;
    double hold_end_s = 1.0;
    bool zero_encoder = false;
    bool enable_probe = true;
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

/// 数值开关专用：`atof` 会把 "abc" 静默当成 0，必须显式拦下，否则
/// `--hold-end abc` 会悄悄变成 0，`--duration abc` 会报出误导性的「必须为正数」。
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
        } else if (arg == "--trajectory") {
            if (!takeValue(argc, argv, &i, "--trajectory", &options->trajectory_path))
                return result;
        } else if (arg == "--leg") {
            std::string value;
            if (!takeValue(argc, argv, &i, "--leg", &value))
                return result;
            options->leg_name = upperCase(trim(value));
        } else if (arg == "--log") {
            if (!takeValue(argc, argv, &i, "--log", &options->log_path))
                return result;
        } else if (arg == "--encoder-device") {
            if (!takeValue(argc, argv, &i, "--encoder-device", &options->encoder_device))
                return result;
        } else if (arg == "--duration") {
            if (!takeNumber(argc, argv, &i, "--duration", &options->duration_override))
                return result;
            if (options->duration_override <= 0.0) {
                std::fprintf(stderr, "--duration 必须为正数\n");
                return result;
            }
        } else if (arg == "--hold-end") {
            if (!takeNumber(argc, argv, &i, "--hold-end", &options->hold_end_s))
                return result;
            if (options->hold_end_s < 0.0) {
                std::fprintf(stderr, "--hold-end 不能为负\n");
                return result;
            }
        } else if (arg == "--zero-encoder") {
            options->zero_encoder = true;
        } else if (arg == "--no-probe") {
            options->enable_probe = false;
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

/// 键盘确认门：只有输入指定的词才放行。EOF / 空行 / Ctrl-C 一律视为取消。
bool confirm(const std::string& expected, const std::string& prompt) {
    if (g_stop_requested != 0)
        return false;
    std::printf("%s", prompt.c_str());
    std::fflush(stdout);
    std::string line;
    if (!std::getline(std::cin, line))
        return false;
    return upperCase(trim(line)) == expected;
}

const LegParams* findLeg(const LegsConfig& config, const std::string& name) {
    for (const LegParams& leg : config.legs) {
        if (leg.name == name)
            return &leg;
    }
    return nullptr;
}

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

void printJointStates(const LegParams& params, const LegFeedback& feedback) {
    for (const JointParams& joint : params.joints) {
        const unsigned slot = joint.joint_slot;
        if (slot < 1 || slot > 4)
            continue;
        const JointFeedback& fb = feedback.joints[slot - 1];
        std::printf("  %-3s 位置 %+9.5f rad（%+8.3f deg）  速度 %+8.4f rad/s"
                    "  电机电流 %+7.4f A  反馈 %s\n",
                    joint.name.c_str(), fb.position_rad,
                    fb.position_rad * kRadToDeg, fb.velocity_rad_s,
                    fb.motor_current_a, fb.valid ? "有效" : "无效");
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

} // namespace

int main(int argc, char** argv) {
    std::signal(SIGINT, onSignal);
    std::signal(SIGTERM, onSignal);

    Options options;
    const ParseResult parsed = parseOptions(argc, argv, &options);
    if (parsed.exit_now)
        return parsed.exit_code;
    if (!parsed.ok)
        return 1;

    std::printf("=== legs_single 单腿四关节 MIT 闭环测试 ===\n");

    if (options.trajectory_path.empty()) {
        std::fprintf(stderr,
                     "缺少 --trajectory。本轮用 CSV 回放代替 50Hz 实时下发，"
                     "Xlsx 请先用 Python 转成 time_s,A1,A2,A3,A4 的 CSV。\n");
        return 1;
    }

    // ── 参数文档 ────────────────────────────────────────────────────────
    // 未显式给 --params 时按 paramsFileCandidates() 回退自动搜索，避免「不在项目根运行就找不到文档」。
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

    // 同腿两个 P 关节共用同一串口 + 同一地址 → 同时闭环会互相踩应答。
    // 这里只提示不拦：实机上两个编码器地址本来就不同，用户自己维护参数文档。
    // 注意要用「覆盖后的参数」去算，否则命令行改了串口，提示里还是旧路径。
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

    // ── 轨迹 ────────────────────────────────────────────────────────────
    // CSV 的 4 个关节列必须与本腿的关节名逐列一致（A1/A2/A3/A4），
    // 传进 CsvTrajectorySource 后它会做严格比对，防止张冠李戴。
    std::vector<std::string> expected_columns;
    for (const JointParams& joint : leg_params.joints)
        expected_columns.push_back(joint.name);

    CsvTrajectorySource trajectory(options.trajectory_path, expected_columns);
    std::string error;
    if (!trajectory.load(&error)) {
        std::fprintf(stderr, "轨迹加载失败：%s\n", error.c_str());
        return 1;
    }
    const std::vector<double> initial = trajectory.initialPositions();
    const std::vector<double> final_positions = trajectory.finalPositions();
    if (initial.size() != 4 || final_positions.size() != 4) {
        std::fprintf(stderr, "轨迹必须正好包含 4 个关节列，实际起/终点各 %zu / %zu 个\n",
                     initial.size(), final_positions.size());
        return 1;
    }

    std::printf("\n轨迹：%s\n  行数=%zu  时长=%.4f s  标称采样率=%.2f Hz\n"
                "  起点 / 终点（rad）：\n",
                options.trajectory_path.c_str(), trajectory.rowCount(), trajectory.duration(),
                trajectory.sampleHz());
    for (std::size_t i = 0; i < 4; ++i) {
        std::printf("    %-3s %+9.5f → %+9.5f\n", expected_columns[i].c_str(), initial[i],
                    final_positions[i]);
    }

    // 控制节拍由参数文档给（16 个关节都是 200Hz）。若同腿关节不一致，
    // 说明参数文档被改坏了，宁可当场报错也不要跑出一个混拍的环。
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

    const double trajectory_span =
        (options.duration_override > 0.0) ? options.duration_override : trajectory.duration();
    const double run_span = trajectory_span + options.hold_end_s;

    std::printf("控制频率=%.2f Hz  状态回报=%.0f Hz  日志=%.0f Hz\n", control_hz, kStatusHz,
                kLogHz);
    std::printf("运行时长：轨迹 %.3f s + 末点保持 %.3f s = %.3f s\n", trajectory_span,
                options.hold_end_s, run_span);
    std::printf("日志：%s（每次运行覆盖）\n", options.log_path.c_str());

    if (options.dry_run) {
        std::printf("\ndry-run：未打开 CAN、未打开编码器、未解抱闸、未运动。\n");
        return 0;
    }

    // ── 构造腿控制器（此时只登记关节，不打开 CAN）──────────────────────
    auto leg = std::make_unique<LegController>(leg_params);

    LegController::PrepareOptions prepare;
    prepare.setStartPositions(initial);
    prepare.enable_probe = options.enable_probe;
    prepare.skip_unlock = options.skip_unlock;
    prepare.zero_encoder = false; // 真正的取值在下面的人工确认之后再定

    // 标零会写编码器 Flash，必须单独确认，而不是靠一个命令行开关悄悄写下去。
    if (options.zero_encoder) {
        if (!confirm("ZERO",
                     "是否重新标定编码器 0 点？标零会写入编码器 Flash。\n"
                     "输入 ZERO=重新标零，其他输入沿用已有零点：")) {
            std::printf("已取消标零，沿用已有零点。\n");
        } else {
            prepare.zero_encoder = true;
        }
    } else {
        std::printf("不重新标零（沿用编码器已有零点）。\n");
    }

    // ── 第一段：自检（不解抱闸、电机不出力）──────────────────────────────
    std::printf("\n[1/4] 自检：写 MIT 模式、打开编码器、等首帧、通道基线探针……\n");
    if (!leg->selfCheck(prepare, &error)) {
        std::fprintf(stderr, "自检失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("自检通过。当前姿态（尚未解抱闸，电机不出力）：\n");
    const LegFeedback self_checked_snapshot = leg->snapshot();
    printJointStates(leg_params, self_checked_snapshot);

    // 清错留痕：selfCheck() ⓪ 步对每个关节都发过 0x0B（DLC=1）并复核过 0x0A。
    // 这一段必须打出来 —— 「清了什么、清没清掉」是判断驱动器到底肯不肯出力的第一手证据，
    // 不打印的话下次再遇到「电流恒为零」又得从头猜。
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
        std::printf("  解抱闸前通道探针  ：%s\n",
                    jc->probeBeforeAlive() ? "有电流（输出级在工作）"
                                           : "无电流（此时是去使能状态的正常表现）");
    }

    if (g_stop_requested != 0) {
        std::printf("收到中断，未解抱闸。\n");
        leg->shutdown();
        return 2;
    }

    // ── 人工确认门 1：允许解抱闸 ─────────────────────────────────────────
    if (!confirm("HOMING",
                 "\n输入 HOMING 解抱闸并准备回 0 位（解抱闸后腿可以手动推动）；其他输入取消：")) {
        std::printf("已取消，未解抱闸，未运动。\n");
        leg->shutdown();
        return 2;
    }

    // ── 第二段：解抱闸（只松抱闸，不下发力矩帧，关节不会主动运动）──────────
    std::printf("\n[2/4] 解抱闸：写入 0x1C 电流=0（重发 %d 次）、复核 MIT 模式、"
                "逐关节验证出力通道……\n", options.skip_unlock ? 0 : 3);
    if (options.skip_unlock)
        std::printf("  ★ --skip-unlock：本次跳过 0x1C，仅用 MIT 力矩帧（对照实验）\n");
    if (!leg->releaseBrake(&error, options.skip_unlock)) {
        std::fprintf(stderr, "解抱闸失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("解抱闸完成（电机仍未出力，腿可以手动推动）。\n");

    // 规划回 0 位只是读当前角 + 算时长，不产生任何运动，所以放在确认门之前，
    // 让人在真正动之前先看清「要转多少度、大概多久、方向哪边」。
    if (!leg->planHoming(&error)) {
        std::fprintf(stderr, "回 0 位规划被拒绝：%s\n"
                             "请按提示人工把腿摆回关节活动范围内，然后重新运行本程序。\n",
                     error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("\n回 0 位规划（尚未运动）：\n");
    printHomingPlan(*leg);

    if (g_stop_requested != 0) {
        std::printf("收到中断，未开始回 0 位。\n");
        leg->shutdown();
        return 2;
    }

    // ── 人工确认门 2：允许关节开始运动 ───────────────────────────────────
    if (!confirm("START",
                 "\n输入 START 开始慢速回 0 位（请确认上表方向正确、腿周围无人无障碍）；"
                 "其他输入取消：")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        leg->shutdown();
        return 2;
    }

    // ── 第三段：慢速回 0 位（四次关节同步，实时打印角度与进度）────────────
    std::printf("\n[3/4] 慢速回 0 位：五次多项式轨迹，绝对走最短路径，不绕整周……\n");
    const double homing_total_s = leg->homingDuration();
    auto last_progress_print = std::chrono::steady_clock::now();
    const bool homing_ok = leg->returnToZero(
        [&](double elapsed_s, double total_s, const std::array<double, 4>& progress) {
            const auto now = std::chrono::steady_clock::now();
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

    if (g_stop_requested != 0) {
        std::printf("收到中断，未上电。\n");
        leg->shutdown();
        return 2;
    }

    // ── 人工确认门 3：允许驱动器出力 ─────────────────────────────────────
    if (!confirm("ENERGIZE",
                 "\n输入 ENERGIZE 做出力自检并上电（此后电机可以出力）；其他输入取消：")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        leg->shutdown();
        return 2;
    }

    // ── 第四段：出力自检 + 启动对齐 ──────────────────────────────────────
    std::printf("\n[4/4] 上电：复核 MIT 模式、出力探针、启动对齐……\n");
    // 回 0 之后实际位置≈0，这里把「期望起点」显式改成 0，而不是沿用轨迹首点：
    // 否则轨迹首点不是 0 时，启动对齐会误报失败，让人误以为回 0 没走准。
    prepare.setStartPositions(std::vector<double>(4, 0.0));
    if (!leg->energize(prepare, &error)) {
        std::fprintf(stderr, "上电/对齐失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    std::printf("上电完成，4 个关节已回到 0 位并静止：\n");
    printJointStates(leg_params, leg->snapshot());

    // ── 人工确认门 4：放行 ───────────────────────────────────────────────
    if (!confirm("RUN",
                 "\n输入 RUN 开始按轨迹运动（轨迹首点必须≈0，否则一启动就会触发跟踪超差）；"
                 "其他输入取消：")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        leg->shutdown();
        return 2;
    }

    // 日志文件在放行之前就打开：MIT 模式下驱动器对命令帧有超时判据，
    // 不能把「建目录 + 截断文件 + 写表头」的磁盘 I/O 插在就绪和第一帧力矩之间。
    JointLogger logger(options.log_path, expected_columns, kLogHz);
    if (!logger.open(&error)) {
        std::fprintf(stderr, "日志打开失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }

    if (!leg->start(&error)) {
        std::fprintf(stderr, "放行失败：%s\n", error.c_str());
        leg->shutdown();
        return 1;
    }
    logger.start();

    std::printf("\n进入 %.0f Hz 控制环，运行 %.3f s（Ctrl-C 立即停机）\n\n", control_hz,
                run_span);

    // ── 200Hz 控制环 ────────────────────────────────────────────────────
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / control_hz));
    const long long print_divisor =
        std::max<long long>(1, static_cast<long long>(std::llround(control_hz / kStatusHz)));

    const auto begin = Clock::now();
    auto previous = begin;
    auto next_tick = begin;
    long long tick = 0;
    bool fault = false;

    while (g_stop_requested == 0) {
        next_tick += period;
        std::this_thread::sleep_until(next_tick);

        const auto now = Clock::now();
        // 调度被抢占导致落后超过 5 个周期时重新对齐，否则会连发一串帧去「补课」。
        if (next_tick + period * 5 < now)
            next_tick = now;

        const double loop_dt = std::chrono::duration<double>(now - previous).count();
        previous = now;
        const double loop_time_s = std::chrono::duration<double>(now - begin).count();
        if (loop_time_s >= run_span)
            break;

        // 轨迹源内部做线性插值，所以 200Hz 每拍都取一次即可：
        // 目标连续、斜率一致，不必强行每 4 拍才更新一次（那会引入 20 ms 的零阶保持）。
        const TrajectorySample sample = trajectory.sample(loop_time_s);
        if (sample.size() != 4) {
            std::fprintf(stderr, "\n轨迹采样返回 %zu 个关节，期望 4 个\n", sample.size());
            fault = true;
            break;
        }

        LegTarget target;
        for (unsigned slot = 1; slot <= 4; ++slot)
            target.at(slot) = sample[slot - 1];

        LegFeedback feedback;
        LegTelemetry telemetry;
        if (!leg->step(target, loop_dt, &feedback, &telemetry)) {
            std::string reason;
            leg->faulted(&reason);
            std::printf("\n[保护停机] %s\n", reason.c_str());
            fault = true;
            break;
        }

        // 日志：控制环只覆盖单槽，落盘由 logger 自己的 10Hz 线程完成。
        std::vector<JointLogRow> rows(4);
        for (unsigned slot = 1; slot <= 4; ++slot) {
            const std::size_t index = slot - 1;
            rows[index].target_position_rad = target.at(slot).position_rad;
            rows[index].actual_position_rad = feedback.at(slot).position_rad;
            rows[index].actual_motor_position_rad = feedback.at(slot).motor_position_rad;
            rows[index].actual_velocity_rad_s = feedback.at(slot).velocity_rad_s;
            rows[index].safe_motor_torque_nm = telemetry.at(slot).safe_motor_torque_nm;
        }
        logger.update(loop_time_s, rows);

        // 50Hz 状态回报。最终交付时这里替换成 CAN/网络发送，字段保持不变。
        if (tick % print_divisor == 0) {
            std::printf("\rt=%7.3f", loop_time_s);
            for (unsigned slot = 1; slot <= 4; ++slot) {
                std::printf(" | %s %+8.4f/%+8.4f", expected_columns[slot - 1].c_str(),
                            target.at(slot).position_rad, feedback.at(slot).position_rad);
            }
            std::fflush(stdout);
        }
        ++tick;
    }

    std::printf("\n");

    // ── 收尾 ────────────────────────────────────────────────────────────
    // 循环实际耗时在停机动作之前取，否则统计里会混进 logger.stop() 与 shutdown() 的耗时。
    const double loop_elapsed_s = std::chrono::duration<double>(Clock::now() - begin).count();

    // 先停日志线程再停机：停机过程不再产生有意义的目标值，写进去只会是噪声。
    logger.stop();
    leg->shutdown();

    std::printf("\n=== 运行结束 ===\n");
    std::printf("控制拍数=%lld  期望 %.1f Hz，实际 %.2f Hz\n", tick, control_hz,
                loop_elapsed_s > 0.0 ? static_cast<double>(tick) / loop_elapsed_s : 0.0);
    std::printf("日志行数=%llu  →  %s\n", logger.writtenRows(), options.log_path.c_str());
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

    if (fault)
        return 1;
    if (g_stop_requested != 0) {
        std::printf("（收到中断信号，已停机）\n");
        return 2;
    }
    return 0;
}