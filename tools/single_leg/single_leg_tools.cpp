/**
 * @file single_leg_tools.cpp
 * @brief 单腿（A~D）调试工具集 —— 把 legs_single_main.cpp / legs_single_claw_main.cpp
 *        里最常用的两个流程抽成纯交互入口。
 *
 * 两个功能：
 *   1. 开机自检 —— 只做通信诊断与 CAN 通道探针，成功后立即退出，不解抱闸、不运动；
 *   2. 腿臂回 0 位 —— 完整复刻 legs_single_claw_main 的回零路径：
 *        selfCheck → releaseBrake → planHoming → 打印回零计划
 *        → 人工确认 y → returnToZero → shutdown
 *
 * CAN 接口、4 个关节的 MIT 参数、关节限位、回零速度全部来自
 * legs_joint_params.json 里对应腿的记录，不再硬编码。
 *
 * 安全底线（任何时候都不越过）：
 *   - 功能 1 全程 skip_unlock=true，永不解抱闸、永不进入出力状态；
 *   - 功能 2 在解抱闸与开始运动前各有一道人工确认门，必须输入 y 或 Y 后回车
 *     才会继续，其它任意输入（含空回车）一律取消；
 *   - 回零轨迹由 LegController::returnToZero 内部按各关节
 *     homing_velocity_deg_per_s 与关节限位规划，本工具不自行生成轨迹。
 */

#include <array>
#include <chrono>
#include <cctype>
#include <cstdio>
#include <iostream>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "leg_controller.h"
#include "joint_params.h"

namespace {

constexpr double kRadToDeg = 57.295779513082320877;

std::string trim(const std::string& text) {
    std::size_t begin = 0;
    std::size_t end = text.size();
    while (begin < end && std::isspace(static_cast<unsigned char>(text[begin]))) ++begin;
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) --end;
    return text.substr(begin, end - begin);
}

std::string upperCase(std::string text) {
    for (char& c : text) c = static_cast<char>(std::toupper(static_cast<unsigned char>(c)));
    return text;
}

/// 读一整行；EOF 返回空串。
std::string readLine(const char* prompt) {
    if (prompt != nullptr && prompt[0] != '\0') {
        std::printf("%s", prompt);
        std::fflush(stdout);
    }
    std::string line;
    if (!std::getline(std::cin, line)) return std::string();
    return trim(line);
}

int readInt(const char* prompt, int def) {
    const std::string line = readLine(prompt);
    if (line.empty()) return def;
    try {
        return std::stoi(line);
    } catch (...) {
        return def;
    }
}

/// 危险动作前的人工确认：必须输入 y 或 Y 后回车才返回 true。
/// 空回车、其它任意输入、输入流已结束一律视为取消。
bool confirmYes(const char* warning) {
    std::printf("%s\n", warning);
    const std::string line = readLine("如确认执行，请输入 y 后回车（其它任意输入即取消）：");
    if (line == "y" || line == "Y") return true;
    if (line.empty()) {
        std::printf("未输入任何内容，已取消。\n");
    } else {
        std::printf("输入 \"%s\" 不等于 y，已取消。\n", line.c_str());
    }
    return false;
}

/// 依次尝试几个常见位置参数文档，返回第一个存在的；都找不到返回空串。
std::string locateParamsFile() {
    return legs_single::locateParamsFile();
}

const legs_single::LegParams* findLeg(const legs_single::LegsConfig& config,
                                      const std::string& name) {
    for (const legs_single::LegParams& leg : config.legs) {
        if (leg.name == name) return &leg;
    }
    return nullptr;
}

void printCanChecklist(const std::string& channel) {
    std::printf("  排查清单：\n");
    std::printf("    1) 由你自己执行，确认总线已配置并 up：\n");
    std::printf("       sudo ip link set %s type can bitrate 1000000\n", channel.c_str());
    std::printf("       sudo ip link set %s up\n", channel.c_str());
    std::printf("       ip -details link show %s\n", channel.c_str());
    std::printf("    2) 120Ω 终端电阻只应装在总线两端，不能每块板都装\n");
    std::printf("    3) 电机驱动器是否上电、板载 LED 是否在闪\n");
    std::printf("    4) 电机 CAN ID 是否与 legs_joint_params.json 里的 motor_id 一致\n");
}

/// 打印 4 个关节的当前姿态（只读快照，不发帧）。
void printJointStates(const legs_single::LegParams& params,
                      const legs_single::LegFeedback& feedback) {
    for (const legs_single::JointParams& joint : params.joints) {
        const unsigned slot = joint.joint_slot;
        if (slot < 1 || slot > 4) continue;
        const legs_single::JointFeedback& fb = feedback.joints[slot - 1];
        std::printf("  %-3s 位置 %+9.5f rad（%+8.3f deg）  速度 %+8.4f rad/s"
                    "  电机电流 %+7.4f A  反馈 %s\n",
                    joint.name.c_str(), fb.position_rad, fb.position_rad * kRadToDeg,
                    fb.velocity_rad_s, fb.motor_current_a, fb.valid ? "有效" : "无效");
    }
}

/// 回 0 位前的体检表：把每个关节「现在在哪、要转多少度、方向哪边」列清楚。
void printHomingPlan(const legs_single::LegController& leg) {
    const legs_single::LegFeedback snapshot = leg.snapshot();
    const legs_single::LegParams& params = leg.params();
    std::printf("  关节   当前位置        目标   需转动        预计时长\n");
    for (const legs_single::JointParams& joint : params.joints) {
        const unsigned slot = joint.joint_slot;
        if (slot < 1 || slot > 4) continue;
        const legs_single::JointController* controller = leg.joint(slot);
        if (controller == nullptr) continue;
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
//  功能 1：开机自检（只做通信诊断与 CAN 通道探针，不运动）
// =============================================================================
bool runSelfCheckOnly(const legs_single::LegParams& leg_params) {
    std::printf("\n[自检] 打开 CAN、写 MIT 模式、打开编码器、等首帧、通道基线探针……\n");
    std::printf("[自检] 本流程 skip_unlock=true —— 不解抱闸、不进入出力状态、不产生任何运动\n");

    auto leg = std::make_unique<legs_single::LegController>(leg_params);

    legs_single::LegController::PrepareOptions prepare;
    prepare.setStartPositions(std::vector<double>(4, 0.0));
    prepare.enable_probe = true;
    prepare.skip_unlock = true;
    prepare.zero_encoder = false;  // 绝不写编码器 Flash

    std::string error;
    if (!leg->selfCheck(prepare, &error)) {
        std::fprintf(stderr, "\n[自检] 失败：%s\n", error.c_str());
        printCanChecklist(leg_params.can_interface);
        leg->shutdown();
        return false;
    }

    std::printf("\n[自检] 通过。当前通信状态（电机未使能，只读）：\n");
    printJointStates(leg_params, leg->snapshot());

    // 清错留痕：selfCheck() 内部已对每个关节发过 0x0B（DLC=1）并复核 0x0A。
    for (const legs_single::JointParams& joint : leg_params.joints) {
        legs_single::JointController* jc = leg->joint(joint.joint_slot);
        if (jc == nullptr || jc->clearReport().empty()) continue;
        std::printf("\n── 关节 %s 开机清错（0x0B）──\n", joint.name.c_str());
        std::printf("%s", jc->clearReport().c_str());
    }

    leg->shutdown();
    std::printf("\n[自检] 已完成并关闭总线。本流程未解抱闸、未产生任何运动。\n");
    return true;
}

// =============================================================================
//  功能 2：腿臂回 0 位
// =============================================================================
bool runHoming(const legs_single::LegParams& leg_params) {
    auto leg = std::make_unique<legs_single::LegController>(leg_params);

    legs_single::LegController::PrepareOptions prepare;
    prepare.setStartPositions(std::vector<double>(4, 0.0));
    prepare.enable_probe = true;
    prepare.skip_unlock = false;
    prepare.zero_encoder = false;  // 本工具不做标零，避免误写 Flash

    std::string error;

    // ── [1/5] 自检 ──────────────────────────────────────────────
    std::printf("\n[1/5] 腿臂自检：写 MIT 模式、打开编码器、等首帧、通道基线探针……\n");
    if (!leg->selfCheck(prepare, &error)) {
        std::fprintf(stderr, "\n自检失败：%s\n", error.c_str());
        printCanChecklist(leg_params.can_interface);
        leg->shutdown();
        return false;
    }
    std::printf("自检通过。当前姿态（尚未解抱闸，电机不出力）：\n");
    printJointStates(leg_params, leg->snapshot());

    for (const legs_single::JointParams& joint : leg_params.joints) {
        legs_single::JointController* jc = leg->joint(joint.joint_slot);
        if (jc == nullptr || jc->clearReport().empty()) continue;
        std::printf("\n── 关节 %s 开机清错（0x0B）──\n", joint.name.c_str());
        std::printf("%s", jc->clearReport().c_str());
    }

    // ── 人工确认门 1：允许解抱闸 ────────────────────────────────
    if (!confirmYes("\n[警告] 即将解抱闸并准备回 0 位（解抱闸后腿可以手动推动）。")) {
        std::printf("已取消，未解抱闸，未运动。\n");
        leg->shutdown();
        return false;
    }

    // ── [2/5] 解抱闸 + 回 0 位规划 ──────────────────────────────
    std::printf("\n[2/5] 解抱闸：写入 0x1C 电流=0、复核 MIT 模式、逐关节验证出力通道……\n");
    if (!leg->releaseBrake(&error, false)) {
        std::fprintf(stderr, "解抱闸失败：%s\n", error.c_str());
        leg->shutdown();
        return false;
    }
    std::printf("解抱闸完成（电机仍未出力，腿可以手动推动）。\n");

    if (!leg->planHoming(&error)) {
        std::fprintf(stderr, "回 0 位规划被拒绝：%s\n"
                             "请按提示人工把腿摆回关节活动范围内，然后重新运行本程序。\n",
                     error.c_str());
        leg->shutdown();
        return false;
    }
    std::printf("\n回 0 位规划（尚未运动）：\n");
    printHomingPlan(*leg);

    // ── 人工确认门 2：允许关节开始运动 ──────────────────────────
    if (!confirmYes("\n[警告] 即将开始慢速回 0 位，请确认上表方向正确、腿周围无人无障碍！")) {
        std::printf("已取消。电机仍处于解抱闸状态，正在发停止帧收尾。\n");
        leg->shutdown();
        return false;
    }

    // ── [3/5] 慢速回 0 位 ───────────────────────────────────────
    std::printf("\n[3/5] 慢速回 0 位：五次多项式轨迹，绝对走最短路径，不绕整周……\n");
    const double homing_total_s = leg->homingDuration();
    auto last_print = std::chrono::steady_clock::now();
    const bool homing_ok = leg->returnToZero(
        [&](double elapsed_s, double total_s, const std::array<double, 4>& progress) {
            const auto now = std::chrono::steady_clock::now();
            // 限流到 10 Hz，避免 200 Hz 全刷把终端刷爆。
            if (now - last_print < std::chrono::milliseconds(100) && elapsed_s < total_s) return;
            last_print = now;
            std::printf("\r回 0 位 t=%6.2f/%6.2f s  ", elapsed_s, total_s);
            const legs_single::LegFeedback current = leg->snapshot();
            for (const legs_single::JointParams& joint : leg_params.joints) {
                const unsigned slot = joint.joint_slot;
                if (slot < 1 || slot > 4) continue;
                std::printf("%s=%+6.2fdeg(%3.0f%%) ", joint.name.c_str(),
                            current.joints[slot - 1].position_rad * kRadToDeg,
                            progress[slot - 1] * 100.0);
            }
            std::fflush(stdout);
        },
        &error);
    std::printf("\n");

    if (!homing_ok) {
        std::fprintf(stderr, "[3/5] 回 0 位失败：%s\n", error.c_str());
        leg->shutdown();
        return false;
    }
    std::printf("[3/5] 回 0 位完成（规划总时长 %.2f s）。\n", homing_total_s);

    // ── [4/5] 运动后复查（只读） ────────────────────────────────
    std::printf("\n[4/5] 回 0 位后姿态：\n");
    printJointStates(leg_params, leg->snapshot());

    // ── [5/5] 收尾 ──────────────────────────────────────────────
    std::printf("\n[5/5] 发停止帧并关闭总线。\n");
    leg->shutdown();
    std::printf("已收尾。本工具不进控制环，回零完成后即退出。\n");
    return true;
}

void printLegTable(const legs_single::LegsConfig& config) {
    std::printf("\n-------------------------------------------------------------\n");
    std::printf("  腿号  CAN 接口   关节（Y1 / P1 / P2 / Y2 电机 ID）\n");
    std::printf("-------------------------------------------------------------\n");
    for (const legs_single::LegParams& leg : config.legs) {
        std::printf("   %s    %-8s  ", leg.name.c_str(), leg.can_interface.c_str());
        for (const legs_single::JointParams& joint : leg.joints) {
            std::printf("%s=%u ", joint.name.c_str(), joint.motor_id);
        }
        std::printf("\n");
    }
    std::printf("-------------------------------------------------------------\n");
}

/// 选定腿后执行一个功能，返回 true 表示「成功」，false 表示失败或取消。
bool runLegAction(const legs_single::LegParams& leg_params, int action) {
    if (action == 1) return runSelfCheckOnly(leg_params);
    if (action == 2) return runHoming(leg_params);
    return false;
}

}  // namespace

int main() {
    std::printf("========================================\n");
    std::printf("  单腿调试工具集  single_leg_tools\n");
    std::printf("  1 开机自检（通信诊断 + CAN 探针，不运动）\n");
    std::printf("  2 腿臂回 0 位（含两道人工确认门）\n");
    std::printf("========================================\n");

    const std::string params_path = locateParamsFile();
    if (params_path.empty()) {
        std::printf("[错误] 找不到参数文档 legs_joint_params.json\n");
        std::printf("        已依次尝试：%s\n", legs_single::describeParamsSearch().c_str());
        return 1;
    }
    std::printf("[信息] 参数文档：%s\n", params_path.c_str());

    legs_single::LegsConfig config;
    try {
        config = legs_single::loadLegsConfig(params_path);
        config.validate();
    } catch (const std::exception& exception) {
        std::printf("[错误] 参数文档加载失败：%s\n", exception.what());
        return 1;
    }

    printLegTable(config);

    // 1. 选腿
    const std::string leg_name = upperCase(readLine("请选择腿号（A / B / C / D，其它输入退出）："));
    if (leg_name.empty() || leg_name == "Q" || leg_name == "0") {
        std::printf("[信息] 已退出\n");
        return 0;
    }
    const legs_single::LegParams* leg_params = findLeg(config, leg_name);
    if (leg_params == nullptr) {
        std::printf("[错误] 没有名为 %s 的腿（可选 A / B / C / D）\n", leg_name.c_str());
        return 1;
    }

    try {
        leg_params->validate();
    } catch (const std::exception& exception) {
        std::printf("[错误] 腿 %s 参数自检失败：%s\n", leg_params->name.c_str(), exception.what());
        return 1;
    }

    // 2. 选功能
    std::printf("\n  腿 %s 已选中（CAN %s，4 个关节 ID：", leg_params->name.c_str(),
                leg_params->can_interface.c_str());
    for (const legs_single::JointParams& joint : leg_params->joints) {
        std::printf("%s=%u ", joint.name.c_str(), joint.motor_id);
    }
    std::printf("）\n");
    std::printf("  1 —— 开机自检（只做通信诊断和 CAN 探针测试，成功后结束）\n");
    std::printf("  2 —— 腿臂回 0 位（每关节按 homing_velocity_deg_per_s 规划，不越关节限位）\n");
    std::printf("  0 —— 退出\n");

    const int action = readInt("请选择功能（1 / 2 / 0）：", 0);
    if (action == 0) {
        std::printf("[信息] 已退出\n");
        return 0;
    }
    if (action != 1 && action != 2) {
        std::printf("[提示] 无效选择\n");
        return 1;
    }

    return runLegAction(*leg_params, action) ? 0 : 2;
}