/**
 * @file legs_two_claw_readxlsx.cpp
 * @brief 腿 A + 腿 B 及其两只三指手爪，按 xlsx 轨迹文件协同运行。
 *
 * 轨迹文件格式（11 列，50 Hz）：
 *
 *   | Time | A1 | A2 | A3 | A4 | B1 | B2 | B3 | B4 | HA | HB |
 *
 *   - Time：时间戳（秒），间隔 0.02 s（50 Hz）；
 *   - A1..A4 / B1..B4：腿 A / 腿 B 的关节端预期位置（默认单位：度），
 *     槽位顺序固定 Y1/P1/P2/Y2，与电机 CAN ID 1..4 一致；
 *   - HA / HB：只允许 0 / 1 / -1。
 *       0  = 本帧无请求（保持当前状态，不影响正在进行的动作）
 *       1  = 给对应手爪一次「张开」指令（seekOpen）
 *       -1 = 给对应手爪一次「闭合」指令（grip）
 *
 *   HA/HB 的事件语义（用户钦定）：
 *     - 同符号连续若干帧（含中间夹 0）= 同一次指令，只下发一次；
 *     - 一旦出现符号翻转（+1→-1 或 -1→+1）= 先 abort 正在进行的动作，再立即下发新指令；
 *     - 中间夹再多的 0 也不重置「上一次符号」，只有反号才重置。
 *
 * 开机自检（复用 src/leg/leg_bringup，与 legs_single_claw_main 完全一致）：
 *   两条腿**串行**自检 —— 腿 A 走完自检/解抱闸/回 0 位/上电放行/手爪 A 自检
 *   之后，才开始腿 B 的整条流程。腿 A 放行后到整体收尾之前，由后台线程
 *   按 control_hz 持续补 MIT 帧（否则 150 ms 内就会进 Faulted 且不可恢复）；
 *   手爪 A 在腿 B 自检的这几分钟里没人调用，由后台 ClawBeatKeeper 每 100 ms
 *   喂一次心跳（保守兜底；按固件代码 IDLE 态本身不会超时，见下）。
 *
 * 安全约定（与 legs_single_claw_main 一致）：
 *   1. `--dry-run` 绝不打开 CAN、不打开编码器、不解抱闸、不运动、不与手爪通讯；
 *   2. 每个危险动作之前都要就地回车/输入关键字确认；
 *   3. 手爪阻塞动作期间，后台线程持续按 control_hz 发 MIT 帧保持腿臂力矩；
 *   4. Ctrl+C 先停手爪再停腿臂。
 *
 * 固件看门狗口径（复核 App/Src/claw_control.c:957 得出，别按直觉改）：
 *   (claw_state == CLAW_STATE_MOVING || grip_active) && 超 500 ms
 * 才 latch_fault(CLAW_FAULT_COMM_TIMEOUT)。自检结束后手爪停在 CLAW_STATE_IDLE，
 * 这个状态下长时间不发命令**不会**锁 0x80。ClawBeatKeeper 因此只是保守兜底，
 * 真正关键的是 grip 段（grip_active 为真时看门狗才生效）。
 *
 * 可选底盘电机（--chassis 显式启用，默认完全不碰）：
 *   can4 总线上一台 3040（内部减速比 101）、CAN ID 1，MIT 内部 PD 全程保持 0 位。
 *   不接外挂编码器、不重新标零；自检排在两条腿（含手爪）都放行之后、RUN 门之前：
 *   查错/清错 → 0x71=0 → 0x1C=0 解抱闸 → 预热反馈 → y 确认门 → 五次多项式慢速
 *   回 0（10 °/s）→ 后台线程按 control_hz 持续发保持帧。底盘故障（反馈超时/
 *   报错/被扭离 0 位超阈值）= 停整个系统（先停腿爪，再停底盘）。
 */

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "can_bus.h"
#include "joint_logger.h"
#include "joint_params.h"
#include "leg_bringup.h"
#include "leg_controller.h"
#include "shared_rs485_port.h"
#include "single_leg.h"
#include "xlsx_reader.h"

#include "Data_logger/claw_logger.h"
#include "hands2can/claw_codec.h"
#include "hands2can/claw_protocol.h"
#include "hands_motorctl_module/claw_config.h"
#include "hands_motorctl_module/claw_controller.h"
#include "tools/cli_common.h"
#include "tools/time_util.h"

namespace
{

using namespace legs_single;
using namespace leg_bringup;

namespace cli = hands::cli;
namespace proto = hands2can;

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;
constexpr double kDegToRad = kPi / 180.0;

/// 轨迹名义采样频率（只用于告警提示，不参与插值）。
constexpr double kNominalTrajectoryHz = 50.0;

/// 本程序的 8 个关节列顺序：A1 A2 A3 A4 B1 B2 B3 B4。
constexpr int kJointCount = 8;
constexpr int kClawCount = 2;

/// 腿数（A / B）。开机自检按腿串行进行，所以这里也当作数组长度用。
constexpr std::size_t kLegCount = 2;
/// 手爪数（爪 A / 爪 B），与腿一一对应。
constexpr std::size_t kClawArraySize = 2;

const char *const kJointColumn[kJointCount] = {"A1", "A2", "A3", "A4",
                                               "B1", "B2", "B3", "B4"};

/// 手爪列名：0 = HA（对应腿 A），1 = HB（对应腿 B）。
const char *const kClawColumn[kClawCount] = {"HA", "HB"};

/// 每条腿的 4 个关节在 8 列里的起始下标。
constexpr int kLegColumnBase = 4;

/// 腿臂日志频率（Hz）。与控制环同频（200 Hz），每拍落盘，
/// 才能抓到 10 Hz 采样看不见的抖动/振荡（奈奎斯特限制）。
constexpr double kLogHz = 200.0;
/// 状态打印频率（Hz），与蓝本一致。
constexpr double kStatusHz = 50.0;

std::string trim(const std::string &text)
{
    const std::size_t begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos)
        return std::string();
    const std::size_t end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::string upperCase(std::string text)
{
    for (char &ch : text)
        ch = static_cast<char>(std::toupper(static_cast<unsigned char>(ch)));
    return text;
}

/// 表头归一化：小写 + 去掉所有非字母数字字符（照抄 xlsx_reader.cpp 的 normHeader 思路）。
std::string normHeader(const std::string &text)
{
    std::string out;
    out.reserve(text.size());
    for (char ch : text)
    {
        const unsigned char uch = static_cast<unsigned char>(ch);
        if (std::isalnum(uch))
            out.push_back(static_cast<char>(std::tolower(uch)));
    }
    return out;
}

/// 严格的数值单元格解析：必须整串被 strtod 吃干净，不接受 "1.2abc"。
bool parseCellNumber(const std::string &raw, double *out)
{
    const std::string text = trim(raw);
    if (text.empty())
        return false;
    const char *begin = text.c_str();
    char *end = nullptr;
    const double value = std::strtod(begin, &end);
    if (end == begin)
        return false;
    while (*end == ' ' || *end == '\t')
        ++end;
    if (*end != '\0')
        return false;
    if (!std::isfinite(value))
        return false;
    *out = value;
    return true;
}

// =============================================================================
//  命令行
// =============================================================================
void printUsage()
{
    std::printf("用法：legs_two_claw_readxlsx [选项]\n");
    std::printf("\n");
    std::printf("按 xlsx 轨迹文件驱动腿 A + 腿 B（共 8 关节）及两只三指手爪。\n");
    std::printf("轨迹文件 11 列：Time, A1..A4, B1..B4, HA, HB（默认度，50 Hz）。\n");
    std::printf("\n");
    std::printf("通用选项：\n");
    std::printf("  --params <path>        关节参数文档（默认自动搜索 legs_joint_params.json）\n");
    std::printf("  --xlsx <path>          轨迹文件（默认 legs_two_claw_read.xlsx，会就近搜索）\n");
    std::printf("  --sheet <name>         工作表名（默认第一张）\n");
    std::printf("  --unit <deg|rad|auto>  轨迹角度单位（默认 deg）\n");
    std::printf("  --loop <N>             轨迹循环次数（默认 1；0 = 无限循环）\n");
    std::printf("  --log-a <path>         A 腿关节日志（默认 legs_two_claw_leg_a.csv，每次运行覆盖）\n");
    std::printf("  --log-b <path>         B 腿关节日志（默认 legs_two_claw_leg_b.csv，每次运行覆盖）\n");
    std::printf("  --motor-log            额外记录电机端日志（默认关闭；每腿一张表）\n");
    std::printf("  --motor-log-a <path>   A 腿电机日志（默认 legs_two_claw_motor_a.csv）\n");
    std::printf("  --motor-log-b <path>   B 腿电机日志（默认 legs_two_claw_motor_b.csv）\n");
    std::printf("  --encoder-device <dev> 覆盖编码器串口（例如 /dev/ttyUSB0）\n");
    std::printf("  --seg-seconds <s>      保留兼容（本程序不使用分段轨迹）\n");
    std::printf("  --no-probe             关闭通道自检探针\n");
    std::printf("  --skip-unlock          跳过 0x1C 解抱闸（对照实验用）\n");
    std::printf("  --no-homing            跳过回 0 位：解抱闸后按当前实测位姿直接上电，\n");
    std::printf("                         适用于机器人已在非零位（如 B1 已在 180°）\n");
    std::printf("                         且轨迹从当前位姿起步的场景\n");
    std::printf("  --no-homing-slow       回 0 位不降速（默认回 0 速度减半，即耗时 ×2）\n");
    std::printf("  --no-claw              只跑双腿，跳过手爪\n");
    std::printf("  --chassis              启用底盘电机（默认不启用；3040/MIT 全程保持 0 位）\n");
    std::printf("  --chassis-can <can>    底盘电机 CAN 通道（默认 can4，1 Mbps）\n");
    std::printf("  --chassis-id <id>      底盘电机 CAN ID（默认 1，范围 1..127）\n");
    std::printf("  --chassis-kp <v>       底盘保持刚度 kp（默认 40，MIT 内部 PD）\n");
    std::printf("  --chassis-kd <v>       底盘保持阻尼 kd（默认 2）\n");
    std::printf("  --chassis-torque <nm>  底盘力矩钳位（电机端 Nm，默认 2.64）\n");
    std::printf("  --zero-encoder         开机自检前询问是否重新标定编码器 0 点（写编码器 Flash）\n");
    std::printf("  --dry-run              只解析并打印计划，绝不碰硬件\n");
    std::printf("  --help, -h             显示本帮助\n");
    std::printf("\n");
    std::printf("手爪选项：\n");
    std::printf("  --claw-can-a <can>     A 腿手爪 CAN 通道（默认 can0，与腿 A 同总线）\n");
    std::printf("  --claw-can-b <can>     B 腿手爪 CAN 通道（默认 can1，与腿 B 同总线）\n");
    std::printf("  --claw-base-id <id>    手爪基地址（默认 11，占 11..16；两只手爪共用）\n");
    std::printf("  --claw-group <1..12>   手爪 profile group（默认 1）\n");
    std::printf("  --claw-log-a <path>    A 腿手爪日志（默认 legs_two_claw_claw_a.csv）\n");
    std::printf("  --claw-log-b <path>    B 腿手爪日志（默认 legs_two_claw_claw_b.csv）\n");
    std::printf("\n");
    std::printf("  --chassis 时：双腿放行后再自检底盘（查错→解抱闸→y 确认→慢速回 0），\n");
    std::printf("    之后底盘由后台线程按 control_hz 保持 0 位；底盘故障会停整个系统。\n");
    std::printf("\n");
    std::printf("开机自检：两条腿**串行**进行，先腿 A 整条流程走完，再开始腿 B。\n");
    std::printf("  每条腿只有 2 次确认（输入 y 回车）：关节确认 → 手爪确认；\n");
    std::printf("    关节确认之后腿臂会连续完成 解抱闸 → 慢速回 0 位 → 上电出力，\n");
    std::printf("    中途不再停手；手爪确认之后三指张开到机械限位并标零。\n");
    std::printf("  ZERO 门只在 --zero-encoder 时出现（重标编码器零点）。\n");
    std::printf("  双腿回到 0 位后输入 RUN 确认，即按 xlsx 轨迹运动（--loop 次）；\n");
    std::printf("  轨迹跑完停在末帧（0 位）保持，按回车或 Ctrl+C 退出\n");
}

struct Options
{
    std::string params_path = "legs_joint_params.json";
    bool params_path_given = false;
    std::string xlsx_path = "legs_two_claw_read.xlsx";
    std::string sheet_name;
    std::string unit = "deg";
    long long loop = 1;
    // 关节日志按腿分开：A 腿写 *_leg_a.csv，B 腿写 *_leg_b.csv。
    // 旧版把 8 个关节拼成一张 legs_two_claw_leg.csv，与「每条腿各自一个
    // DataLogger」的分腿语义不一致，这里已改。
    std::string log_path_a = "legs_two_claw_leg_a.csv";
    std::string log_path_b = "legs_two_claw_leg_b.csv";
    // 电机表默认关闭（--motor-log 才建表）：电机层的慢列是 500 ms 级阻塞
    // 同步命令，默认开启会拖累控制环，且日常排障用不到。
    bool motor_log = false;
    std::string motor_log_path_a = "legs_two_claw_motor_a.csv";
    std::string motor_log_path_b = "legs_two_claw_motor_b.csv";
    std::string encoder_device;
    bool enable_probe = true;
    bool skip_unlock = false;
    bool no_homing = false;   ///< 跳过回 0 位：按当前实测位姿直接上电（B1 已在 180° 的场景）
    bool homing_slow = true;
    bool no_claw = false;
    bool zero_encoder = false;
    bool dry_run = false;

    // 底盘电机（可选）：--chassis 显式启用，默认完全不碰硬件。
    bool chassis = false;
    std::string chassis_can = "can4";
    long long chassis_id = 1;
    double chassis_kp = 40.0;
    double chassis_kd = 2.0;
    double chassis_torque_nm = 2.64;

    std::string claw_can_a = "can0";
    std::string claw_can_b = "can1";
    long long claw_base_id = 11;
    long long claw_group = 1;
    std::string claw_log_a = "legs_two_claw_claw_a.csv";
    std::string claw_log_b = "legs_two_claw_claw_b.csv";
};

struct ParseResult
{
    bool ok = false;
    bool exit_now = false;
    int exit_code = 0;
};

const char *takeValue(int argc, char **argv, int *index, const char *name)
{
    if (*index + 1 >= argc)
    {
        std::fprintf(stderr, "选项 %s 缺少参数值\n", name);
        return nullptr;
    }
    return argv[++(*index)];
}

bool takeNumber(int argc, char **argv, int *index, const char *name, double *out)
{
    const char *text = takeValue(argc, argv, index, name);
    if (!text)
        return false;
    const char *begin = text;
    char *end = nullptr;
    const double value = std::strtod(begin, &end);
    if (end == begin || *end != '\0')
    {
        std::fprintf(stderr, "选项 %s 的参数不是有效数字：%s\n", name, text);
        return false;
    }
    *out = value;
    return true;
}

bool takeInt(int argc, char **argv, int *index, const char *name, long long *out)
{
    double value = 0.0;
    if (!takeNumber(argc, argv, index, name, &value))
        return false;
    if (value != std::floor(value))
    {
        std::fprintf(stderr, "选项 %s 必须是整数\n", name);
        return false;
    }
    *out = static_cast<long long>(value);
    return true;
}

ParseResult parseOptions(int argc, char **argv, Options *options)
{
    ParseResult result;
    for (int i = 1; i < argc; ++i)
    {
        const std::string arg = argv[i];
        const char *value = nullptr;

        if (arg == "--help" || arg == "-h")
        {
            printUsage();
            result.exit_now = true;
            result.exit_code = 0;
            return result;
        }
        else if (arg == "--params")
        {
            value = takeValue(argc, argv, &i, "--params");
            if (!value)
                return result;
            options->params_path = value;
            options->params_path_given = true;
        }
        else if (arg == "--xlsx")
        {
            value = takeValue(argc, argv, &i, "--xlsx");
            if (!value)
                return result;
            options->xlsx_path = value;
        }
        else if (arg == "--sheet")
        {
            value = takeValue(argc, argv, &i, "--sheet");
            if (!value)
                return result;
            options->sheet_name = value;
        }
        else if (arg == "--unit")
        {
            value = takeValue(argc, argv, &i, "--unit");
            if (!value)
                return result;
            const std::string unit = upperCase(value);
            if (unit != "DEG" && unit != "RAD" && unit != "AUTO")
            {
                std::fprintf(stderr, "--unit 只接受 deg / rad / auto，收到：%s\n", value);
                return result;
            }
            options->unit = unit;
        }
        else if (arg == "--loop")
        {
            if (!takeInt(argc, argv, &i, "--loop", &options->loop))
                return result;
            if (options->loop < 0)
            {
                std::fprintf(stderr, "--loop 不能为负数（0 表示无限循环）\n");
                return result;
            }
        }
        else if (arg == "--log" || arg == "--log-a")
        {
            value = takeValue(argc, argv, &i, arg.c_str());
            if (!value)
                return result;
            options->log_path_a = value;
            if (arg == "--log")
                options->log_path_b = value;
        }
        else if (arg == "--log-b")
        {
            value = takeValue(argc, argv, &i, "--log-b");
            if (!value)
                return result;
            options->log_path_b = value;
        }
        else if (arg == "--motor-log")
        {
            options->motor_log = true;
        }
        else if (arg == "--motor-log-a")
        {
            value = takeValue(argc, argv, &i, "--motor-log-a");
            if (!value)
                return result;
            options->motor_log_path_a = value;
        }
        else if (arg == "--motor-log-b")
        {
            value = takeValue(argc, argv, &i, "--motor-log-b");
            if (!value)
                return result;
            options->motor_log_path_b = value;
        }
        else if (arg == "--encoder-device")
        {
            value = takeValue(argc, argv, &i, "--encoder-device");
            if (!value)
                return result;
            options->encoder_device = value;
        }
        else if (arg == "--seg-seconds")
        {
            double ignored = 0.0;
            if (!takeNumber(argc, argv, &i, "--seg-seconds", &ignored))
                return result;
            std::fprintf(stderr, "提示：--seg-seconds 在本程序里无作用（轨迹时长由 xlsx 决定）\n");
        }
        else if (arg == "--no-probe")
        {
            options->enable_probe = false;
        }
        else if (arg == "--no-homing")
        {
            options->no_homing = true;
        }
        else if (arg == "--skip-unlock")
        {
            options->skip_unlock = true;
        }
        else if (arg == "--no-homing-slow")
        {
            options->homing_slow = false;
        }
        else if (arg == "--no-claw")
        {
            options->no_claw = true;
        }
        else if (arg == "--chassis")
        {
            options->chassis = true;
        }
        else if (arg == "--chassis-can")
        {
            value = takeValue(argc, argv, &i, "--chassis-can");
            if (!value)
                return result;
            options->chassis_can = value;
        }
        else if (arg == "--chassis-id")
        {
            if (!takeInt(argc, argv, &i, "--chassis-id", &options->chassis_id))
                return result;
            if (options->chassis_id < 1 || options->chassis_id > 127)
            {
                std::fprintf(stderr, "--chassis-id 必须在 1..127 之间（收到 %lld）\n",
                             options->chassis_id);
                return result;
            }
        }
        else if (arg == "--chassis-kp")
        {
            if (!takeNumber(argc, argv, &i, "--chassis-kp", &options->chassis_kp))
                return result;
            if (!(options->chassis_kp >= 0.0 && options->chassis_kp <= 1000.0))
            {
                std::fprintf(stderr, "--chassis-kp 必须在 0..1000 之间（MIT 量程）\n");
                return result;
            }
        }
        else if (arg == "--chassis-kd")
        {
            if (!takeNumber(argc, argv, &i, "--chassis-kd", &options->chassis_kd))
                return result;
            if (!(options->chassis_kd >= 0.0 && options->chassis_kd <= 30.0))
            {
                std::fprintf(stderr, "--chassis-kd 必须在 0..30 之间（MIT 量程）\n");
                return result;
            }
        }
        else if (arg == "--chassis-torque")
        {
            if (!takeNumber(argc, argv, &i, "--chassis-torque", &options->chassis_torque_nm))
                return result;
            if (!(options->chassis_torque_nm > 0.0 && options->chassis_torque_nm <= 3.3))
            {
                std::fprintf(stderr, "--chassis-torque 必须在 (0, 3.3] Nm 之间（3040 电机端量程）\n");
                return result;
            }
        }
        else if (arg == "--zero-encoder")
        {
            options->zero_encoder = true;
        }
        else if (arg == "--dry-run")
        {
            options->dry_run = true;
        }
        else if (arg == "--claw-can-a")
        {
            value = takeValue(argc, argv, &i, "--claw-can-a");
            if (!value)
                return result;
            options->claw_can_a = value;
        }
        else if (arg == "--claw-can-b")
        {
            value = takeValue(argc, argv, &i, "--claw-can-b");
            if (!value)
                return result;
            options->claw_can_b = value;
        }
        else if (arg == "--claw-base-id")
        {
            if (!takeInt(argc, argv, &i, "--claw-base-id", &options->claw_base_id))
                return result;
            if (options->claw_base_id < 11 || options->claw_base_id > 120)
            {
                std::fprintf(stderr, "--claw-base-id 必须在 11..120 之间（收到 %lld）\n",
                             options->claw_base_id);
                return result;
            }
        }
        else if (arg == "--claw-group")
        {
            if (!takeInt(argc, argv, &i, "--claw-group", &options->claw_group))
                return result;
            if (options->claw_group < 1 || options->claw_group > 12)
            {
                std::fprintf(stderr, "--claw-group 必须在 1..12 之间（收到 %lld）\n",
                             options->claw_group);
                return result;
            }
        }
        else if (arg == "--claw-log-a")
        {
            value = takeValue(argc, argv, &i, "--claw-log-a");
            if (!value)
                return result;
            options->claw_log_a = value;
        }
        else if (arg == "--claw-log-b")
        {
            value = takeValue(argc, argv, &i, "--claw-log-b");
            if (!value)
                return result;
            options->claw_log_b = value;
        }
        else
        {
            std::fprintf(stderr, "未知选项：%s（用 --help 查看用法）\n", arg.c_str());
            return result;
        }
    }
    result.ok = true;
    return result;
}

// =============================================================================
//  xlsx 轨迹解析
// =============================================================================

/// 解析 11 列轨迹表后的完整结果。
struct TwoLegTrajectory
{
    std::string source;
    std::string sheet;

    std::vector<double> time_s;                      ///< 每帧时间戳（秒）
    std::vector<std::array<double, kJointCount>> pos_rad; ///< 每帧 8 关节目标（弧度）
    std::vector<std::array<int, kClawCount>> claw_raw;    ///< 每帧 HA/HB 原始值（0/±1）

    bool used_degree = true; ///< 表内数值最终按度解释

    std::size_t sampleCount() const { return time_s.size(); }
    double durationS() const
    {
        return time_s.size() >= 2 ? time_s.back() - time_s.front() : 0.0;
    }
    double intervalS() const
    {
        return time_s.size() >= 2 ? durationS() / double(time_s.size() - 1) : 0.0;
    }

    /// 线性插值取 t 时刻的 8 关节目标（t 超界按端点保持，不外推）。
    /// 与 `CsvTrajectorySource` 的做法一致：50 Hz 轨迹喂 200 Hz 控制环，
    /// 插值保证目标连续，比零阶保持少一份阶梯冲击。
    /// @param vel_out 非空时同时输出所在插值段的斜率（rad/s），用作速度前馈。
    ///        kd 项是 kd*(target_vel - fb_vel)，前馈缺失会让阻尼变成纯刹车，
    ///        高速段（本轨迹峰值 16.9 °/s）会拖出明显跟踪误差。
    void sample(double t, std::array<double, kJointCount> *out,
                std::array<double, kJointCount> *vel_out = nullptr) const
    {
        if (vel_out != nullptr)
            vel_out->fill(0.0);
        if (time_s.empty())
        {
            out->fill(0.0);
            return;
        }
        if (t <= time_s.front())
        {
            *out = pos_rad.front();
            return;
        }
        if (t >= time_s.back())
        {
            *out = pos_rad.back();
            return;
        }
        // 上界二分：first index with time_s[idx] > t
        std::size_t hi = static_cast<std::size_t>(
            std::upper_bound(time_s.begin(), time_s.end(), t) - time_s.begin());
        const std::size_t lo = hi - 1;
        const double t0 = time_s[lo];
        const double t1 = time_s[hi];
        const double span = t1 - t0;
        const double u = span > 1e-12 ? (t - t0) / span : 0.0;
        for (int j = 0; j < kJointCount; ++j)
        {
            const double delta = pos_rad[hi][j] - pos_rad[lo][j];
            (*out)[j] = pos_rad[lo][j] + u * delta;
            if (vel_out != nullptr)
                (*vel_out)[j] = span > 1e-12 ? delta / span : 0.0;
        }
    }
};

/// 表头映射结果：-1 表示该列没找到。
struct HeaderMap
{
    int time_col = -1;
    std::array<int, kJointCount> joint_col{};
    std::array<int, kClawCount> claw_col{};

    HeaderMap()
    {
        joint_col.fill(-1);
        claw_col.fill(-1);
    }
    bool complete() const
    {
        if (time_col < 0)
            return false;
        for (int c : joint_col)
            if (c < 0)
                return false;
        for (int c : claw_col)
            if (c < 0)
                return false;
        return true;
    }
};

/// 在一行单元格里按「精确 → 前缀」两遍匹配，定位 11 个必需列。
bool mapHeaderRow(const std::vector<std::string> &cells, HeaderMap *map)
{
    std::vector<std::string> norms;
    norms.reserve(cells.size());
    for (const std::string &cell : cells)
        norms.push_back(normHeader(cell));

    HeaderMap out;
    std::vector<bool> used(norms.size(), false);

    // 第一遍：精确相等
    for (std::size_t c = 0; c < norms.size(); ++c)
    {
        if (used[c] || norms[c].empty())
            continue;
        const std::string &key = norms[c];
        if (out.time_col < 0 && (key == "time" || key == "times" || key == "t" ||
                                 key == "timestamp" || key == "timestamps"))
        {
            out.time_col = static_cast<int>(c);
            used[c] = true;
            continue;
        }
        bool hit = false;
        for (int j = 0; j < kJointCount && !hit; ++j)
        {
            if (out.joint_col[j] < 0 && key == normHeader(kJointColumn[j]))
            {
                out.joint_col[j] = static_cast<int>(c);
                used[c] = true;
                hit = true;
            }
        }
        for (int k = 0; k < kClawCount && !hit; ++k)
        {
            if (out.claw_col[k] < 0 && key == normHeader(kClawColumn[k]))
            {
                out.claw_col[k] = static_cast<int>(c);
                used[c] = true;
                hit = true;
            }
        }
    }

    // 第二遍：前缀（容忍 "Time (s)" / "A1 (deg)" 这类带单位后缀的写法）
    for (std::size_t c = 0; c < norms.size(); ++c)
    {
        if (used[c] || norms[c].empty())
            continue;
        const std::string &key = norms[c];
        if (out.time_col < 0 && key.rfind("time", 0) == 0)
        {
            out.time_col = static_cast<int>(c);
            used[c] = true;
            continue;
        }
        bool hit = false;
        for (int j = 0; j < kJointCount && !hit; ++j)
        {
            const std::string want = normHeader(kJointColumn[j]);
            if (out.joint_col[j] < 0 && key.rfind(want, 0) == 0)
            {
                out.joint_col[j] = static_cast<int>(c);
                used[c] = true;
                hit = true;
            }
        }
        for (int k = 0; k < kClawCount && !hit; ++k)
        {
            const std::string want = normHeader(kClawColumn[k]);
            if (out.claw_col[k] < 0 && key.rfind(want, 0) == 0)
            {
                out.claw_col[k] = static_cast<int>(c);
                used[c] = true;
                hit = true;
            }
        }
    }

    if (!out.complete())
        return false;
    *map = out;
    return true;
}

/// 从 xlsx 读出 11 列轨迹并做全部格式校验。
bool parseTrajectoryXlsx(const std::string &path, const std::string &sheet_name,
                         const std::string &unit_text, TwoLegTrajectory *out,
                         std::string *error)
{
    x3588::Sheet sheet;
    std::string read_error;
    if (!x3588::readXlsxSheet(path, sheet_name, sheet, read_error))
    {
        *error = read_error.empty() ? ("读取 xlsx 失败：" + path) : read_error;
        return false;
    }
    if (sheet.rows.empty())
    {
        *error = "工作表 \"" + sheet.name + "\" 是空的";
        return false;
    }

    // ── 找表头行：前 10 行里第一个能凑齐 11 列的 ──────────────────
    HeaderMap map;
    std::size_t header_row = sheet.rows.size();
    for (std::size_t r = 0; r < sheet.rows.size() && r < 10; ++r)
    {
        if (mapHeaderRow(sheet.rows[r], &map))
        {
            header_row = r;
            break;
        }
    }
    if (header_row == sheet.rows.size())
    {
        std::string header_dump;
        const std::vector<std::string> &cells = sheet.rows.front();
        for (std::size_t c = 0; c < cells.size(); ++c)
        {
            if (c)
                header_dump += " | ";
            header_dump += trim(cells[c]);
        }
        *error = "表头里找不到 11 个必需列（Time, A1..A4, B1..B4, HA, HB）。\n"
                 "  实际第一行：" +
                 header_dump;
        return false;
    }

    TwoLegTrajectory traj;
    traj.source = path;
    traj.sheet = sheet.name;

    int blank_rows = 0;
    for (std::size_t r = header_row + 1; r < sheet.rows.size(); ++r)
    {
        const std::vector<std::string> &cells = sheet.rows[r];
        auto cellAt = [&cells](int col) -> std::string {
            if (col < 0 || static_cast<std::size_t>(col) >= cells.size())
                return std::string();
            return trim(cells[static_cast<std::size_t>(col)]);
        };

        // 整行全空 → 跳过（Excel 末尾常有空行）
        bool row_blank = true;
        for (int j = 0; j < kJointCount && row_blank; ++j)
            if (!cellAt(map.joint_col[j]).empty())
                row_blank = false;
        for (int k = 0; k < kClawCount && row_blank; ++k)
            if (!cellAt(map.claw_col[k]).empty())
                row_blank = false;
        if (row_blank && cellAt(map.time_col).empty())
        {
            ++blank_rows;
            continue;
        }

        const std::size_t line_no = r + 1; // 供人阅读的 1 起行号

        double time_value = 0.0;
        if (!parseCellNumber(cellAt(map.time_col), &time_value))
        {
            *error = "第 " + std::to_string(line_no) + " 行时间列不是有效数字，原始值：\"" +
                     cellAt(map.time_col) + "\"";
            return false;
        }

        std::array<double, kJointCount> values{};
        for (int j = 0; j < kJointCount; ++j)
        {
            if (!parseCellNumber(cellAt(map.joint_col[j]), &values[j]))
            {
                *error = "第 " + std::to_string(line_no) + " 行 " + kJointColumn[j] +
                         " 列不是有效数字，原始值：\"" + cellAt(map.joint_col[j]) + "\"";
                return false;
            }
        }

        std::array<int, kClawCount> claw{};
        for (int k = 0; k < kClawCount; ++k)
        {
            double raw = 0.0;
            if (!parseCellNumber(cellAt(map.claw_col[k]), &raw))
            {
                *error = "第 " + std::to_string(line_no) + " 行 " + kClawColumn[k] +
                         " 列不是有效数字，原始值：\"" + cellAt(map.claw_col[k]) + "\"";
                return false;
            }
            const int as_int = static_cast<int>(std::lround(raw));
            if (std::abs(raw - static_cast<double>(as_int)) > 1e-9 ||
                (as_int != 0 && as_int != 1 && as_int != -1))
            {
                *error = "第 " + std::to_string(line_no) + " 行 " + kClawColumn[k] +
                         " 只允许 0 / 1 / -1，实际是 " + cellAt(map.claw_col[k]);
                return false;
            }
            claw[k] = as_int;
        }

        traj.time_s.push_back(time_value);
        traj.pos_rad.push_back(values);
        traj.claw_raw.push_back(claw);
    }

    if (traj.time_s.empty())
    {
        *error = "表里没有任何有效样点（表头行之后全是空行）";
        return false;
    }
    if (traj.time_s.size() < 2)
    {
        *error = "只有 1 个样点，无法构成轨迹";
        return false;
    }

    // ── 时间轴校验：必须严格递增 ─────────────────────────────────
    for (std::size_t i = 1; i < traj.time_s.size(); ++i)
    {
        if (!(traj.time_s[i] > traj.time_s[i - 1]))
        {
            *error = "时间戳不是严格递增：第 " + std::to_string(i + 1) + " 个样点 t=" +
                     std::to_string(traj.time_s[i]) + " 不大于上一个 " +
                     std::to_string(traj.time_s[i - 1]);
            return false;
        }
    }

    // 把时间轴平移到从 0 起：控制环的 t_local 是「距本轮起点秒数」，
    // 表里若从 5.0 s 开始，不平移的话 sample() / 手爪事件都会整体偏移。
    if (std::abs(traj.time_s.front()) > 1e-12)
    {
        const double offset = traj.time_s.front();
        for (double &t : traj.time_s)
            t -= offset;
    }

    // ── 单位判定：HA/HB 是 0/±1，必须先排除掉再看 8 关节的幅度 ─────
    double max_abs = 0.0;
    for (const std::array<double, kJointCount> &row : traj.pos_rad)
        for (int j = 0; j < kJointCount; ++j)
            max_abs = std::max(max_abs, std::abs(row[j]));

    const std::string unit = upperCase(unit_text);
    if (unit == "DEG")
        traj.used_degree = true;
    else if (unit == "RAD")
        traj.used_degree = false;
    else
        traj.used_degree = max_abs > 4.0; // 与 x3588::AngleUnit::Auto 同一判据

    if (traj.used_degree)
    {
        for (std::array<double, kJointCount> &row : traj.pos_rad)
            for (int j = 0; j < kJointCount; ++j)
                row[j] *= kDegToRad;
    }

    out->source = traj.source;
    out->sheet = traj.sheet;
    out->time_s = std::move(traj.time_s);
    out->pos_rad = std::move(traj.pos_rad);
    out->claw_raw = std::move(traj.claw_raw);
    out->used_degree = traj.used_degree;

    if (blank_rows > 0)
        std::printf("（跳过 %d 个全空行）\n", blank_rows);

    return true;
}

// =============================================================================
//  手爪事件生成
// =============================================================================

const char *clawActionName(int action)
{
    return action > 0 ? "张开(seekOpen)" : "闭合(grip)";
}


// =============================================================================
//  运行上下文
// =============================================================================

const LegParams *findLeg(const LegsConfig &config, const std::string &name)
{
    for (const LegParams &leg : config.legs)
        if (leg.name == name)
            return &leg;
    return nullptr;
}

// =============================================================================
//  双腿参数加载
// =============================================================================

const std::array<std::string, kLegCount> kLegNames = {"A", "B"};

struct TwoLegParams
{
    std::string path; ///< 参数文档路径（交给 SingleLeg 重新加载同一条腿）
    LegsConfig config;
    std::array<LegParams, kLegCount> params{};
    std::array<std::vector<std::string>, kLegCount> joint_names{};
    double control_hz = 200.0;
};

/// 加载参数文档 → 取 A/B 两条腿 → 可选覆盖编码器串口 → 可选 homing 减速 → 逐腿校验。
bool loadTwoLegParams(const Options &options, TwoLegParams *out, std::string *error)
{
    std::string path = options.params_path;
    if (!options.params_path_given)
    {
        path = locateParamsFile();
        if (path.empty())
        {
            *error = proto::sfmt("找不到参数文档，已依次尝试：%s\n"
                                 "请从项目根运行，或用 --params <path> 显式指定。",
                                 describeParamsSearch().c_str());
            return false;
        }
    }

    LegsConfig config;
    try
    {
        config = loadLegsConfig(path);
    }
    catch (const std::exception &ex)
    {
        *error = proto::sfmt("参数加载失败：%s", ex.what());
        return false;
    }
    std::printf("参数文档：%s（%zu 条腿 / %zu 个关节）\n", path.c_str(), config.legs.size(),
                config.allJoints().size());

    bool encoder_overridden = false;
    for (std::size_t i = 0; i < kLegCount; ++i)
    {
        const std::string leg_name = kLegNames[i];
        const LegParams *selected = findLeg(config, leg_name);
        if (selected == nullptr)
        {
            std::string names;
            for (const LegParams &leg : config.legs)
                names += (names.empty() ? "" : "、") + leg.name;
            *error = proto::sfmt("参数文档里没有腿 \"%s\"。可用：%s", leg_name.c_str(),
                                 names.c_str());
            return false;
        }

        LegParams leg_params = *selected;
        if (!options.encoder_device.empty())
        {
            for (JointParams &joint : leg_params.joints)
            {
                if (!joint.has_encoder)
                    continue;
                joint.encoder_device = options.encoder_device;
                encoder_overridden = true;
            }
        }
        if (options.homing_slow)
        {
            for (JointParams &joint : leg_params.joints)
            {
                joint.homing_min_duration_s *= 2.0;
                joint.homing_velocity_deg_per_s /= 2.0;
            }
        }

        try
        {
            for (const JointParams &joint : leg_params.joints)
                joint.validate();
            leg_params.validate();
        }
        catch (const std::exception &ex)
        {
            *error = proto::sfmt("腿 %s 参数校验失败：%s", leg_name.c_str(), ex.what());
            return false;
        }

        if (leg_params.can_interface.empty())
        {
            *error = proto::sfmt("腿 %s 的 can_interface 为空", leg_name.c_str());
            return false;
        }

        const double leg_hz = leg_params.joints.front().control_hz;
        for (const JointParams &joint : leg_params.joints)
        {
            if (std::fabs(joint.control_hz - leg_hz) > 1e-9)
            {
                *error = proto::sfmt("关节 %s 的 control_hz=%.3f 与 %s 的 %.3f 不一致",
                                     joint.name.c_str(), joint.control_hz,
                                     leg_params.joints.front().name.c_str(), leg_hz);
                return false;
            }
        }
        if (leg_hz <= 0.0)
        {
            *error = proto::sfmt("腿 %s 的 control_hz 必须为正（当前 %.3f）", leg_name.c_str(),
                                 leg_hz);
            return false;
        }

        std::vector<std::string> names;
        for (const JointParams &joint : leg_params.joints)
            names.push_back(joint.name);

        out->params[i] = leg_params;
        out->joint_names[i] = names;
        out->control_hz = leg_hz;
    }

    if (std::fabs(out->params[0].joints.front().control_hz -
                  out->params[1].joints.front().control_hz) > 1e-9)
    {
        *error = proto::sfmt("腿 A 的 control_hz=%.3f 与腿 B 的 %.3f 不一致，本程序要求两腿同步",
                             out->params[0].joints.front().control_hz,
                             out->params[1].joints.front().control_hz);
        return false;
    }
    if (out->params[0].can_interface == out->params[1].can_interface)
    {
        *error = proto::sfmt("腿 A 与腿 B 使用同一条 CAN 通道 %s，电机 ID 会冲突",
                             out->params[0].can_interface.c_str());
        return false;
    }
    out->path = path;
    out->config = config;

    if (encoder_overridden)
        std::printf("编码器串口已覆盖为 %s\n", options.encoder_device.c_str());

    for (std::size_t i = 0; i < kLegCount; ++i)
    {
        std::printf("本次运行腿 %s（CAN %s）：\n", kLegNames[i].c_str(),
                    out->params[i].can_interface.c_str());
        for (const JointParams &joint : out->params[i].joints)
            std::printf("  %s\n", describeJoint(joint).c_str());
    }
    if (options.homing_slow)
        std::printf("回 0 位减速：homing_velocity_deg_per_s 减半、homing_min_duration_s 加倍"
                    "（--no-homing-slow 可关闭）\n");

    // 只把本次真正要闭环的两条腿放进 effective：C/D 是参数文档里的另外两条腿，
    // 它们之间的编码器地址冲突与本次运行无关，不该出现在这里刷屏。
    LegsConfig effective;
    effective.default_encoder_device = config.default_encoder_device;
    effective.default_encoder_baud = config.default_encoder_baud;
    effective.default_encoder_address = config.default_encoder_address;
    for (std::size_t i = 0; i < kLegCount; ++i)
        effective.legs.push_back(out->params[i]);
    const std::vector<std::string> conflicts = effective.encoderSharingConflicts();
    if (!conflicts.empty())
    {
        std::printf("\n⚠ 编码器地址冲突（同时闭环会失败，必须改参数文档）：\n");
        for (const std::string &line : conflicts)
            std::printf("  %s\n", line.c_str());
    }
    return true;
}

// =============================================================================
//  轨迹限位预检
// =============================================================================

bool precheckTrajectoryLimits(const TwoLegParams &params, const TwoLegTrajectory &traj)
{
    if (traj.pos_rad.empty())
        return true;
    bool ok = true;
    for (std::size_t leg = 0; leg < kLegCount; ++leg)
    {
        for (const JointParams &joint : params.params[leg].joints)
        {
            const unsigned slot = joint.joint_slot;
            if (slot < 1 || slot > 4)
                continue;
            const std::size_t col = leg * 4 + slot - 1;
            double low = 0.0;
            double high = 0.0;
            for (std::size_t row = 0; row < traj.pos_rad.size(); ++row)
            {
                const double deg = traj.pos_rad[row][col] * kRadToDeg;
                if (row == 0)
                {
                    low = deg;
                    high = deg;
                }
                else
                {
                    low = std::min(low, deg);
                    high = std::max(high, deg);
                }
            }
            if (low < joint.joint_position_min_deg - 1e-6 ||
                high > joint.joint_position_max_deg + 1e-6)
            {
                std::fprintf(stderr,
                             "轨迹越界：%s 要求 [%+.2f°, %+.2f°]，而参数文档限位是 "
                             "[%+.2f°, %+.2f°]\n",
                             joint.name.c_str(), low, high, joint.joint_position_min_deg,
                             joint.joint_position_max_deg);
                ok = false;
                continue;
            }
            const double margin_low = low - joint.joint_position_min_deg;
            const double margin_high = joint.joint_position_max_deg - high;
            const double margin = std::min(margin_low, margin_high);
            if (margin < 15.0)
                std::printf("  ⚠ %s 只留 %.1f° 限位余量（%+0.2f° 对 [%+.1f°, %+.1f°]）\n",
                            joint.name.c_str(), margin,
                            margin_high < margin_low ? high : low,
                            joint.joint_position_min_deg, joint.joint_position_max_deg);
        }
    }
    return ok;
}

// =============================================================================
//  手爪配置
// =============================================================================

std::array<hands::ClawConfig, kClawArraySize> buildClawConfigs(const Options &options)
{
    std::array<hands::ClawConfig, kClawArraySize> configs{};
    for (std::size_t i = 0; i < kClawArraySize; ++i)
    {
        hands::ClawConfig cfg = hands::ClawConfig::forGroup(static_cast<int>(options.claw_group));
        cfg.can_channel = (i == 0) ? options.claw_can_a : options.claw_can_b;
        cfg.base_id = static_cast<uint16_t>(options.claw_base_id);
        // forGroup(5..12) 会静默退回 group 1 的整份副本，这里显式写回用户请求的组号。
        cfg.profile_group = static_cast<int>(options.claw_group);
        configs[i] = cfg;
    }
    return configs;
}

/// 按 "前缀 + 逐行" 打印带 `[爪A]` / `[爪B]` 标签的多行段。
void printTagged(const std::string &tag, const std::string &body)
{
    std::size_t begin = 0;
    while (true)
    {
        const std::size_t end = body.find('\n', begin);
        const std::string part =
            body.substr(begin, end == std::string::npos ? std::string::npos : end - begin);
        if (!part.empty())
            std::printf("%s %s\n", tag.c_str(), part.c_str());
        if (end == std::string::npos)
            break;
        begin = end + 1;
    }
}

void printClawConfigs(const Options &options,
                      const std::array<hands::ClawConfig, kClawArraySize> &configs,
                      const std::array<std::string, kLegCount> &leg_can)
{
    cli::section("手爪配置");
    for (std::size_t i = 0; i < kClawArraySize; ++i)
    {
        const hands::ClawConfig &cfg = configs[i];
        const std::string tag = "[爪" + kLegNames[i] + "]";
        printTagged(tag, proto::sfmt(
                             "CAN 通道   : %s（应与腿 %s 的 %s 是同一条总线）\n"
                             "基地址     : %u（占用 ID %u..%u）\n"
                             "profile    : group %d%s\n"
                             "心跳       : %.2f s（固件看门狗 %.0f ms）",
                             cfg.can_channel.c_str(), kLegNames[i].c_str(),
                             leg_can[i].c_str(), cfg.base_id, cfg.base_id, cfg.base_id + 5U,
                             cfg.profile_group,
                             cfg.profile_group > 4 ? "（固件 PID 预设会退回 group 1）" : "",
                             cfg.heartbeat_s,
                             static_cast<double>(cfg.command_watchdog_ms)));
        if (cfg.can_channel != leg_can[i])
            printTagged(tag, proto::sfmt("⚠ 手爪通道 (%s) 与腿 %s 通道 (%s) 不同，那就不在一条总线上；"
                                         "本程序仍会各开各的 socket。",
                                         cfg.can_channel.c_str(), kLegNames[i].c_str(),
                                         leg_can[i].c_str()));
    }
    if (configs[0].base_id == configs[1].base_id)
        cli::note("两只手爪共用基地址 %u（各自在不同 CAN 通道上，不会冲突）", configs[0].base_id);
    if (options.claw_group > 4)
        cli::note("★ --claw-group %lld 超出固件内置预设 1..4，PID 会走 group 1 的默认表",
                  options.claw_group);
}

// =============================================================================
//  轨迹段：两条腿同拍驱动（节拍由本函数掌握），手爪按 HA/HB 轨迹异步跟随
//
//  控制逻辑全部收在 SingleLeg 里：tick() 内部完成 step / 日志行 / 手爪心跳 /
//  HA-HB 边沿检测与下发。本函数只做三件事：
//    1. 用同一个 TickClock 给两条腿产生同一拍；
//    2. 把 50 Hz 的轨迹插值成每拍的 4 关节目标；
//    3. 把两条腿的 4 行日志拼成一张 8 行的表交给共享 JointLogger。
//  手爪动作不再阻塞轨迹：类内部有 worker 线程，主环照常 tick()。
// =============================================================================

/// 一次轨迹运行的结果。
struct TrajectoryRunResult
{
    bool ok = true;           ///< 每轮都完整跑到底
    bool interrupted = false; ///< 被 Ctrl+C 中止
    std::string reason;       ///< ok 为 false 时的原因
};

/// 控制环的固定周期步进器：绝对时刻 sleep_until + 落后重对齐（不补发）。
class TickClock
{
public:
    explicit TickClock(double hz)
        : period_(std::chrono::duration_cast<Clock::duration>(
              std::chrono::duration<double>(hz > 0.0 ? 1.0 / hz : 0.005))),
          reacquire_(period_ * 5),
          next_(Clock::now()) {}

    /// 睡到下一个周期点，返回刚才这一拍实际用的周期（秒）。
    double wait()
    {
        next_ += period_;
        std::this_thread::sleep_until(next_);
        const auto now = Clock::now();
        if (next_ + reacquire_ < now) // 落后 5 拍就重新对齐，不补发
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

/// 把 50 Hz 的轨迹喂给 control_hz 的控制环，两条腿严格同一拍。
///
/// 与重构前的区别：手爪动作不再阻塞、不再顺延轨迹时间基准。HA/HB 的边沿在
/// SingleLeg::tick() 内部被检测并交给 worker 线程，关节照常按绝对时间前进。
/// @param chassis_faulted 非空时每拍询问底盘是否故障；true = 全系统保护停机。
TrajectoryRunResult runTrajectory(const Options &options, const TwoLegTrajectory &traj,
                                  const std::array<SingleLeg *, kLegCount> &legs,
                                  const std::array<const IClawTrajectory *, kClawCount> &claw_traj,
                                  const std::function<bool(std::string *)> &chassis_faulted = {})
{
    TrajectoryRunResult result;

    const double control_hz = legs[0]->controlHz() > 0.0 ? legs[0]->controlHz() : 200.0;
    const double period_s = 1.0 / control_hz;
    const long long print_divisor = std::max<long long>(1, std::llround(control_hz / kStatusHz));
    const double span = traj.durationS();
    if (span <= 0.0 || traj.pos_rad.empty())
    {
        result.ok = true;
        return result;
    }

    for (const SingleLeg *leg : legs)
    {
        if (leg->fatal())
        {
            result.ok = false;
            result.reason = leg->fatalReason();
            return result;
        }
    }

    long long finished = 0;
    bool stop_all = false;
    while (!stop_all)
    {
        const long long round = finished + 1;
        if (options.loop == 0)
            std::printf("\n=== 轨迹第 %lld 轮（--loop 0：无限循环，Ctrl+C 停）%.3f s ===\n",
                        round, span);
        else
            std::printf("\n=== 轨迹第 %lld/%lld 轮  %.3f s @ %.0f Hz ===\n", round, options.loop,
                        span, control_hz);

        std::array<LegFeedback, kLegCount> feedback{};
        std::array<LegTelemetry, kLegCount> telemetry{};
        bool broke = false;

        for (std::size_t i = 0; i < kLegCount && !broke; ++i)
        {
            std::string error;
            if (!legs[i]->beginRun(&error, claw_traj[i]))
            {
                std::fprintf(stderr, "\n[轨迹启动失败] 腿 %s：%s\n", kLegNames[i].c_str(),
                             error.c_str());
                result.ok = false;
                result.reason = error;
                broke = true;
            }
        }
        if (broke)
        {
            stop_all = true;
            break;
        }

        TickClock clock(control_hz);
        const Clock::time_point block_begin = Clock::now();
        bool reached_end = false;
        while (!hands::interrupted())
        {
            const double dt = clock.wait();
            const double t_local =
                std::chrono::duration<double>(clock.previous() - block_begin).count();
            if (t_local >= span)
            {
                reached_end = true;
                break;
            }

            std::array<double, kJointCount> row{};
            std::array<double, kJointCount> row_vel{};
            traj.sample(t_local, &row, &row_vel);

            std::array<LegTarget, kLegCount> targets{};
            for (std::size_t i = 0; i < kLegCount; ++i)
            {
                // Y 关节（slot 1 = Y1、slot 4 = Y2）**不追轨迹**：目标 = 当前实测。
                // 理由：Y1 转整条腿、Y2 绕腿轴自转，二者都是竖直轴、没有重力矩，
                // 轨迹里也全程恒定（A1 恒 0、B1 恒 180、A4/B4 恒 0）。
                // 让它们去追轨迹里的"绝对角度"，只会把「实机装配零点 与 轨迹假设」
                // 之间的差直接变成 kp·e —— 2026-12-08 上午 A1 就是因为偏 7.5°、
                // 而轨迹要求 0°，7.85 Nm 撞了 3.3 Nm 力矩门。
                // 目标跟随实测 ⇒ e≡0 ⇒ Y 关节力矩只剩 ±ff（<0.5 Nm），永不撞门；
                // Y 的实际朝向由用户人工对齐，程序不干预。
                const LegFeedback yfb = legs[i]->snapshot();
                for (unsigned slot = 1; slot <= 4; ++slot)
                {
                    const std::size_t col =
                        static_cast<std::size_t>(kLegColumnBase) * i + slot - 1;
                    const bool is_y = (slot == 1 || slot == 4);
                    if (is_y)
                    {
                        targets[i].at(slot).position_rad = yfb.joints[slot - 1].position_rad;
                        targets[i].at(slot).velocity_rad_s = 0.0;
                    }
                    else
                    {
                        targets[i].at(slot).position_rad = row[col];
                        targets[i].at(slot).velocity_rad_s = row_vel[col];
                    }
                }
            }

            for (std::size_t i = 0; i < kLegCount && !broke; ++i)
            {
                legs[i]->rig().loop_time_s = t_local;
                if (!legs[i]->tick(targets[i], dt, t_local, &feedback[i], &telemetry[i]))
                {
                    std::string reason;
                    legs[i]->faulted(&reason);
                    std::fprintf(stderr, "\n[保护停机] 腿 %s：%s\n", kLegNames[i].c_str(),
                                 reason.empty() ? "step() 失败" : reason.c_str());
                    markFatal(legs[i]->rig(), reason.empty() ? "step() 失败" : reason);
                    result.ok = false;
                    result.reason = legs[i]->fatalReason();
                    broke = true;
                }
            }
            if (broke)
                break;

            // 底盘故障 = 全系统停机：腿爪由既有的 broke/endRun 路径收尾，
            // 底盘保持线程已自行停发保持帧，0x02 由收尾段统一补发。
            if (chassis_faulted)
            {
                std::string chassis_reason;
                if (chassis_faulted(&chassis_reason))
                {
                    std::fprintf(stderr, "\n[保护停机] 底盘电机：%s（腿爪一并停机）\n",
                                 chassis_reason.c_str());
                    result.ok = false;
                    result.reason = "底盘电机故障：" + chassis_reason;
                    broke = true;
                    break;
                }
            }

            // ── 状态行（保持重构前的 target/feedback 顺序）─────────
            const long long tick_index = legs[0]->rig().tick;
            if (print_divisor > 0 && tick_index % print_divisor == 0)
            {
                std::printf("\r t=%7.3f", t_local);
                for (std::size_t i = 0; i < kLegCount; ++i)
                    for (unsigned slot = 1; slot <= 4; ++slot)
                        std::printf(" | %s%u %+7.4f/%+7.4f", kLegNames[i].c_str(), slot,
                                    targets[i].at(slot).position_rad,
                                    feedback[i].at(slot).position_rad);
                std::fflush(stdout);
            }
        }

        // 末帧补一拍：让 held_target 精确落在轨迹终点，endRun() 起的待命保活、
        // 以及 --loop N>1 的首尾衔接都不会留插值残差。
        if (reached_end && !broke && !hands::interrupted())
        {
            std::array<LegTarget, kLegCount> final_targets{};
            for (std::size_t i = 0; i < kLegCount; ++i)
            {
                // 与主循环保持一致：Y 关节（slot 1/4）跟随实测，不落轨迹末值，
                // 否则收尾这一拍 Y 会被拉回轨迹里的绝对角度（同样是 kp·e 跳变）。
                const LegFeedback yfb_end = legs[i]->snapshot();
                for (unsigned slot = 1; slot <= 4; ++slot)
                {
                    const std::size_t col =
                        static_cast<std::size_t>(kLegColumnBase) * i + slot - 1;
                    if (slot == 1 || slot == 4)
                        final_targets[i].at(slot).position_rad = yfb_end.joints[slot - 1].position_rad;
                    else
                        final_targets[i].at(slot).position_rad = traj.pos_rad.back()[col];
                }
            }
            for (std::size_t i = 0; i < kLegCount && !broke; ++i)
            {
                if (!legs[i]->tick(final_targets[i], period_s, span, &feedback[i], &telemetry[i]))
                {
                    std::string reason;
                    legs[i]->faulted(&reason);
                    markFatal(legs[i]->rig(),
                              reason.empty() ? "停止在末帧时 step() 失败" : reason);
                    result.ok = false;
                    result.reason = legs[i]->fatalReason();
                    broke = true;
                }
            }
        }

        std::printf("\n");
        for (SingleLeg *leg : legs)
            leg->endRun();

        if (broke)
        {
            stop_all = true;
            break;
        }
        if (hands::interrupted())
        {
            result.interrupted = true;
            stop_all = true;
            break;
        }
        for (const SingleLeg *leg : legs)
            if (leg->fatal())
            {
                result.ok = false;
                result.reason = leg->fatalReason();
                stop_all = true;
                break;
            }
        if (stop_all)
            break;

        ++finished;
        if (options.loop != 0 && finished >= options.loop)
            break;
    }

    if (!result.interrupted && result.reason.empty())
        result.ok = true;
    return result;
}

// =============================================================================
//  可选底盘电机：can4 上一台 3040（ID 1），MIT 内部 PD 全程保持 0 位
//
//  刻意不复用 LegController / leg_bringup：那是「4 关节 + 外挂编码器 + 参数
//  文档」的重型路径，底盘只有 1 台电机、无编码器、无参数文档条目。这里直接
//  用 CanBus（单接收线程 + 信箱）+ packMitCommand 组一个轻量保持器：
//    自检（查错/清错 → 0x71=0 → 0x1C=0 解抱闸 → 预热反馈）
//    → y 确认门 → 五次多项式慢速回 0（10 °/s，主线程阻塞推进）
//    → 后台线程按 control_hz 持续发保持帧（150 ms 无帧会 Faulted）。
//  故障（反馈超时 / 报错 / 被扭离 0 位超阈值）只 latch 标志并停发保持帧，
//  由主流程统一「先停腿爪、再停底盘」，不在本线程里碰腿。
// =============================================================================
class ChassisHolder
{
public:
    /// 回 0 速度（度/s）与到位容差（度），照抄腿臂 homing 默认值的口径。
    static constexpr double kHomingDegPerS = 10.0;
    static constexpr double kHomingToleranceDeg = 1.0;
    /// 保持期间被扭离 0 位超过该角度（度）判故障。保持刚度 40 Nm/rad、
    /// 钳位 2.64 Nm 时约 3.8° 就会力矩饱和，15° 已是明显异常。
    static constexpr double kHoldErrorLimitDeg = 15.0;
    /// 保持期间反馈速度超过该值（rad/s，电机端）判故障（正常保持应近 0）。
    static constexpr double kHoldSpeedLimitRadS = 3.0;
    static constexpr double kFeedbackTimeoutS = 0.15;

    explicit ChassisHolder(const Options &options)
        : bus_(options.chassis_can),
          motor_id_(static_cast<unsigned>(options.chassis_id)),
          model_(taihu::mitModel("3040")),
          kp_(options.chassis_kp),
          kd_(options.chassis_kd),
          torque_limit_nm_(options.chassis_torque_nm) {}

    ~ChassisHolder() { shutdown(); }

    ChassisHolder(const ChassisHolder &) = delete;
    ChassisHolder &operator=(const ChassisHolder &) = delete;

    /// 第一段：开总线 + 查错/清错 + MIT 模式 + 解抱闸 + 预热反馈。不出力。
    bool selfCheck(std::string *out_error)
    {
        try
        {
            bus_.attachJoint(motor_id_, model_);
            bus_.start();
        }
        catch (const std::exception &ex)
        {
            *out_error = proto::sfmt("底盘 CAN %s 打开失败：%s", bus_.interfaceName().c_str(),
                                     ex.what());
            return false;
        }

        // 0x0A 读错误位（重试 3 次：刚上电应答可能偏慢），非 0 则 0x0B 清 + 复核。
        uint32_t bits = 0;
        bool readable = false;
        for (int i = 0; i < 3; ++i)
        {
            if (bus_.readErrorBits(motor_id_, &bits))
            {
                readable = true;
                break;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
        if (!readable)
        {
            *out_error = proto::sfmt("底盘电机 ID %u 读 0x0A 无应答（检查 %s 接线/上电/ID）",
                                     motor_id_, bus_.interfaceName().c_str());
            return false;
        }
        if (bits != 0)
        {
            std::printf("  底盘错误位 0x%X，尝试 0x0B 清除 ...\n", bits);
            bool cleared = false;
            for (int i = 0; i < 3 && !cleared; ++i)
            {
                bus_.clearErrorBits(motor_id_);
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
                uint32_t after = 0;
                if (bus_.readErrorBits(motor_id_, &after) && after == 0)
                    cleared = true;
            }
            if (!cleared)
            {
                *out_error = proto::sfmt("底盘电机错误位 0x%X 清除失败，拒绝使能", bits);
                return false;
            }
            std::printf("  ✔ 底盘错误位已清空\n");
        }

        int32_t voltage = 0;
        if (bus_.readBusVoltage(motor_id_, &voltage))
            std::printf("  底盘母线电压：%d V\n", voltage);

        if (!bus_.setMitMode(motor_id_))
        {
            *out_error = "底盘电机 0x71=0（PT/MIT 模式）写入/读回失败";
            return false;
        }
        if (!bus_.releaseBrake(motor_id_))
        {
            *out_error = "底盘电机 0x1C=0 解抱闸失败（0x71 读回不通）";
            return false;
        }

        // 预热反馈流：驱动器是纯请求-应答的，先发零力矩 MIT 帧（kp=kd=0，
        // 不出力）直到收到首帧反馈，否则保持环第一拍就会误判反馈超时。
        if (!warmUpFeedback())
        {
            *out_error = "底盘电机反馈流预热失败（补发零力矩帧 0.5 s 仍无应答）";
            return false;
        }

        taihu::MitFeedback fb{};
        bus_.latestFeedback(motor_id_, &fb, nullptr);
        start_pos_rad_ = fb.position_rad;
        checked_ = true;
        std::printf("  ✔ 底盘自检通过：当前位置 %+.3f°（%s ID %u，3040 减速比 %.0f）\n",
                    start_pos_rad_ * kRadToDeg, bus_.interfaceName().c_str(), motor_id_,
                    model_.gear_ratio);
        return true;
    }

    /// 自检读到的当前位置（弧度），供确认门提示用。
    double startPositionRad() const { return start_pos_rad_; }

    /// 等待人工确认期间每拍调用：补发零力矩 MIT 帧（kp=kd=0，不出力）。
    /// 驱动器是纯请求-应答的，且 MIT 模式 150 ms 无帧会 Faulted——确认门
    /// 可能停留任意久，不喂帧电机就掉线了（回 0 第一拍必报反馈超时）。
    void idleTick()
    {
        if (checked_)
            bus_.sendFrame(taihu::packMitCommand(model_, motor_id_, 0.0, 0.0, 0.0, 0.0, 0.0));
    }

    /// 第二段：五次多项式慢速回 0（调用前必须已人工确认）。阻塞到到 0 或失败。
    /// @param on_tick 每拍回调（主流程用它喂腿臂保持帧/手爪心跳）。
    /// 到位后先以 0 位目标保持 1 s 让 PD 收敛，再按 1° 容差验收。
    bool homeToZero(double control_hz, const std::function<void()> &on_tick,
                    std::string *out_error)
    {
        if (!checked_)
        {
            *out_error = "底盘尚未自检";
            return false;
        }
        const double start = start_pos_rad_;
        const double dist_deg = std::abs(start) * kRadToDeg;
        // 峰值速度 = 1.875 × 平均速度（五次多项式），与腿臂 homing 同口径。
        double duration = dist_deg / kHomingDegPerS * 1.875;
        duration = std::max(duration, 0.5);
        if (duration > 120.0)
        {
            *out_error = proto::sfmt("底盘回 0 需要 %.1f s（超过 120 s），当前位置 %+.2f° 异常，"
                                     "请先人工排查",
                                     duration, start * kRadToDeg);
            return false;
        }
        std::printf("  底盘回 0：%+.3f° → 0°，规划 %.2f s（峰值约 %.1f °/s）\n",
                    start * kRadToDeg, duration, kHomingDegPerS);

        TickClock clock(control_hz);
        const Clock::time_point begin = Clock::now();
        while (!hands::interrupted())
        {
            clock.wait();
            const double t = std::chrono::duration<double>(clock.previous() - begin).count();
            const double u = std::min(t / duration, 1.0);
            const double s = u * u * u * (10.0 + u * (-15.0 + 6.0 * u));
            const double ds = 30.0 * u * u * (1.0 - u) * (1.0 - u);
            const double pos = start * (1.0 - s);
            const double vel = -start * ds / duration;
            if (!sendHoldFrame(pos, vel))
            {
                *out_error = "底盘回 0：MIT 帧发送失败";
                return false;
            }
            if (on_tick)
                on_tick();
            // 运动中跟踪容差放宽到 15°（只兜被卡住/丢步）；保持态的 1°
            // 口径不能套在回 0 途中，PD 滞后是正常的。
            std::string fault;
            if (checkFeedback(&fault, pos, kHoldErrorLimitDeg))
            {
                *out_error = "底盘回 0：" + fault;
                return false;
            }
            if (u >= 1.0)
                break;
        }
        if (hands::interrupted())
        {
            *out_error = "底盘回 0 被 Ctrl+C 中止";
            return false;
        }

        // 到位复核：容差内才算成功；否则保持 0 位再等 1 s 给 PD 收敛。
        for (int i = 0; i < static_cast<int>(control_hz); ++i)
        {
            clock.wait();
            if (!sendHoldFrame(0.0, 0.0))
            {
                *out_error = "底盘到位保持：MIT 帧发送失败";
                return false;
            }
            if (on_tick)
                on_tick();
            std::string fault;
            if (checkFeedback(&fault, 0.0, kHoldErrorLimitDeg))
            {
                *out_error = "底盘到位保持：" + fault;
                return false;
            }
        }
        taihu::MitFeedback fb{};
        bus_.latestFeedback(motor_id_, &fb, nullptr);
        if (std::abs(fb.position_rad) * kRadToDeg > kHomingToleranceDeg)
        {
            *out_error = proto::sfmt("底盘回 0 未到位：残余 %+.3f°（容差 %.1f°），"
                                     "可能被卡住或刚度不足",
                                     fb.position_rad * kRadToDeg, kHomingToleranceDeg);
            return false;
        }
        std::printf("  ✔ 底盘已到 0 位（残余 %+.3f°），进入后台保持\n",
                    fb.position_rad * kRadToDeg);
        return true;
    }

    /// 第三段：起后台保持线程，按 control_hz 持续发「目标 0」MIT 帧。
    void startHold(double control_hz)
    {
        if (!checked_ || holding_.load())
            return;
        stop_.store(false);
        holding_.store(true);
        const double period = 1.0 / (control_hz > 0.0 ? control_hz : 200.0);
        thread_ = std::thread([this, period]
                              { holdLoop(period); });
    }

    /// 保持线程是否在跑（startHold 之后、latch 故障 / shutdown 之前）。
    bool holding() const { return holding_.load(); }

    /// 底盘是否已 latch 故障（保持线程发现异常后置位并停发保持帧）。
    bool faulted(std::string *out_reason) const
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (fault_.empty())
            return false;
        if (out_reason)
            *out_reason = fault_;
        return true;
    }

    /// 停保持线程 → 发 0x02 停止/抱闸 → 关总线。可重复调用。
    void shutdown()
    {
        stop_.store(true);
        if (thread_.joinable())
            thread_.join();
        holding_.store(false);
        if (bus_.opened())
        {
            bus_.sendStop(motor_id_);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            bus_.stop();
        }
        checked_ = false;
    }

private:
    bool sendHoldFrame(double pos_rad, double vel_rad_s)
    {
        return bus_.sendFrame(
            taihu::packMitCommand(model_, motor_id_, kp_, kd_, pos_rad, vel_rad_s, 0.0));
    }

    bool warmUpFeedback()
    {
        const Clock::time_point deadline = Clock::now() + std::chrono::milliseconds(500);
        while (Clock::now() < deadline && !hands::interrupted())
        {
            // kp=kd=0、力矩 0：只请求反馈，不出力。
            bus_.sendFrame(taihu::packMitCommand(model_, motor_id_, 0.0, 0.0, 0.0, 0.0, 0.0));
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
            if (bus_.feedbackAgeSec(motor_id_) < kFeedbackTimeoutS)
                return true;
        }
        return false;
    }

    /// 反馈合理性：超时 / 驱动器报错 / 电流超钳位 / 跟踪误差过大。
    /// 回 0 运动中用宽容差（15°，只兜「被卡住/丢步」），保持态用 1°。
    /// 返回 true = 有故障。
    bool checkFeedback(std::string *out_fault, double expected_pos_rad = 0.0,
                       double tracking_limit_deg = 1.0) const
    {
        if (bus_.feedbackAgeSec(motor_id_) > kFeedbackTimeoutS)
        {
            *out_fault = proto::sfmt("反馈超时（>%.0f ms）", kFeedbackTimeoutS * 1000.0);
            return true;
        }
        taihu::MitFeedback fb{};
        if (!bus_.latestFeedback(motor_id_, &fb, nullptr))
        {
            *out_fault = "从未收到反馈";
            return true;
        }
        if (fb.error_code != 0)
        {
            *out_fault = proto::sfmt("驱动器报错码 0x%X", fb.error_code);
            return true;
        }
        // 发送侧力矩由 MIT 帧内部 PD 生成，这里用反馈电流反推是否顶到钳位。
        const double max_current = torque_limit_nm_ / (model_.kt_nm_per_a * model_.gear_ratio);
        if (std::abs(fb.current_a) > max_current * 1.25 + 0.1)
        {
            *out_fault = proto::sfmt("反馈电流 %.2f A 超过钳位对应值 %.2f A", fb.current_a,
                                     max_current);
            return true;
        }
        if (std::abs(fb.position_rad - expected_pos_rad) * kRadToDeg > tracking_limit_deg)
        {
            *out_fault = proto::sfmt("跟踪误差 %+.2f°（目标 %+.2f°，实测 %+.2f°，容差 %.1f°）",
                                     (fb.position_rad - expected_pos_rad) * kRadToDeg,
                                     expected_pos_rad * kRadToDeg, fb.position_rad * kRadToDeg,
                                     tracking_limit_deg);
            return true;
        }
        return false;
    }

    void latchFault(const std::string &reason)
    {
        std::lock_guard<std::mutex> lock(fault_mutex_);
        if (fault_.empty())
        {
            fault_ = reason;
            std::fprintf(stderr, "\n[底盘故障] %s\n", reason.c_str());
        }
    }

    void holdLoop(double period_s)
    {
        TickClock clock(1.0 / period_s);
        while (!stop_.load() && !hands::interrupted())
        {
            clock.wait();
            if (stop_.load())
                break;
            if (!sendHoldFrame(0.0, 0.0))
            {
                latchFault("保持帧发送失败");
                break;
            }
            // 保持态：跟踪容差 2°（回 0 验收容差是 1°，正常运行残余远小于
            // 此值；到 2° 说明被外力顶住或驱动异常），另兜被扭离/飞车。
            std::string fault;
            if (checkFeedback(&fault, 0.0, 2.0))
            {
                latchFault(fault);
                break;
            }
            taihu::MitFeedback fb{};
            bus_.latestFeedback(motor_id_, &fb, nullptr);
            if (std::abs(fb.position_rad) * kRadToDeg > kHoldErrorLimitDeg)
            {
                latchFault(proto::sfmt("被扭离 0 位 %+.2f°（阈值 %.0f°）",
                                       fb.position_rad * kRadToDeg, kHoldErrorLimitDeg));
                break;
            }
            if (std::abs(fb.speed_rad_s) > kHoldSpeedLimitRadS)
            {
                latchFault(proto::sfmt("反馈速度 %.2f rad/s 异常（阈值 %.1f）", fb.speed_rad_s,
                                       kHoldSpeedLimitRadS));
                break;
            }
        }
        holding_.store(false);
    }

    CanBus bus_;
    unsigned motor_id_;
    taihu::MitModel model_;
    double kp_;
    double kd_;
    double torque_limit_nm_;
    double start_pos_rad_ = 0.0;
    bool checked_ = false;

    std::atomic<bool> stop_{false};
    std::atomic<bool> holding_{false};
    std::thread thread_;
    mutable std::mutex fault_mutex_;
    std::string fault_;
};

} // namespace

// =============================================================================
//  main
//
//  流程：轨迹解析 → 参数/限位预检 → 两条 SingleLeg 构造（不碰硬件）
//  → 腿 A 串行开机自检（含手爪 A）→ 腿 B 串行开机自检（含手爪 B）
//  → （--chassis 时）底盘自检 + y 确认 + 慢速回 0 + 后台保持
//  → 双腿停在 0 位 → RUN 确认门 → 按 xlsx 轨迹逐拍下发 8 关节目标
//  （HA/HB 的 0/±1 边沿由 SingleLeg 转成异步手爪动作，不阻塞时间轴）
//  → 停在末帧保持 → 回车 / Ctrl+C 收尾退出。
// =============================================================================
int main(int argc, char **argv)
{
    // 会把 std::signal 注册的处理器覆盖掉。所以统一用 hands::interrupted() 判断。
    hands::install_interrupt_handler();

    Options options;
    const ParseResult parsed = parseOptions(argc, argv, &options);
    if (parsed.exit_now)
        return parsed.exit_code;
    if (!parsed.ok)
        return 1;

    std::printf("=== legs_two_claw_readxlsx 双腿双手爪 xlsx 轨迹 ===\n");

    // ── 轨迹文件定位 ────────────────────────────────────────────
    std::string xlsx_path = options.xlsx_path;
    {
        std::ifstream probe(xlsx_path);
        if (!probe.good())
        {
            const std::vector<std::string> candidates = {
                xlsx_path,
                std::string("trajectory/") + options.xlsx_path,
                std::string("../trajectory/") + options.xlsx_path,
                std::string("../../trajectory/") + options.xlsx_path,
            };
            std::string found;
            for (const std::string &candidate : candidates)
            {
                std::ifstream test(candidate);
                if (test.good())
                {
                    found = candidate;
                    break;
                }
            }
            if (found.empty())
            {
                std::fprintf(stderr, "找不到轨迹文件 %s，已依次尝试：\n", options.xlsx_path.c_str());
                for (const std::string &candidate : candidates)
                    std::fprintf(stderr, "  %s\n", candidate.c_str());
                std::fprintf(stderr, "请用 --xlsx <path> 显式指定。\n");
                return 1;
            }
            xlsx_path = found;
        }
    }
    std::printf("轨迹文件：%s\n", xlsx_path.c_str());

    TwoLegTrajectory traj;
    std::string error;
    if (!parseTrajectoryXlsx(xlsx_path, options.sheet_name, options.unit, &traj, &error))
    {
        std::fprintf(stderr, "轨迹解析失败：%s\n", error.c_str());
        return 1;
    }
    // HA/HB 的 0/±1 列直接变成采样表：阶跃保持，只在符号变化时产生边沿。
    std::array<TableClawTrajectory, kClawCount> claw_tables;
    for (int k = 0; k < kClawCount; ++k)
    {
        std::vector<double> claw_times;
        std::vector<int> claw_codes;
        claw_times.reserve(traj.time_s.size());
        claw_codes.reserve(traj.time_s.size());
        for (std::size_t i = 0; i < traj.time_s.size(); ++i)
        {
            claw_times.push_back(traj.time_s[i]);
            claw_codes.push_back(traj.claw_raw[i][static_cast<std::size_t>(k)]);
        }
        claw_tables[static_cast<std::size_t>(k)] =
            TableClawTrajectory(std::move(claw_times), std::move(claw_codes));
        if (!claw_tables[static_cast<std::size_t>(k)].valid())
        {
            std::fprintf(stderr, "手爪 %s 轨迹非法：%s\n", kClawColumn[k],
                         claw_tables[static_cast<std::size_t>(k)].error().c_str());
            return 1;
        }
    }

    std::printf("工作表  ：%s\n", traj.sheet.c_str());
    std::printf("样点数  ：%zu\n", traj.sampleCount());
    std::printf("总时长  ：%.3f s\n", traj.durationS());
    std::printf("平均间隔：%.5f s（名义 %.0f Hz）\n", traj.intervalS(), kNominalTrajectoryHz);
    std::printf("数值单位：%s（HA/HB 不参与单位判定）\n",
                traj.used_degree ? "度" : "弧度");

    // 采样间隔一致性告警
    {
        double min_dt = 1e9;
        double max_dt = 0.0;
        for (std::size_t i = 1; i < traj.sampleCount(); ++i)
        {
            const double dt = traj.time_s[i] - traj.time_s[i - 1];
            min_dt = std::min(min_dt, dt);
            max_dt = std::max(max_dt, dt);
        }
        const double nominal = 1.0 / kNominalTrajectoryHz;
        if (max_dt > nominal * 1.5 || min_dt < nominal * 0.5)
        {
            std::printf("⚠ 采样间隔不均匀：最小 %.5f s，最大 %.5f s，名义 %.5f s。\n"
                        "  本程序用线性插值按真实时间戳取点，不会因为间隔不匀而跑偏，\n"
                        "  但请确认表是不是被手工改过。\n",
                        min_dt, max_dt, nominal);
        }
    }

    // ── 8 关节起止与极值 ────────────────────────────────────────
    std::printf("\n关节轨迹概览（关节端，度）：\n");
    std::printf("  列   起点       终点       最小       最大     峰值速度(rad/s)\n");
    for (int j = 0; j < kJointCount; ++j)
    {
        double lo = traj.pos_rad.front()[j];
        double hi = lo;
        double peak_rate = 0.0;
        for (std::size_t i = 0; i < traj.sampleCount(); ++i)
        {
            lo = std::min(lo, traj.pos_rad[i][j]);
            hi = std::max(hi, traj.pos_rad[i][j]);
        }
        for (std::size_t i = 1; i < traj.sampleCount(); ++i)
        {
            const double dt = traj.time_s[i] - traj.time_s[i - 1];
            if (dt <= 0.0)
                continue;
            const double rate =
                (traj.pos_rad[i][j] - traj.pos_rad[i - 1][j]) / dt;
            peak_rate = std::max(peak_rate, std::abs(rate));
        }
        std::printf("  %-3s  %+8.3f  %+8.3f  %+8.3f  %+8.3f   %8.4f\n",
                    kJointColumn[j], traj.pos_rad.front()[j] * kRadToDeg,
                    traj.pos_rad.back()[j] * kRadToDeg, lo * kRadToDeg, hi * kRadToDeg,
                    peak_rate);
    }

    // ── 手爪事件表 ──────────────────────────────────────────────
    if (options.no_claw)
    {
        std::printf("\n已指定 --no-claw：忽略 HA/HB 手爪事件。\n");
    }
    else
    {
        for (int k = 0; k < kClawCount; ++k)
        {
            // 边沿 = 与上一次非 0 符号不同。0 不重置符号，也不产生事件。
            struct Edge
            {
                std::size_t index;
                double time_s;
                int action;
                bool flip;
            };
            std::vector<Edge> edges;
            int last_sign = 0;
            for (std::size_t i = 0; i < traj.claw_raw.size(); ++i)
            {
                const int sign = traj.claw_raw[i][static_cast<std::size_t>(k)];
                if (sign == 0 || sign == last_sign)
                    continue;
                edges.push_back(Edge{i, traj.time_s[i], sign, last_sign != 0});
                last_sign = sign;
            }
            std::printf("\n手爪 %s（腿 %s）轨迹：共 %zu 次下发\n", kClawColumn[k],
                        k == 0 ? "A" : "B", edges.size());
            if (edges.empty())
            {
                std::printf("  （整条轨迹没有出现 1 或 -1，本手爪全程不动）\n");
                continue;
            }
            std::printf("  #  帧号   时间(s)   动作           说明\n");
            for (std::size_t e = 0; e < edges.size(); ++e)
                std::printf("  %-2zu %-6zu %8.3f   %-14s %s\n", e + 1, edges[e].index,
                            edges[e].time_s, clawActionName(edges[e].action),
                            edges[e].flip ? "变号 → 先 abort 再下发" : "首次下发");
        }
    }

    if (options.loop == 0)
        std::printf("\n循环次数：无限（--loop 0，需 Ctrl+C 才停）\n");
    else
        std::printf("\n循环次数：%lld\n", options.loop);

    // ── 200 Hz 插值抽查：真正跑一遍 sample()，让人肉眼确认插值连续 ──
    if (options.dry_run)
    {
        std::printf("\n200 Hz 采样抽查（前 6 拍 + 末 3 拍，关节端度）：\n");
        std::printf("  时间(s)     A1       A2       A3       A4       B1       B2       B3       B4\n");
        const double period = 0.005;
        const std::size_t total_ticks =
            static_cast<std::size_t>(std::llround(traj.durationS() / period)) + 1;
        auto printTick = [&traj](std::size_t tick, double period_s) {
            const double t = static_cast<double>(tick) * period_s;
            std::array<double, kJointCount> row{};
            traj.sample(t, &row);
            std::printf("  %8.4f", t);
            for (int j = 0; j < kJointCount; ++j)
                std::printf(" %+8.3f", row[j] * kRadToDeg);
            std::printf("\n");
        };
        for (std::size_t tick = 0; tick < 6 && tick < total_ticks; ++tick)
            printTick(tick, period);
        if (total_ticks > 9)
            std::printf("  ...\n");
        for (std::size_t tick = total_ticks >= 3 ? total_ticks - 3 : 0; tick < total_ticks; ++tick)
            printTick(tick, period);
    }

    // ── 参数文档 / 限位预检 / 手爪配置 ─────────────────────────
    TwoLegParams two;
    if (!loadTwoLegParams(options, &two, &error))
    {
        std::fprintf(stderr, "%s\n", error.c_str());
        return 1;
    }
    if (!precheckTrajectoryLimits(two, traj))
        return 1;

    std::array<hands::ClawConfig, kClawArraySize> claw_configs = buildClawConfigs(options);
    const std::array<std::string, kLegCount> leg_can = {two.params[0].can_interface,
                                                             two.params[1].can_interface};
    if (!options.no_claw)
        printClawConfigs(options, claw_configs, leg_can);

    if (options.chassis)
    {
        cli::section("底盘电机配置（--chassis）");
        std::printf("  CAN 通道   : %s（1 Mbps，独立总线）\n", options.chassis_can.c_str());
        std::printf("  电机       : 3040（CRA-RI30-40，内部减速比 101）  ID %lld\n",
                    options.chassis_id);
        std::printf("  控制       : MIT 内部 PD 全程保持 0 位  kp=%.1f kd=%.2f  力矩钳位 %.2f Nm\n",
                    options.chassis_kp, options.chassis_kd, options.chassis_torque_nm);
        std::printf("  自检       : 双腿放行后 查错→解抱闸→y 确认→慢速回 0（%.0f °/s）→后台保持\n",
                    ChassisHolder::kHomingDegPerS);
        std::printf("  故障策略   : 反馈超时/报错/被扭离 0 位超 %.0f° → 停整个系统（腿+爪+底盘）\n",
                    ChassisHolder::kHoldErrorLimitDeg);
        for (const std::string &can : leg_can)
            if (can == options.chassis_can)
            {
                std::fprintf(stderr, "底盘 CAN 通道 %s 与腿臂总线重名，电机 ID 会冲突；"
                                     "请用 --chassis-can 指定独立总线\n",
                             options.chassis_can.c_str());
                return 1;
            }
    }

    std::printf("\n控制频率=%.2f Hz  轨迹 %.0f Hz  腿臂日志=%.0f Hz\n", two.control_hz,
                kNominalTrajectoryHz, kLogHz);
    std::printf("腿臂日志：%s（爪A）  %s（爪B）\n", options.log_path_a.c_str(),
                options.log_path_b.c_str());
    if (options.motor_log)
    {
        std::printf("电机日志：%s（爪A）  %s（爪B）\n", options.motor_log_path_a.c_str(),
                    options.motor_log_path_b.c_str());
    }
    if (!options.no_claw)
    {
        std::printf("手爪日志：%s（爪A）  %s（爪B）\n", options.claw_log_a.c_str(),
                    options.claw_log_b.c_str());
    }

    if (options.dry_run)
    {
        std::printf("\ndry-run：未打开 CAN、未打开编码器、未解抱闸、未运动、未与手爪通讯"
                    "（含底盘 %s）。\n",
                    options.chassis ? options.chassis_can.c_str() : "未启用");
        return 0;
    }

    // ── 构造两条腿的控制对象（此时仍不碰硬件）───────────────────
    // 共享串口必须最先声明：析构顺序反过来会让 LegController 在 shutdown() 里
    // 访问已经关掉的串口。这里再显式 close/reset 一次，双保险。
    std::unique_ptr<SharedRs485Port> shared_port = std::make_unique<SharedRs485Port>();
    std::array<std::unique_ptr<SingleLeg>, kLegCount> legs;

    for (std::size_t i = 0; i < kLegCount; ++i)
    {
        SingleLeg::Options leg_options;
        leg_options.params_path = two.path;
        leg_options.leg_name = kLegNames[i];
        leg_options.claw_enabled = !options.no_claw;
        leg_options.claw_can = (i == 0) ? options.claw_can_a : options.claw_can_b;
        leg_options.claw_base_id = static_cast<int>(options.claw_base_id);
        leg_options.claw_group = static_cast<int>(options.claw_group);
        leg_options.encoder_device = options.encoder_device;
        // 编码器覆盖与回零减速都已在 loadTwoLegParams 里做过一遍，
        // 这里必须关掉，否则回零速度会被减两次。
        leg_options.homing_slow = false;
        // 关节日志按腿分开：每条腿自己一个 DataLogger，文件互不覆盖。
        // （旧实现把 8 个关节拼成一张表由外部 JointLogger 维护，已废弃。）
        leg_options.log_path = (i == 0) ? options.log_path_a : options.log_path_b;
        leg_options.claw_log_path = (i == 0) ? options.claw_log_a : options.claw_log_b;
        leg_options.motor_log_path =
            options.motor_log ? ((i == 0) ? options.motor_log_path_a : options.motor_log_path_b)
                              : std::string();
        leg_options.log_hz = kLogHz;
        leg_options.motor_log_hz = kLogHz;
        leg_options.control_hz = 0.0; // 0 = 取参数文档里的 control_hz
        // 状态行由下面的 runTrajectory 统一拼（顺序是 target 在前，保持原样）。
        leg_options.status_hz = 0.0;
        leg_options.print_status = false;
        leg_options.bringup.enable_probe = options.enable_probe;
        leg_options.bringup.skip_unlock = options.skip_unlock;
        leg_options.bringup.skip_homing = options.no_homing;
        leg_options.bringup.zero_encoder = options.zero_encoder;
        // 「手爪配置」段已经在 dry-run 之前打印过，自检里不再重复
        leg_options.bringup.print_claw_config = false;

        try
        {
            legs[i] = std::make_unique<SingleLeg>(leg_options, shared_port.get());
        }
        catch (const std::exception &ex)
        {
            std::fprintf(stderr, "构造腿 %s 控制器失败：%s\n", kLegNames[i].c_str(), ex.what());
            return 1;
        }
    }

    // ── 开机自检：腿 A 整条流程走完，再开始腿 B（串行）─────────────
    int code = 0;
    // bringUp() 返回即自动进入待命保活：后台线程按 control_hz 保持 0 位，
    // 手爪按心跳兜底。主线程被另一条腿的自检 / 回零 / 手爪自检长时间占住，
    // 已放行的腿也不会 150 ms 掉帧进 Faulted。
    for (std::size_t i = 0; i < kLegCount; ++i)
    {
        cli::section(proto::sfmt("腿 %s 开机自检（%zu/%zu）", kLegNames[i].c_str(), i + 1,
                                 kLegCount)
                         .c_str());
        const leg_bringup::BringUpResult bringup = legs[i]->bringUp();
        if (bringup.exit_code != 0)
        {
            std::fprintf(stderr, "\n腿 %s 开机自检未通过：%s\n", kLegNames[i].c_str(),
                         bringup.message.empty() ? "（无详细信息）" : bringup.message.c_str());
            code = bringup.exit_code;
            break;
        }
        if (i + 1 < kLegCount)
            std::printf("\n腿 %s 已放行，后台线程按 %.0f Hz 继续保持 0 位，"
                        "手爪 %s 每 %.2f s 补一次心跳；接着自检腿 %s。\n",
                        kLegNames[i].c_str(), two.control_hz, kLegNames[i].c_str(),
                        (legs[i]->clawOpen() && legs[i]->claw() != nullptr)
                            ? legs[i]->claw()->config().heartbeat_s
                            : 0.0,
                        kLegNames[i + 1].c_str());
    }

    // ── 可选底盘电机：双腿（含手爪）都放行之后才自检 ────────────────
    // 底盘保持线程独立于腿的后台补帧线程；这里的主线程阻塞段（自检往返、
    // y 确认门、慢速回 0）都由 idleTick / on_tick 继续喂腿臂保持帧与手爪心跳。
    std::unique_ptr<ChassisHolder> chassis_holder;
    if (code == 0 && options.chassis)
    {
        cli::section(proto::sfmt("底盘电机开机自检（can 通道 %s）", options.chassis_can.c_str())
                         .c_str());
        chassis_holder = std::make_unique<ChassisHolder>(options);
        std::array<bool, kLegCount> chassis_gate_fault{};
        auto legs_tick = [&]
        {
            for (std::size_t i = 0; i < kLegCount; ++i)
                leg_bringup::idleTick(legs[i]->rig(), &chassis_gate_fault[i]);
        };
        // 确认门专用：额外给底盘喂零力矩帧（MIT 150 ms 无帧会 Faulted，
        // 等人输入的这几秒不喂帧，回 0 第一拍就会报反馈超时）。
        // 回 0/保持阶段不能混入零力矩帧，所以只在 waitLine 用这个版本。
        auto chassis_gate_tick = [&]
        {
            legs_tick();
            if (chassis_holder)
                chassis_holder->idleTick();
        };

        std::string chassis_error;
        if (!chassis_holder->selfCheck(&chassis_error))
        {
            std::fprintf(stderr, "\n底盘电机自检未通过：%s\n", chassis_error.c_str());
            code = 1;
        }
        else
        {
            // y 确认门：解抱闸已完成（电机可自由转动），接下来慢速回 0 会动。
            std::string line;
            const leg_bringup::LineState state = leg_bringup::waitLine(
                chassis_gate_tick,
                proto::sfmt("  ⚠ 底盘电机已解抱闸，即将从 %+.3f° 慢速回 0 位。"
                            "确认底盘周围无人无障碍，输入 y 回车执行，其它任何输入都取消: ",
                            chassis_holder->startPositionRad() * kRadToDeg),
                &line);
            const bool confirmed =
                state == leg_bringup::LineState::Ok &&
                (line == "y" || line == "Y" || line == "yes" || line == "YES");
            if (state == leg_bringup::LineState::Interrupted)
                code = 2;
            else if (!confirmed)
            {
                std::printf("\n已取消底盘回 0，底盘不上电保持；整体退出。\n");
                code = 1;
            }
            else if (!chassis_holder->homeToZero(two.control_hz, legs_tick, &chassis_error))
            {
                std::fprintf(stderr, "\n底盘回 0 失败：%s\n", chassis_error.c_str());
                code = 1;
            }
            else
            {
                chassis_holder->startHold(two.control_hz);
                std::printf("底盘电机已放行，后台线程按 %.0f Hz 保持 0 位。\n", two.control_hz);
            }
        }
    }

    if (code == 0)
    {
        // ── 双腿 + 双手爪按 xlsx 轨迹运动 ──────────────────────────
        std::printf("\n=== 双腿臂已上电并停在 0 位，两只手爪已自检完成%s ===\n",
                    chassis_holder && chassis_holder->holding() ? "，底盘电机保持 0 位" : "");
        std::printf("接下来按 %s 的轨迹运动（%.3f s/轮，控制 %.0f Hz，轨迹 %.0f Hz 插值）。\n",
                    xlsx_path.c_str(), traj.durationS(), two.control_hz, kNominalTrajectoryHz);

        // ── 跑前位姿核对（2026-12-08 新增）──────────────────────────
        // --no-homing 只把 energize 的"期望起点"设成实测，**并不校验实测 vs 轨迹首帧**。
        // 两者差得多时，第一拍 kp·e 会直接撞跟踪误差门或力矩门（当天连续踩了两次：
        // A1 偏 7.5° 撞 3.3 Nm 门；A2 在 0° 而首帧 −34.35° 撞 10° 误差门）。
        // 这里在开跑前把 8 个关节逐个列出来，偏差大的直接标出来。
        {
            std::array<double, kJointCount> q_first{};
            std::array<double, kJointCount> q_vtmp{};
            traj.sample(0.0, &q_first, &q_vtmp);
            double worst = 0.0;
            std::printf("\n跑前位姿核对（实测 vs 轨迹首帧）：\n");
            std::printf("  %-5s %10s %10s %9s\n", "关节", "实测°", "首帧°", "偏差°");
            for (std::size_t i = 0; i < kLegCount; ++i)
            {
                const LegFeedback fb = legs[i]->snapshot();
                for (unsigned slot = 1; slot <= 4; ++slot)
                {
                    const std::size_t col = kLegColumnBase * i + slot - 1;
                    const double act = fb.joints[slot - 1].position_rad * kRadToDeg;
                    // Y 轴（slot 1/4）不追轨迹，目标就是实测本身 ⇒ 偏差恒为 0，
                    // 不参与判定（用户人工对齐、程序不干预）。
                    if (slot == 1 || slot == 4)
                    {
                        std::printf("  %s%-4u %10.2f %10s %9s    Y 轴：跟随实测，不校验\n",
                                    i == 0 ? "A" : "B", slot, act, "—", "—");
                        continue;
                    }
                    const double tgt = q_first[col] * kRadToDeg;
                    const double d = act - tgt;
                    worst = std::max(worst, std::abs(d));
                    std::printf("  %s%-4u %10.2f %10.2f %+9.2f%s\n",
                                i == 0 ? "A" : "B", slot, act, tgt, d,
                                std::abs(d) > 3.0 ? "  ← 偏大" : "");
                }
            }
            if (worst > 3.0)
            {
                std::printf("\n⚠⚠ 最大偏差 %.2f° —— 照跑会在第一拍撞保护门。\n", worst);
                std::printf("   处置：① 把机器人摆到「首帧」那一列的位置；或\n");
                std::printf("         ② 重生成轨迹让过渡起点=实测：\n");
                std::printf("            python3 make_transition_xlsx.py --qbase <8 个实测角度>\n");
            }
            else
            {
                std::printf("✓ 全部关节偏差 ≤3.0°（实际最大 %.2f°）\n", worst);
            }
        }
        std::array<bool, kLegCount> fault_reported{};

        // RUN 确认门：轨迹一旦开跑就是两条腿同时大范围运动，必须人工放行。
        std::string line;
        bool run_traj = false;
        {
            const leg_bringup::LineState state = leg_bringup::waitLine(
                [&]
                {
                    for (std::size_t i = 0; i < kLegCount; ++i)
                        leg_bringup::idleTick(legs[i]->rig(), &fault_reported[i]);
                },
                "  确认双腿/双手爪周围无人无障碍，输入 RUN 回车开始跑轨迹，"
                "其它任意输入则跳过轨迹: ",
                &line);
            if (state == leg_bringup::LineState::Interrupted)
                code = 2;
            else if (state == leg_bringup::LineState::Ok && upperCase(line) == "RUN")
                run_traj = true;
        }

        if (code == 0 && run_traj)
        {
            // ── 轨迹段的日志 ────────────────────────────────────────
            // 三层日志（电机 / 关节 / 手爪）由每条腿自己的 DataLogger 负责，
            // 在 SingleLeg::beginRun() 里打开、endRun() 里关闭，所以只有轨迹段
            // 入 CSV，自检/回零/待命段不会写进表里。
            std::array<SingleLeg *, kLegCount> leg_ptrs{};
            std::array<const IClawTrajectory *, kClawCount> claw_ptrs{};
            for (std::size_t i = 0; i < kLegCount; ++i)
            {
                leg_ptrs[i] = legs[i].get();
                claw_ptrs[i] = options.no_claw ? nullptr : &claw_tables[i];
            }

            const TrajectoryRunResult run = runTrajectory(
                options, traj, leg_ptrs, claw_ptrs,
                chassis_holder ? std::function<bool(std::string *)>(
                                     [&](std::string *reason)
                                     { return chassis_holder->faulted(reason); })
                               : std::function<bool(std::string *)>{});
            if (run.interrupted)
            {
                code = 2;
                std::printf("\n轨迹被 Ctrl+C 中止。\n");
            }
            else if (!run.ok)
            {
                code = 1;
                std::fprintf(stderr, "\n轨迹未跑完：%s\n",
                             run.reason.empty() ? "（无详细信息）" : run.reason.c_str());
            }
            else
            {
                std::printf("\n=== 轨迹跑完（%lld 轮），双腿停在末帧 ===\n",
                            options.loop == 0 ? 0LL : options.loop);
            }

            // endRun() 已经把日志关掉了，这里只汇报行数。
            for (std::size_t i = 0; i < kLegCount; ++i)
            {
                std::printf("腿 %s 关节日志 %llu 行 → %s\n", kLegNames[i].c_str(),
                            legs[i]->loggedRows(),
                            (i == 0 ? options.log_path_a : options.log_path_b).c_str());
                if (options.motor_log)
                    std::printf("腿 %s 电机日志 %llu 行 → %s\n", kLegNames[i].c_str(),
                                legs[i]->motorLoggedRows(),
                                (i == 0 ? options.motor_log_path_a : options.motor_log_path_b)
                                    .c_str());
            }
        }
        else if (code == 0)
        {
            std::printf("\n已跳过轨迹，双腿保持 0 位。\n");
        }
    }

    if (code == 0)
    {
        // ── 双腿停在 0 位等回车 / Ctrl+C 收尾 ───────────────────────
        std::printf("\n=== 双腿臂停在 0 位，两只手爪待命中 ===\n");
        std::array<bool, kLegCount> fault_reported{};
        std::string line;
        {
            // 两条腿都由 bringUp()/endRun() 起的后台线程保持；这里只负责手爪
            // 心跳与故障判断。底盘由自己的保持线程守着，fault 在这里统一收。
            const leg_bringup::LineState state = leg_bringup::waitLine(
                [&]
                {
                    for (std::size_t i = 0; i < kLegCount; ++i)
                        leg_bringup::idleTick(legs[i]->rig(), &fault_reported[i]);
                },
                "  按回车结束，或直接按 Ctrl+C 退出 ... ", &line);
            if (state == leg_bringup::LineState::Interrupted)
                code = 2;
        }
        if (code == 0)
        {
            for (const std::unique_ptr<SingleLeg> &leg : legs)
                if (leg->rig().fatal)
                {
                    code = 1;
                    break;
                }
        }
        if (code == 0 && chassis_holder)
        {
            std::string chassis_reason;
            if (chassis_holder->faulted(&chassis_reason))
            {
                std::fprintf(stderr, "\n待命期间底盘电机故障：%s\n", chassis_reason.c_str());
                code = 1;
            }
        }
        if (code == 0)
            std::printf("\n=== 已按要求停在 0 位并退出 ===\n");
    }

    // ── 收尾：先停手爪，再停腿臂，最后停底盘 ──────────────────────
    // shutdown() 内部已按「停手爪心跳线程 → 掐手爪动作并 STOP → 关日志 →
    // 停腿臂」的固定顺序收尾，这里只要逐个调用即可。
    for (std::unique_ptr<SingleLeg> &leg : legs)
        if (leg)
            leg->shutdown();
    // 腿控制器完全销毁后才关共享串口：shutdown() 内部还会碰 shared_port_。
    for (std::unique_ptr<SingleLeg> &leg : legs)
        leg.reset();
    shared_port->close();
    shared_port.reset();
    // 底盘最后停：保持线程 join → 0x02 停止/抱闸 → 关 can4。
    if (chassis_holder)
    {
        chassis_holder->shutdown();
        chassis_holder.reset();
        if (options.chassis)
            std::printf("底盘电机已停止并抱闸。\n");
    }

    std::printf("\n=== 退出码 %d ===\n", code);
    return code;
}
