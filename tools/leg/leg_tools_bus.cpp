/**
 * @file leg_tools_bus.cpp
 * @brief leg_tools 的「总线工具」子菜单（原 taihu_motor_tools.cpp 的 7 个工具）。
 *
 * 与原始 demo 的差异：CAN 接口由调用方打开，本文件不再负责选择总线/开关接口。
 */

#include "leg_tools_common.h"
#include "leg_tools_menus.h"

#include <unistd.h>

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <string>
#include <thread>

#include "taihu/motor_controller.h"
#include "taihu_tools.h"

namespace leg_tools {
namespace {

using taihu::MotorController;

// =====================================================================
// 工具 1：扫描总线上的 CAN ID
// =====================================================================
/// @return true 扫描正常跑完；false 被 Ctrl+C 中止（调用方应退出整个程序）。
///
/// 每读一个 ID 最多阻塞 kReadTotalTimeoutMs(1 s)，127 个 ID 最坏要等 2 分钟。
/// 因此必须逐轮检查终止标志：Ctrl+C 后最多再等当前这一个 ID 的超时即可退出。
bool toolScan(taihu::CanInterface& can) {
    // 进度行靠 \r 原地刷新，重定向到文件时会拼成一长串，所以只在终端下刷新
    const bool tty = ::isatty(STDOUT_FILENO) != 0;
    std::printf("[信息] 开始扫描 CAN ID 1~127 ...（随时 Ctrl+C 可直接退出）\n");
    std::fflush(stdout);
    int found = 0;
    bool interrupted = false;
    for (uint32_t id = 1; id <= 127; ++id) {
        if (terminateRequested()) {
            interrupted = true;
            break;
        }
        if (tty) {
            std::printf("\r[信息] 正在扫描 ID=%u/127 ...", id);
            std::fflush(stdout);
        }
        MotorController joint(can, id, id);
        int32_t cnt = 0;
        if (joint.readPositionCnt(cnt)) {
            std::printf("%s[发现] ID=%u，位置=%d cnt (%.3f rad)\n", tty ? "\r" : "", id, cnt,
                        static_cast<double>(cnt) * 2.0 * 3.14159265358979323846 / 262144.0);
            std::fflush(stdout);
            ++found;
        }
    }
    if (interrupted) {
        // 进度行没有换行，先收尾再打印，避免与退出提示挤在同一行
        std::printf("%s\n[信息] 扫描已中止（Ctrl+C），已扫到的设备共 %d 个\n", tty ? "\r" : "",
                    found);
        return false;
    }
    std::printf("%s[信息] 扫描结束，共发现 %d 个设备\n", tty ? "\r" : "", found);
    return true;
}

// =====================================================================
// 工具 2：通信诊断
// =====================================================================
void toolDiag(taihu::CanInterface& can) {
    const uint32_t can_id = static_cast<uint32_t>(inputInt("请输入电机 CAN ID（1~127，默认 1）：", 1, 1, 127));
    taihu::diagnose(can, can_id);
}

// =====================================================================
// 工具 3：修改 CAN ID
// =====================================================================
void toolChangeId(taihu::CanInterface& can) {
    const uint32_t cur_id =
        static_cast<uint32_t>(inputInt("请输入电机当前 CAN ID（1~127，默认 1）：", 1, 1, 127));
    const int new_id_in = inputInt("请输入新 CAN ID（1~127，且不能与当前相同）：", 0, 1, 127);
    if (new_id_in < 1 || new_id_in > 127) {
        std::printf("[错误] 新 ID 必须在 1~127 之间，未修改\n");
        return;
    }
    const uint32_t new_id = static_cast<uint32_t>(new_id_in);
    if (new_id == cur_id) {
        std::printf("[错误] 新 ID 与当前 ID 相同，未修改\n");
        return;
    }

    char warning[256];
    std::snprintf(warning, sizeof warning,
                  "[警告] 即将把 ID=%u 改为 ID=%u，并写入电机 Flash。"
                  "改错后只能靠逐个 ID 试读找回！",
                  cur_id, new_id);
    if (!confirmYes(warning)) return;

    if (taihu::changeCanId(can, cur_id, new_id)) {
        std::printf("[提示] 已改为 ID=%u，断电重新上电后生效\n", new_id);
    } else {
        std::printf("[错误] 修改 CAN ID 失败\n");
    }
}

// =====================================================================
// 工具 4：恢复出厂设置
// =====================================================================
void toolResetFactory(taihu::CanInterface& can) {
    const uint32_t can_id =
        static_cast<uint32_t>(inputInt("请输入电机 CAN ID（1~127，默认 1）：", 1, 1, 127));
    char warning[256];
    std::snprintf(warning, sizeof warning,
                  "[警告] 即将对 ID=%u 执行恢复出厂设置，参数将被清除！", can_id);
    if (!confirmYes(warning)) return;
    const bool ok = taihu::resetFactory(can, can_id);
    std::printf("%s\n", ok ? "[信息] 恢复出厂设置成功" : "[错误] 恢复出厂设置失败");
}

// =====================================================================
// 工具 5：编码器标零
// =====================================================================
void toolSetZero(taihu::CanInterface& can) {
    const uint32_t can_id =
        static_cast<uint32_t>(inputInt("请输入电机 CAN ID（1~127，默认 1）：", 1, 1, 127));

    char warning[256];
    std::snprintf(warning, sizeof warning,
                  "[警告] 即将把 ID=%u 的当前姿态设为编码器零点并写入 Flash。"
                  "零位写错后所有绝对角度都会偏移，且无法撤销！",
                  can_id);
    if (!confirmYes(warning)) return;

    const bool ok = taihu::setZeroPosition(can, can_id);
    std::printf("%s\n", ok ? "[信息] 标零成功" : "[错误] 标零失败");
}

// =====================================================================
// 工具 6：打开刹车并重新标零
// =====================================================================
void toolOpenBreak(taihu::CanInterface& can) {
    const uint32_t can_id =
        static_cast<uint32_t>(inputInt("请输入电机 CAN ID（1~127，默认 1）：", 1, 1, 127));

    char warning[384];
    std::snprintf(warning, sizeof warning,
                  "[警告] 即将对 ID=%u 清除错误并发送 0x1C=0 进入电流控制模式（解除抱闸）。"
                  "之后电机处于零转矩自由状态，请确认负载已固定、不会自由坠落！",
                  can_id);
    if (!confirmYes(warning)) return;

    MotorController joint(can, can_id, can_id);

    joint.clearError();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));

    if (!joint.setTargetCurrent(0)) {
        joint.stop();
        std::printf("[错误] 打开刹车（使能）失败\n");
        return;
    }
    std::printf("[信息] 刹车已打开，电机可自由旋转，请手动旋转到目标位置\n");

    if (!confirmYes("[提示] 旋转完成后需要把当前位置写为编码器零点（写入 Flash）。")) {
        if (joint.stop()) {
            std::printf("[信息] 未保存零位，刹车已重新抱死\n");
        } else {
            std::printf("[警告] 未保存零位，且抱闸帧发送失败——电机可能仍处于自由状态，"
                        "请使用现场急停或断电！\n");
        }
        return;
    }

    const bool ok = taihu::setZeroPosition(can, can_id);
    // 无论标零成功与否都必须重新抱闸：setTargetCurrent(0) 之后驱动器一直处于使能状态，
    // 不发 0x02 就不会抱死，负载会一直自由下垂。
    if (joint.stop()) {
        std::printf("[信息] 刹车已关闭（重新抱闸）\n");
    } else {
        std::printf("[警告] 抱闸帧发送失败——电机可能仍处于自由状态，"
                    "请使用现场急停或断电！\n");
    }
    std::printf("%s\n", ok ? "[信息] 标零成功" : "[错误] 标零失败");
}

// =====================================================================
// 工具 7：设置低压阈值
// =====================================================================
void toolSetLowVoltage(taihu::CanInterface& can) {
    const uint32_t can_id =
        static_cast<uint32_t>(inputInt("请输入电机 CAN ID（1~127，默认 1）：", 1, 1, 127));
    const int32_t voltage_v =
        inputInt("请输入新的低压阈值（V，应低于供电电压，如 28V 供电设 24）：", 24, 0, 60);

    char warning[256];
    std::snprintf(warning, sizeof warning,
                  "[警告] 即将把 ID=%u 的低压保护阈值改为 %dV 并写入 Flash。"
                  "阈值设得过高会导致上电即报欠压锁死！",
                  can_id, voltage_v);
    if (!confirmYes(warning)) return;

    if (taihu::setLowVoltageThreshold(can, can_id, voltage_v)) {
        std::printf("[提示] 请断电重新上电使设置生效\n");
    } else {
        std::printf("[错误] 设置低压阈值失败\n");
    }
}

void printMenu(const char* ifname) {
    std::printf("\n");
    std::printf("========================================\n");
    std::printf("  电机工具集  （当前总线：%s）\n", ifname);
    std::printf("========================================\n");
    std::printf("  1 —— 扫描总线上的 CAN ID\n");
    std::printf("  2 —— 通信诊断\n");
    std::printf("  3 —— 修改 CAN ID            [写Flash·需确认]\n");
    std::printf("  4 —— 恢复出厂设置            [写Flash·需确认]\n");
    std::printf("  5 —— 编码器标零              [写Flash·需确认]\n");
    std::printf("  6 —— 打开刹车并重新标零      [会让电机动作·需确认]\n");
    std::printf("  7 —— 设置低压阈值            [写Flash·需确认]\n");
    std::printf("----------------------------------------\n");
    std::printf("  0 —— 返回上一级\n");
}

}  // namespace

bool runBusToolsMenu(taihu::CanInterface& can, const char* ifname) {
    while (true) {
        if (terminateRequested()) return false;
        if (stdinClosed()) {
            std::printf("\n[信息] stdin 已关闭，退出总线工具\n");
            return true;
        }
        printMenu(ifname);
        const int choice = inputInt("请选择要运行的工具：", -1, 0, 7);
        if (terminateRequested()) return false;
        switch (choice) {
            case 1:
                // 扫描器内部逐 ID 检查终止标志，Ctrl+C 后最多再等一个 ID 的超时就返回 false
                if (!toolScan(can)) return false;
                break;
            case 2: toolDiag(can); break;
            case 3: toolChangeId(can); break;
            case 4: toolResetFactory(can); break;
            case 5: toolSetZero(can); break;
            case 6: toolOpenBreak(can); break;
            case 7: toolSetLowVoltage(can); break;
            case 0: return true;
            default:
                std::printf("[提示] 无效选择（1~7 选工具，0 返回上一级）\n");
                break;
        }
        if (terminateRequested()) return false;
    }
}

}  // namespace leg_tools