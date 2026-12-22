/**
 * @file leg_tools.cpp
 * @brief 腿部关节调试总入口 —— 单电机调试、单关节调试与总线工具的交互式工具集。
 *
 * 菜单结构：
 *   一级菜单 1 motor（单电机调试）
 *     ├─ 1 总线工具（扫描/诊断/改ID/标零/低压阈值）
 *     ├─ 2 键盘速度控制
 *     └─ 3 位置/正弦轨迹
 *   一级菜单 2 joint（单关节调试）
 *
 * 安全约定：
 *   - 只有「总线工具」「键盘控制」「轨迹测试」这三个真正需要发帧的子菜单
 *     才会打开 CAN；「单关节调试」由 MotorController 自持 CAN 并在
 *     runMitTrajectory 内部打开，进入子菜单前先做纯内存参数校验。
 *   - 用户取消任何一步都不会打开 CAN。
 *   - 任何时候按下 Ctrl+C 都会终止整个程序：信号处理器只置标志，
 *     各层阻塞点看到标志后立刻停止电机、关闭 CAN 再退出。
 */

#include "leg_tools_common.h"
#include "leg_tools_menus.h"

#include <cstdio>
#include <string>

#include "taihu/socket_can.h"

namespace leg_tools {

void printMainMenu(const char* ifname) {
    std::printf("\n");
    std::printf("========================================\n");
    std::printf("  腿部关节调试工具集  leg_tools\n");
    if (ifname != nullptr && ifname[0] != '\0') {
        std::printf("  当前 CAN 总线：%s\n", ifname);
    } else {
        std::printf("  当前 CAN 总线：<未选择>\n");
    }
    std::printf("========================================\n");
    std::printf("  1 —— motor  单电机调试\n");
    std::printf("  2 —— joint  单关节调试（MIT 五次多项式轨迹）\n");
    std::printf("----------------------------------------\n");
    std::printf("  9 —— 更换 CAN 总线\n");
    std::printf("  0 —— 退出\n");
}

void printMotorMenu(const char* ifname) {
    std::printf("\n");
    std::printf("========================================\n");
    std::printf("  单电机调试  （当前总线：%s）\n", ifname);
    std::printf("========================================\n");
    std::printf("  1 —— 总线工具（扫描/诊断/改ID/标零/低压阈值）\n");
    std::printf("  2 —— 键盘速度控制（↑↓ 按住转动，松手即停）\n");
    std::printf("  3 —— 位置 / 正弦轨迹测试\n");
    std::printf("----------------------------------------\n");
    std::printf("  0 —— 返回上一级\n");
}

/// motor 子菜单。返回 false 表示用户选择退出整个程序。
bool runMotorMenu(taihu::SocketCanInterface& can, std::string& ifname) {
    while (true) {
        if (terminateRequested()) return false;
        if (stdinClosed()) {
            std::printf("\n[信息] stdin 已关闭，退出单电机调试\n");
            return true;
        }
        printMotorMenu(ifname.c_str());
        const int choice = inputInt("请选择功能：", -1, 0, 3);
        if (terminateRequested()) return false;
        switch (choice) {
            case 1:
                if (!runBusToolsMenu(can, ifname.c_str())) return false;
                break;
            case 2:
                runKeyboardControl(can);
                break;
            case 3:
                runTrajectoryMenu(can, ifname.c_str());
                break;
            case 0:
                return true;
            default:
                std::printf("[提示] 无效选择（1~3 选功能，0 返回上一级）\n");
                break;
        }
    }
}

}  // namespace leg_tools

int main() {
    leg_tools::installTerminateHandler();

    std::printf("========================================\n");
    std::printf("  腿部关节调试工具集  leg_tools\n");
    std::printf("========================================\n");

    taihu::SocketCanInterface can;
    std::string ifname;
    bool can_opened = false;

    while (true) {
        if (leg_tools::terminateRequested()) break;
        if (leg_tools::stdinClosed()) {
            std::printf("\n[信息] stdin 已关闭，退出 leg_tools\n");
            break;
        }
        leg_tools::printMainMenu(can_opened ? ifname.c_str() : "");

        const int choice = leg_tools::inputInt("请选择：", -1, 0, 9);
        if (leg_tools::terminateRequested()) break;
        if (choice == 0) {
            std::printf("[信息] 已退出 leg_tools\n");
            break;
        }
        if (choice == 9) {
            if (can_opened) {
                can.close();
                can_opened = false;
                std::printf("[信息] 已关闭 %s，请重新选择总线\n", ifname.c_str());
            }
            continue;
        }
        if (choice != 1 && choice != 2) {
            std::printf("[提示] 无效选择（1 motor，2 joint，9 换总线，0 退出）\n");
            continue;
        }

        // —— joint 子菜单：不需要预先打开 CAN，MotorController 自持 ——
        if (choice == 2) {
            leg_tools::runJointMenu();
            continue;
        }

        // —— motor 子菜单：需要一条已打开的 CAN 总线 ——
        if (!can_opened) {
            ifname = leg_tools::selectBus("请选择 CAN 总线");
            if (ifname.empty()) {
                std::printf("[信息] 已退出 leg_tools\n");
                break;
            }
            if (!can.open(ifname.c_str(), 0)) {
                std::printf("[错误] 打开 %s 失败\n", ifname.c_str());
                std::printf("        请确认接口已 up：sudo ./build/bin/kcanctl up %s 1000000\n",
                            ifname.c_str());
                can_opened = false;
                continue;
            }
            can_opened = true;
            std::printf("[信息] 已打开 %s\n", ifname.c_str());
        }

        if (!leg_tools::runMotorMenu(can, ifname)) break;
    }

    if (can_opened) can.close();
    if (leg_tools::terminateRequested()) {
        std::printf("\n[信息] 收到 Ctrl+C，leg_tools 已退出\n");
    }
    return 0;
}