#ifndef LEG_TOOLS_MENUS_H
#define LEG_TOOLS_MENUS_H

#include "taihu/can_interface.h"

// =============================================================================
//  leg_tools 各子菜单入口
//
//  main 只负责一级菜单分发；每个子菜单在独立 .cpp 中实现，
//  CAN 接口一律由调用方打开/关闭，子菜单只借用引用。
//
//  Ctrl+C 语义全工具统一：任何时候按下都终止整个程序（先停机抱闸再退出），
//  由 leg_tools_common.h 的 installTerminateHandler() / terminateRequested() 驱动；
//  子菜单无需自己装信号处理器，只需在阻塞点检查 terminateRequested() 并尽快返回。
// =============================================================================

namespace leg_tools {

/// 子菜单 1-a：7 个总线工具（原 taihu_motor_tools.cpp）。
/// @return true 表示返回上一级菜单；false 表示用户要求退出整个程序。
bool runBusToolsMenu(taihu::CanInterface& can, const char* ifname);

/// 子菜单 1-b：键盘速度控制。
/// @return 0 正常退出（q 键）；-1 键盘初始化失败或被 Ctrl+C 终止。
int runKeyboardControl(taihu::CanInterface& can);

/// 子菜单 1-c：位置（五次多项式）与正弦轨迹。
/// @return 0 全部成功或用户取消；-1 有失败项或被 Ctrl+C 终止。
int runTrajectoryMenu(taihu::CanInterface& can, const char* ifname);

/// 子菜单 2：单关节 MIT 轨迹调试。
/// @return 0 成功；非 0 失败（含被 Ctrl+C 终止）。
int runJointMenu();

}  // namespace leg_tools

#endif  // LEG_TOOLS_MENUS_H