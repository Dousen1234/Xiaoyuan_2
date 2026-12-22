// =============================================================================
//  test_common.h  ——  测试脚本统一入口头文件
//
//  每个 tests/*.cpp 只 include 这一个，就同时拿到：
//    - 编解码 / 协议常量（hands2can）
//    - 纯逻辑（posctrl）
//    - 控制器主类（hands::ClawController）
//    - 命令行公共助手（hands::cli）
// =============================================================================
#pragma once

#include "../Data_logger/claw_logger.h"
#include "../hands2can/claw_codec.h"
#include "../hands2can/claw_protocol.h"
#include "../hands_motorctl_module/claw_config.h"
#include "../hands_motorctl_module/claw_controller.h"
#include "../hands_motorctl_module/position_ctrl_logic.h"
#include "../tools/cli_common.h"
#include "../tools/time_util.h"
