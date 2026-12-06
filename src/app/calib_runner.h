// =============================================================================
//  calib_runner.h —— 辨识/标定数据采集模式（--calib，阶段 0）
//
//  绕过 GaitSolver/DynSolver：按 JSON 工况脚本逐项生成单关节参考或手爪指令，
//  经 MitCtl 安全门（限位/速度/电流/力矩/温度门全部保留）发 PT 力矩帧，
//  200Hz 落标定 CSV。用于：手爪动作时间标定、摩擦扫描、静态重力辨识、
//  动态激励轨迹（阶段 1b/2/3c/4）。
//
//  安全设计：
//    - 关节速度上限默认 30°/s（脚本可显式放开，供阶段 4 激励轨迹）；
//    - 目标角必须在限位内缩 5°；参考每拍增量限幅；
//    - 单项看门狗：实际时间超 duration+2s 强制终止；
//    - 项间强制静止间隔（默认 0.5s）；
//    - 任何 MitCtl fault 立即终止全部脚本。
// =============================================================================
#pragma once

#include <atomic>
#include <string>

#include "ws/config.h"

namespace ws {

/// 运行标定脚本。返回 0=全部完成；非 0=失败/故障/被中断。
/// stop 由信号处理置位（与行走模式共用）。
int runCalibration(const AppConfig& cfg, const std::string& script_path,
                   const std::string& log_path, bool fast,
                   const std::atomic<bool>& stop);

} // namespace ws