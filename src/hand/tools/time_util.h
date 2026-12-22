// =============================================================================
//  time_util.h  ——  单调时钟与 Ctrl+C 中断标志（各层共用的最小工具）
//
//  为什么单独放这里：
//    - 所有时间测量必须用单调时钟（CLOCK_MONOTONIC），不能用 gettimeofday，
//      否则系统对时会让运动预算、看门狗窗口全部错乱；
//    - Ctrl+C 标志必须是一个全局 sig_atomic_t，供每个阻塞循环检查，
//      这样任何一层都能在 50ms 内响应中断并发出 STOP。
// =============================================================================
#pragma once

#include <csignal>

namespace hands {

/// 自进程启动起单调递增的秒数（不受系统对时影响）。
double now_seconds();

/// Ctrl+C 置 1。用 sig_atomic_t 保证信号处理里写它是安全的。
extern volatile std::sig_atomic_t g_interrupt;

inline bool interrupted() { return g_interrupt != 0; }

/// 安装 SIGINT 处理器。故意不设 SA_RESTART：
/// 让阻塞中的 read() 返回 EINTR，各层循环才能立刻看到中断标志。
void install_interrupt_handler();

}  // namespace hands

namespace hands2can {
/// 兼容别名：传输层内部用 hands2can 命名空间，但时间来源必须是同一份。
using hands::interrupted;
using hands::now_seconds;
}  // namespace hands2can