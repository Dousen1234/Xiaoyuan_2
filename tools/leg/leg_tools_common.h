#ifndef LEG_TOOLS_COMMON_H
#define LEG_TOOLS_COMMON_H

#include <string>

// =============================================================================
//  leg_tools 内部公共声明
//
//  leg_tools 是一级交互式腿部调试工具，三个源 demo 的功能在此合并：
//    motor 子菜单  ← taihu_motor_tools.cpp（总线工具）
//                  + taihu_keyboardctl.cpp（键盘速度控制）
//                  + taihu_single_motorctl_xCAN.cpp（位置/正弦轨迹）
//    joint 子菜单  ← p_joint_mit_control.cpp / y_joint_mit_control.cpp
//
//  本头只放各 .cpp 之间共享的辅助函数声明，不对外发布。
// =============================================================================

namespace leg_tools {

/// 读一行整数。输入非法或越界时打印提示并返回 def。
int inputInt(const char* prompt, int def, int lo, int hi);

/// 读一个 double。输入非法时打印提示并返回 def。
double inputDouble(const char* prompt, double def);

/// 丢弃 stdin 中残留的一整行（含换行符）。
void flushStdin();

/// 危险操作前的人工确认：必须输入 y 或 Y 后回车才返回 true。
/// 空回车、其它任意输入、stdin 已关闭一律视为取消。
bool confirmYes(const char* warning);

/// 读入一整行文本（去掉首尾空白）。
std::string inputLine(const char* prompt);

/// stdin 是否已经到达 EOF（含被重定向到 /dev/null）。
/// 菜单循环必须用它做退出判断，否则 EOF 后会变成刷屏死循环。
bool stdinClosed();

/// 选择 CAN 总线：输入 0~5 映射到 can0~can5，输入 x/q 返回空串（表示退出）。
std::string selectBus(const char* prompt);

/// 把纯数字 0~5 规范成 "canN"；非法输入原样返回。
std::string normalizeIfname(const char* raw);

/// 安装 Ctrl+C（SIGINT）与 SIGTERM 处理器。
///
/// 处理器内部只做两件事：置终止标志、调用已登记的终端恢复回调；
/// 不做任何 printf / exit，因此不会重入 stdio。
/// 刻意不设 SA_RESTART —— 阻塞中的 scanf / read 会以 EINTR 返回，
/// 各层循环才能立刻看到终止标志。
/// 程序启动时调用一次即可；在别的模块覆盖过信号处理后需要重新调用。
void installTerminateHandler();

/// 用户是否已按下 Ctrl+C（或收到 SIGTERM）。
/// 所有阻塞点与菜单循环都必须用它做退出判断。
bool terminateRequested();

/// 触发终止的信号编号（SIGINT / SIGTERM）；尚未收到时为 0。
int terminateSignal();

/// 以「等效于收到 Ctrl+C」的方式请求终止。
/// 供 raw 终端模式下读到 0x03 字节时使用 —— cfmakeraw 会关掉 ISIG，
/// 那种模式里按 Ctrl+C 不会产生 SIGINT，只会送进一个 0x03 字节。
void requestTerminate();

/// 登记「信号到达时恢复终端」的回调，传 nullptr 取消登记。
/// 回调运行在信号上下文里，只能调用 async-signal-safe 函数（典型实现就是 tcsetattr）。
/// 同一时刻只登记一个 —— leg_tools 里同一时刻也只有一处占用 raw 终端。
void setTerminalRestoreHook(void (*hook)());

/// 五次多项式插值：s(0)=0、s(1)=1，两端一阶与二阶导均为 0。
double quintic(double u);

/// 五次多项式插值的归一化速率（per unit，需再除以总时长）。
double quinticRate(double u);

}  // namespace leg_tools

#endif  // LEG_TOOLS_COMMON_H