#include "leg_tools_common.h"

#include <cerrno>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>

#include <signal.h>

namespace leg_tools {

/// Ctrl+C / SIGTERM 的终止标志。定义在匿名 namespace 之外，
/// 保证信号处理器与 terminateRequested() 看到的是同一个对象。
volatile std::sig_atomic_t g_terminate_requested = 0;
volatile std::sig_atomic_t g_terminate_signal = 0;

namespace {

/// stdin 是否已经读到 EOF。EOF 后所有输入函数返回默认值，
/// 菜单循环据此退出，避免无限刷屏。
bool stdin_closed_flag = false;

/// 信号到达时需要恢复的终端回调（只在信号上下文里读，故用 volatile 指针）。
void (*volatile g_terminal_hook)() = nullptr;

/// 信号处理器：只置标志 + 恢复终端，绝不 printf / exit。
void onTerminateSignal(int signo) {
    g_terminate_signal = signo;
    g_terminate_requested = 1;
    void (*hook)() = g_terminal_hook;
    if (hook != nullptr) hook();
}

/// readRawLine 中途看到终止标志时提前返回。
bool terminateSeen() { return g_terminate_requested != 0; }

/// 读入一行原始文本；stdin 关闭时返回 false。
/// 读到 Ctrl+C（信号或 raw 模式下的 0x03 字节）时立刻返回已读内容。
bool readRawLine(std::string* out) {
    out->clear();
    int c = 0;
    bool got = false;
    while (true) {
        if (terminateSeen()) return true;
        c = std::getchar();
        if (c == EOF) break;
        if (c == 3) {  // raw 模式下 ISIG 被关掉，Ctrl+C 变成一个普通字节
            requestTerminate();
            return true;
        }
        got = true;
        if (c == '\n') return true;
        out->push_back(static_cast<char>(c));
    }
    return got;
}

/// 去掉首尾空白（空格 / 制表 / 回车）。
std::string trim(const std::string& text) {
    const char* kWs = " \t\r\n";
    const std::size_t begin = text.find_first_not_of(kWs);
    if (begin == std::string::npos) return std::string();
    const std::size_t end = text.find_last_not_of(kWs);
    return text.substr(begin, end - begin + 1);
}

}  // namespace

void installTerminateHandler() {
    struct sigaction action;
    std::memset(&action, 0, sizeof(action));
    action.sa_handler = onTerminateSignal;
    sigemptyset(&action.sa_mask);
    action.sa_flags = 0;  // 不设 SA_RESTART：让阻塞中的 scanf / read 返回 EINTR
    sigaction(SIGINT, &action, nullptr);
    sigaction(SIGTERM, &action, nullptr);
}

bool terminateRequested() { return g_terminate_requested != 0; }

int terminateSignal() { return static_cast<int>(g_terminate_signal); }

void requestTerminate() {
    g_terminate_signal = SIGINT;
    g_terminate_requested = 1;
}

void setTerminalRestoreHook(void (*hook)()) { g_terminal_hook = hook; }

void flushStdin() {
    int c = 0;
    while ((c = std::getchar()) != '\n' && c != EOF) {
        if (g_terminate_requested != 0) return;
    }
}

std::string inputLine(const char* prompt) {
    if (stdin_closed_flag || g_terminate_requested != 0) return std::string();
    std::printf("%s", prompt);
    std::fflush(stdout);
    std::string line;
    if (!readRawLine(&line)) {
        if (g_terminate_requested != 0) return std::string();
        stdin_closed_flag = true;
        return std::string();
    }
    if (g_terminate_requested != 0) return std::string();
    return trim(line);
}

bool stdinClosed() { return stdin_closed_flag; }

int inputInt(const char* prompt, int def, int lo, int hi) {
    if (stdin_closed_flag || g_terminate_requested != 0) return def;
    std::printf("%s", prompt);
    std::fflush(stdout);
    int value = 0;
    if (std::scanf("%d", &value) != 1) {
        // 被 Ctrl+C 打断时 scanf 返回 -1 且 ferror 置位（实测 errno=EINTR），
        // 此时必须优先判终止标志，否则会误报「输入无效」甚至误判为 EOF。
        if (g_terminate_requested != 0) return def;
        if (std::feof(stdin)) {
            stdin_closed_flag = true;
            return def;
        }
        std::clearerr(stdin);
        flushStdin();
        std::printf("[提示] 输入无效，使用默认值 %d\n", def);
        return def;
    }
    flushStdin();
    if (g_terminate_requested != 0) return def;
    if (value < lo || value > hi) {
        std::printf("[提示] 输入 %d 超出范围 %d~%d，使用默认值 %d\n", value, lo, hi, def);
        return def;
    }
    return value;
}

double inputDouble(const char* prompt, double def) {
    if (stdin_closed_flag || g_terminate_requested != 0) return def;
    std::printf("%s", prompt);
    std::fflush(stdout);
    double value = 0.0;
    if (std::scanf("%lf", &value) != 1) {
        if (g_terminate_requested != 0) return def;
        if (std::feof(stdin)) {
            stdin_closed_flag = true;
            return def;
        }
        std::clearerr(stdin);
        flushStdin();
        std::printf("[提示] 输入无效，使用默认值 %.3f\n", def);
        return def;
    }
    flushStdin();
    if (g_terminate_requested != 0) return def;
    if (!std::isfinite(value)) {
        std::printf("[提示] 输入非有限数，使用默认值 %.3f\n", def);
        return def;
    }
    return value;
}

bool confirmYes(const char* warning) {
    std::printf("%s\n", warning);
    std::printf("如确认执行，请输入 y 后回车（其它任意输入即取消）：");
    std::fflush(stdout);

    const std::string line = inputLine("");
    if (stdin_closed_flag) {
        std::printf("\n[信息] 已取消（输入已结束）\n");
        return false;
    }
    if (g_terminate_requested != 0) {
        std::printf("\n[信息] 已取消（收到 Ctrl+C）\n");
        return false;
    }
    if (line == "y" || line == "Y") return true;
    if (line.empty()) {
        std::printf("[信息] 未输入任何内容，已取消\n");
    } else {
        std::printf("[信息] 输入 \"%s\" 不等于 y，已取消\n", line.c_str());
    }
    return false;
}

std::string normalizeIfname(const char* raw) {
    if (raw == nullptr) return std::string();
    char* end = nullptr;
    errno = 0;
    const long value = std::strtol(raw, &end, 10);
    if (end == raw || *end != '\0') return std::string(raw);
    if (errno != 0 || value < 0 || value > 5) return std::string(raw);
    char buffer[16] = {0};
    std::snprintf(buffer, sizeof(buffer), "can%ld", value);
    return std::string(buffer);
}

std::string selectBus(const char* prompt) {
    while (true) {
        if (stdin_closed_flag || g_terminate_requested != 0) return std::string();
        std::printf("%s\n", prompt);
        std::printf("  0 —— can0\n");
        std::printf("  1 —— can1\n");
        std::printf("  2 —— can2\n");
        std::printf("  3 —— can3\n");
        std::printf("  4 —— can4\n");
        std::printf("  5 —— can5\n");
        std::printf("  x —— 退出程序\n");
        std::printf("请选择 CAN 总线：");
        std::fflush(stdout);

        char buffer[16] = {0};
        if (std::scanf("%15s", buffer) != 1) {
            if (g_terminate_requested != 0) return std::string();
            if (std::feof(stdin)) {
                stdin_closed_flag = true;
                return std::string();
            }
            std::clearerr(stdin);
            flushStdin();
            std::printf("[提示] 无效输入，请输入 0~5 或 x\n");
            continue;
        }
        flushStdin();
        if (g_terminate_requested != 0) return std::string();
        if (buffer[0] == 'x' || buffer[0] == 'X' || buffer[0] == 'q' || buffer[0] == 'Q') {
            return std::string();
        }
        char* end = nullptr;
        const long value = std::strtol(buffer, &end, 10);
        if (end == buffer || *end != '\0' || value < 0 || value > 5) {
            std::printf("[提示] 无效输入，请输入 0~5 或 x\n");
            continue;
        }
        char ifname[16] = {0};
        std::snprintf(ifname, sizeof(ifname), "can%ld", value);
        return std::string(ifname);
    }
}

double quintic(double u) {
    if (!(u > 0.0)) return 0.0;
    if (u >= 1.0) return 1.0;
    return u * u * u * (6.0 * u * u - 15.0 * u + 10.0);
}

double quinticRate(double u) {
    if (!(u > 0.0) || u >= 1.0) return 0.0;
    const double one_minus = 1.0 - u;
    return 30.0 * u * u * one_minus * one_minus;
}

}  // namespace leg_tools