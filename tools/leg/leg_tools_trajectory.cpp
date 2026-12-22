/**
 * @file leg_tools_trajectory.cpp
 * @brief leg_tools 的「轨迹测试」子菜单（原 taihu_single_motorctl_xCAN.cpp）。
 *
 * 两条轨迹：
 *   1 —— 位置控制（五次多项式，指定目标角度与完成时间）
 *   2 —— 正弦轨迹测试（幅度 / 频率 / 时长全部键盘输入）
 *
 * 正弦轨迹的三条安全约束：
 *   - 起点必须为电机绝对 0 位（±5° 内），否则在解抱闸之前就中止，避免使能瞬间阶跃；
 *   - 任一电机不满足 0 位要求即整批中止，且不会对任何电机解抱闸；
 *   - 运行中按 q 只中止当前轨迹并抱闸；按 Ctrl+C 则终止整个程序（先停机再退出）。
 *
 * CAN 接口由 leg_tools 主菜单选定并已打开，
 * 本文件不再选择总线，仅管理该总线上的电机列表。
 */

#include "leg_tools_common.h"
#include "leg_tools_menus.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include "taihu/motor_controller.h"
#include "config.h"

namespace leg_tools {
namespace {

// —— 位置环增益（需按实际负载调试） ——
constexpr int32_t kPositionKp = 4000;
constexpr int32_t kPositionKd = 60;

// —— 正弦轨迹的安全约束：起点必须在电机绝对 0 位 ±5° 以内 ——
constexpr double kZeroToleranceRad = 5.0 * taihu::kDegToRad;

constexpr double kPi = 3.14159265358979323846;

struct MotorCtx {
    uint32_t can_id = 1;
    double gear_ratio = 81.0;
    double pos_start = 0.0;
    std::unique_ptr<taihu::MotorController> joint;
};

/// 正弦 / 位置轨迹期间的「只中止本轨迹」标志。
/// 仅由 q 键置位；Ctrl+C 走 leg_tools 的全局终止标志（terminateRequested）。
volatile std::sig_atomic_t g_abort = 0;

/// 临时把 stdin 切到 raw 模式，使 q 键无需回车即可被读到；析构时恢复。
/// 非终端（管道 / 重定向）下 enter() 返回 false，此时只有 Ctrl+C 能中止。
class RawStdin {
public:
    ~RawStdin() { leave(); }

    /// 供全局信号处理器在终止程序前恢复终端 —— 只调用 async-signal-safe 的 tcsetattr。
    static void restoreInSignal() {
        RawStdin* self = active_instance_;
        if (self == nullptr || !self->active_) return;
        ::tcsetattr(STDIN_FILENO, TCSAFLUSH, &self->saved_);
    }

    bool enter() {
        if (active_) return true;
        if (::isatty(STDIN_FILENO) == 0) return false;
        if (::tcgetattr(STDIN_FILENO, &saved_) != 0) return false;
        struct termios raw = saved_;
        ::cfmakeraw(&raw);
        raw.c_cc[VMIN] = 0;
        raw.c_cc[VTIME] = 0;
        if (::tcsetattr(STDIN_FILENO, TCSAFLUSH, &raw) != 0) return false;
        active_ = true;
        active_instance_ = this;
        return true;
    }

    void leave() {
        if (!active_) return;
        ::tcsetattr(STDIN_FILENO, TCSAFLUSH, &saved_);
        active_ = false;
        if (active_instance_ == this) active_instance_ = nullptr;
    }

    /// 非阻塞探测 stdin：读到 q / Q 返回 true（只中止轨迹），
    /// 读到 0x03（raw 模式下 Ctrl+C 不会产生 SIGINT，只会送来一个字节）
    /// 则转成全局终止请求；其余按键一律吞掉。
    bool quitPressed() const {
        if (!active_) return false;
        bool quit = false;
        char buf[16];
        while (true) {
            struct pollfd pfd{};
            pfd.fd = STDIN_FILENO;
            pfd.events = POLLIN;
            const int r = ::poll(&pfd, 1, 0);
            if (r <= 0) break;
            const ssize_t n = ::read(STDIN_FILENO, buf, sizeof buf);
            if (n <= 0) break;
            for (ssize_t i = 0; i < n; ++i) {
                if (buf[i] == 'q' || buf[i] == 'Q') quit = true;
                if (buf[i] == 3) requestTerminate();
            }
        }
        return quit;
    }

private:
    static RawStdin* active_instance_;

    struct termios saved_ {};
    bool active_ = false;
};

RawStdin* RawStdin::active_instance_ = nullptr;

/// 逐台电机执行「准备」：清错 → 0x71=0 → 读起点（正弦时校验绝对 0 位）
/// → 0x1C=0 解抱闸 → 复核 0x71 → 位置增益。
///
/// 0 位校验刻意放在解抱闸之前：位置模式一使能就会把当前编码器值当作起点闭环，
/// 若起点远离 0 位，正弦轨迹第一个周期会产生大阶跃，因此必须先拒绝。
bool prepareMotor(taihu::CanInterface& can, MotorCtx& m, bool require_zero_check,
                  std::string* error) {
    m.joint = std::make_unique<taihu::MotorController>(can, m.can_id, m.can_id);
    m.joint->setGearRatio(m.gear_ratio);

    if (terminateRequested()) {
        *error = "收到 Ctrl+C，已取消";
        return false;
    }
    m.joint->clearError();
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (terminateRequested()) {
        *error = "收到 Ctrl+C，已取消";
        return false;
    }

    // 本子菜单发送 0x1E 字节轮廓位置指令，必须明确选择 0x71=0；
    // 若电机此前跑过 PT/MIT 而保持 0x71=1，位置指令会被忽略。
    if (!m.joint->setEightByteMode(0)) {
        *error = "写入 0x71=0（轮廓位置模式）失败";
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    if (terminateRequested()) {
        *error = "收到 Ctrl+C，已取消";
        return false;
    }

    // 读起点。读位置只发查询帧，不需要解抱闸，因此可以安全地放在使能之前。
    if (!m.joint->readPosition(m.pos_start)) {
        char buf[192];
        std::snprintf(buf, sizeof buf, "电机 %u 读取当前位置失败（ID 不匹配或未上电？）", m.can_id);
        *error = buf;
        return false;
    }

    if (require_zero_check && std::fabs(m.pos_start) > kZeroToleranceRad) {
        char buf[192];
        std::snprintf(buf, sizeof buf,
                      "ID为%u的电机不在0位（当前 %.3f rad，容差 ±5.0°）", m.can_id, m.pos_start);
        *error = buf;
        return false;
    }

    // 0x1C=0 使能驱动器并解除抱闸；位置指令本身不含使能动作。
    if (!m.joint->setTargetCurrent(0)) {
        *error = "发送 0x1C=0（解抱闸/使能）失败";
        return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    if (terminateRequested()) {
        *error = "收到 Ctrl+C，已取消";
        return false;
    }

    uint32_t mode_value = 0;
    if (!m.joint->readEightByteMode(mode_value) || mode_value != 0) {
        *error = "0x71 未确认保持为 0（轮廓位置模式）";
        return false;
    }

    m.joint->setPositionKp(kPositionKp);
    m.joint->setPositionKd(kPositionKd);
    return true;
}

/// 模式 1：所有电机用同一条五次多项式从各自起点平滑走到同一目标角。
/// 运行中按 Ctrl+C 会尽快停机并返回 false，由调用方终止整个程序。
bool runPositionMode(std::vector<MotorCtx>& motors, double target_rad, double duration_sec) {
    const auto start = std::chrono::steady_clock::now();

    while (true) {
        if (terminateRequested()) {
            for (auto& m : motors) m.joint->stop();
            std::printf("\n[信息] 收到 Ctrl+C，位置控制已停止，电机已抱闸\n");
            return false;
        }
        const double t = std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (t >= duration_sec) break;

        const double s = quintic(t / duration_sec);
        for (auto& m : motors) {
            const double target = m.pos_start + (target_rad - m.pos_start) * s;
            if (!m.joint->setTargetPosition(target)) {
                std::printf("[错误] 电机 %u 发送位置指令失败\n", m.can_id);
                for (auto& done : motors) done.joint->stop();
                return false;
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(taihu::kLoopPeriodMs));
    }

    for (auto& m : motors) m.joint->setTargetPosition(target_rad);
    std::this_thread::sleep_for(std::chrono::milliseconds(200));
    for (auto& m : motors) m.joint->stop();

    std::printf("[信息] 位置控制结束\n");
    return true;
}

/// 模式 2：以电机绝对 0 位为中心做正弦往复，参数由调用方传入。
/// 按 q 只中止本轨迹并抱闸；按 Ctrl+C 则停机后返回 false，由调用方终止整个程序。
bool runSinusoidal(std::vector<MotorCtx>& motors, double amplitude, double frequency,
                   double duration_sec) {
    g_abort = 0;
    RawStdin raw;
    const bool raw_ok = raw.enter();
    if (raw_ok) {
        std::printf("[提示] 正弦轨迹运行中，按 q 只中止本轨迹，按 Ctrl+C 终止程序\n");
        setTerminalRestoreHook(&RawStdin::restoreInSignal);
    } else {
        std::printf("[提示] 正弦轨迹运行中，按 Ctrl+C 终止程序\n");
    }

    bool aborted = false;
    bool ok = true;
    bool terminated = false;
    const auto start = std::chrono::steady_clock::now();

    while (true) {
        if (terminateRequested()) {
            terminated = true;
            break;
        }
        if (g_abort != 0) {
            aborted = true;
            break;
        }
        if (raw.quitPressed()) {
            aborted = true;
            break;
        }

        const double t =
            std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
        if (t >= duration_sec) break;

        const double target = amplitude * std::sin(2.0 * kPi * frequency * t);
        for (auto& m : motors) {
            if (!m.joint->setTargetPosition(target)) {
                std::printf("[错误] 电机 %u 发送位置指令失败\n", m.can_id);
                ok = false;
                break;
            }
        }
        if (!ok) break;

        std::this_thread::sleep_for(std::chrono::milliseconds(taihu::kLoopPeriodMs));
    }

    setTerminalRestoreHook(nullptr);
    raw.leave();
    for (auto& m : motors) m.joint->stop();
    g_abort = 0;

    if (terminated) {
        std::printf("\n[信息] 收到 Ctrl+C，正弦轨迹已停止，电机已抱闸\n");
        return false;
    }
    if (!ok) return false;
    std::printf(aborted ? "[信息] 正弦轨迹已被用户中止\n" : "[信息] 正弦轨迹测试结束\n");
    return true;
}

}  // namespace

int runTrajectoryMenu(taihu::CanInterface& can, const char* ifname) {
    std::printf("\n========================================\n");
    std::printf("  位置 / 正弦轨迹测试  （当前总线：%s）\n", ifname);
    std::printf("========================================\n");
    std::printf("[提示] 任何时候按 Ctrl+C 都会立即停止电机并退出程序\n");

    // 1. 该总线上要控制的电机列表
    const int motor_count = inputInt("请输入电机数量（1~127，默认 1）：", 1, 1, 127);
    if (terminateRequested()) return -1;
    std::vector<MotorCtx> motors;
    motors.reserve(static_cast<std::size_t>(motor_count));

    char prompt[128];
    for (int i = 0; i < motor_count; ++i) {
        MotorCtx m;
        std::snprintf(prompt, sizeof prompt, "  电机 %d：请输入 CAN ID（1~127，默认 1）：", i + 1);
        m.can_id = static_cast<uint32_t>(inputInt(prompt, 1, 1, 127));
        if (terminateRequested()) return -1;
        std::snprintf(prompt, sizeof prompt, "  电机 %d：请输入减速比（默认 81）：", i + 1);
        m.gear_ratio = inputDouble(prompt, 81.0);
        if (terminateRequested()) return -1;
        if (!(m.gear_ratio > 0.0)) {
            std::printf("[错误] 减速比必须为正数，已取消\n");
            return -1;
        }
        motors.push_back(std::move(m));
    }

    // 2. 选择模式
    std::printf("----------------------------------------\n");
    std::printf("  1 —— 位置控制（五次多项式轨迹）\n");
    std::printf("  2 —— 正弦轨迹测试\n");
    const int choice = inputInt("请输入 1 或 2 选择控制模式：", 0, 1, 2);
    if (terminateRequested()) return -1;
    if (choice != 1 && choice != 2) {
        std::printf("[信息] 已取消\n");
        return 0;
    }

    double target_rad = 0.0;
    double duration_sec = 0.0;
    double amplitude = 0.0;
    double frequency = 0.0;
    if (choice == 1) {
        const double angle_deg =
            inputDouble("请输入目标角度（度，逆时针为正，所有电机相同）：", 0.0);
        if (terminateRequested()) return -1;
        duration_sec = inputDouble("请输入完成时间（秒）：", 0.0);
        if (terminateRequested()) return -1;
        if (!(duration_sec > 0.0)) {
            std::printf("[错误] 完成时间必须为正数，已取消\n");
            return -1;
        }
        target_rad = angle_deg * taihu::kDegToRad;
        std::printf("[信息] 位置控制：所有电机同时运动到 %.3f rad，时长 %.2f 秒（五次多项式）\n",
                    target_rad, duration_sec);
    } else {
        std::printf("----------------------------------------\n");
        amplitude = inputDouble("请输入正弦幅度（rad，默认 1）：", 1.0);
        if (terminateRequested()) return -1;
        frequency = inputDouble("请输入正弦频率（Hz，默认 0.1）：", 0.1);
        if (terminateRequested()) return -1;
        duration_sec = inputDouble("请输入总时长（秒，默认 10）：", 10.0);
        if (terminateRequested()) return -1;
        if (!(frequency > 0.0) || !(duration_sec > 0.0)) {
            std::printf("[错误] 频率与总时长必须为正数，已取消\n");
            return -1;
        }
        std::printf("[信息] 正弦轨迹：幅度 %.3f rad，频率 %.3f Hz，时长 %.2f 秒\n", amplitude,
                    frequency, duration_sec);
        std::printf("[信息] 起点要求：所有电机必须在绝对 0 位 ±5.0° 以内，否则不会解抱闸\n");
    }

    // 3. 逐台准备（正弦轨迹要求起点在绝对 0 位，因此先做 0 位校验再解抱闸）
    const bool require_zero_check = (choice == 2);
    for (auto& m : motors) {
        std::string error;
        if (!prepareMotor(can, m, require_zero_check, &error)) {
            std::printf("[错误] 电机 %u 准备失败：%s\n", m.can_id, error.c_str());
            for (auto& done : motors)
                if (done.joint) done.joint->stop();
            return -1;
        }
        std::printf("[信息] 电机 %u 已就绪（0x71=0 已确认，已解抱闸），起始位置 %.3f rad\n", m.can_id,
                    m.pos_start);
    }

    // 4. 执行
    const bool ok = (choice == 1) ? runPositionMode(motors, target_rad, duration_sec)
                                  : runSinusoidal(motors, amplitude, frequency, duration_sec);
    if (ok) std::printf("[信息] 轨迹测试完成\n");
    return ok ? 0 : -1;
}

}  // namespace leg_tools