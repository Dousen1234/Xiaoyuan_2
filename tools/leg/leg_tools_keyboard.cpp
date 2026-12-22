/**
 * @file leg_tools_keyboard.cpp
 * @brief leg_tools 的「键盘速度控制」子功能。
 *
 * CAN 接口由 leg_tools 主菜单选定并已打开，
 * 本文件通过参数接收，不再自行选择总线、也不再负责关闭接口。
 *
 * 键位：
 *   ↑ 按住 逆时针转 / ↓ 按住 顺时针转，松手即停
 *   Ctrl+1~4 或 1~4   切换当前控制电机
 *   Ctrl+V           重设转速（rpm，输出端）
 *   Ctrl+P           打印当前电机 电压/电流/位置
 *   h                帮助
 *   q                退出键盘控制，回到上一级菜单
 *   Ctrl+C           终止整个程序（先停机抱闸再退出）
 *
 * 键盘后端：evdev（/dev/input，可精确检测松手）优先，失败回退终端 raw 模式。
 * 两种后端都会把终端切到 raw 模式（ISIG 关闭），因此 Ctrl+C 不会产生 SIGINT，
 * 只会送来一个 0x03 字节（evdev 下是 KEY_C + ctrl 组合），需要自己转成终止请求。
 */

#include "leg_tools_common.h"
#include "leg_tools_menus.h"

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <dirent.h>
#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/select.h>
#include <termios.h>
#include <unistd.h>
#include <linux/input.h>

#include "taihu/motor_controller.h"
#include "taihu/can_interface.h"

namespace leg_tools {
namespace {

// ── 键盘控制常量 ───────────────────────────────────────────────────────────
constexpr double kPi = 3.14159265358979323846;
constexpr uint32_t kMotorIds[] = {1u, 2u, 3u, 4u};
constexpr double kMotorGearRatios[] = {101.0, 81.0, 81.0, 101.0};
constexpr double kDefaultRpm = 10.0;
constexpr double kMinRpm = 0.1;
constexpr double kMaxRpm = 200.0;

/// 是否在启动时下发速度环增益（部分固件的默认参数不可用）。
constexpr bool kApplyVelocityGains = false;
constexpr int32_t kVelocityKp = 1000;
constexpr int32_t kVelocityKi = 10;
constexpr int32_t kVelocityKd = 0;

/// 松手后是否额外发送 0x02 抱闸。关闭时仅靠速度 0 停机，响应更快。
constexpr bool kBrakeOnRelease = false;

constexpr int kVelSendPeriodMs = 10;
constexpr int kIdleTimeoutMs = 200;
constexpr int kHoldFirstTimeoutMs = 700;
constexpr int kHoldRepeatTimeoutMs = 150;
constexpr int kEscSeqTimeoutMs = 50;

double rpmToRadPerS(double rpm) { return rpm * 2.0 * kPi / 60.0; }

/// 弧度折算到 (-180, 180] 区间内的角度值。
double radToDeg180(double rad) {
    double deg = rad * 180.0 / kPi;
    deg = std::fmod(deg, 360.0);
    if (deg <= -180.0) deg += 360.0;
    if (deg > 180.0) deg -= 360.0;
    return deg;
}

// ── 共享状态 ───────────────────────────────────────────────────────────────
std::atomic<double> g_rpm{kDefaultRpm};
std::atomic<int> g_direction{0};
std::atomic<int> g_motor_index{0};
std::atomic<bool> g_print_request{false};
std::atomic<bool> g_running{true};
std::mutex g_out_mutex;

/// 终端 raw 模式下的恢复：Ctrl+C 走全局终止路径时由信号处理器调用。
void restoreTerminalInSignal();

// ── 键盘抽象 ───────────────────────────────────────────────────────────────
enum class Key { None, Up, Down, Motor1, Motor2, Motor3, Motor4, SetSpeed, PrintInfo, Help, Quit };

struct KeyEvent {
    Key key = Key::None;
    bool pressed = true;
};

class KeyboardSource {
public:
    virtual ~KeyboardSource() = default;
    virtual bool hasReleaseEvents() const = 0;
    virtual bool poll(KeyEvent& ev, int timeout_ms) = 0;
    virtual void suspend() = 0;
    virtual void resume() = 0;
};

/// 终端 raw 模式 RAII：进入时关闭行缓冲与回显，离开时恢复。
class RawTerminal {
public:
    ~RawTerminal() { leave(); }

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
        holder_ = this;
        return true;
    }

    void leave() {
        if (!active_) return;
        ::tcsetattr(STDIN_FILENO, TCSAFLUSH, &saved_);
        active_ = false;
        if (holder_ == this) holder_ = nullptr;
    }

    /// 信号上下文里的终端恢复：只调 tcsetattr，async-signal-safe。
    static void restoreInSignal() {
        if (holder_ != nullptr) holder_->leave();
    }

private:
    struct termios saved_ {};
    bool active_ = false;

    /// 当前把终端切到 raw 的实例（Evdev/Termios 两种后端共用）。
    static RawTerminal* holder_;
};

RawTerminal* RawTerminal::holder_ = nullptr;

class EvdevKeyboard : public KeyboardSource {
public:
    static std::unique_ptr<EvdevKeyboard> create(std::vector<std::string>& out_devices) {
        std::unique_ptr<EvdevKeyboard> kb(new EvdevKeyboard());
        if (!kb->openKeyboards(out_devices)) return nullptr;
        kb->term_.enter();
        return kb;
    }

    ~EvdevKeyboard() override {
        term_.leave();
        for (const Device& d : devices_)
            if (d.fd >= 0) ::close(d.fd);
    }

    bool hasReleaseEvents() const override { return true; }

    bool poll(KeyEvent& ev, int timeout_ms) override {
        if (paused_ || devices_.empty()) return false;

        std::vector<struct pollfd> pfds(devices_.size());
        for (std::size_t i = 0; i < devices_.size(); ++i) {
            pfds[i].fd = devices_[i].fd;
            pfds[i].events = POLLIN;
            pfds[i].revents = 0;
        }

        if (::poll(pfds.data(), pfds.size(), timeout_ms) <= 0) return false;

        for (std::size_t i = 0; i < devices_.size(); ++i) {
            if ((pfds[i].revents & POLLIN) == 0) continue;
            struct input_event ie;
            while (true) {
                const ssize_t n = ::read(devices_[i].fd, &ie, sizeof ie);
                if (n != static_cast<ssize_t>(sizeof ie)) break;
                if (ie.type != EV_KEY) continue;
                if (mapKey(devices_[i], ie.code, ie.value, ev)) return true;
            }
        }
        return false;
    }

    void suspend() override {
        paused_ = true;
        term_.leave();
    }

    void resume() override {
        drainEvents();
        term_.enter();
        paused_ = false;
    }

private:
    EvdevKeyboard() = default;

    struct Device {
        int fd = -1;
        bool ctrl = false;
        std::string name;
    };

    std::vector<Device> devices_;
    bool paused_ = false;
    RawTerminal term_;

    static bool testBit(unsigned long bit, const unsigned long* array) {
        return ((array[bit / (8 * sizeof(unsigned long))] >> (bit % (8 * sizeof(unsigned long)))) &
                1UL) != 0;
    }

    bool openKeyboards(std::vector<std::string>& out_devices) {
        constexpr std::size_t kBitLongs = (KEY_MAX / (8 * sizeof(unsigned long))) + 2;

        DIR* dir = ::opendir("/dev/input");
        if (dir == nullptr) return false;

        struct dirent* ent = nullptr;
        while ((ent = ::readdir(dir)) != nullptr) {
            if (std::strncmp(ent->d_name, "event", 5) != 0) continue;

            const std::string path = std::string("/dev/input/") + ent->d_name;
            const int fd = ::open(path.c_str(), O_RDONLY | O_NONBLOCK);
            if (fd < 0) continue;

            unsigned long bits[kBitLongs];
            std::memset(bits, 0, sizeof bits);
            if (::ioctl(fd, EVIOCGBIT(EV_KEY, sizeof bits), bits) < 0) {
                ::close(fd);
                continue;
            }
            if (!testBit(KEY_UP, bits) || !testBit(KEY_DOWN, bits) ||
                !testBit(KEY_LEFTCTRL, bits)) {
                ::close(fd);
                continue;
            }

            char devname[256] = {0};
            if (::ioctl(fd, EVIOCGNAME(sizeof devname), devname) < 0) devname[0] = '\0';

            Device d;
            d.fd = fd;
            d.name = devname[0] != '\0' ? devname : path;
            devices_.push_back(d);
            out_devices.push_back(d.name);
        }
        ::closedir(dir);
        return !devices_.empty();
    }

    void drainEvents() {
        struct input_event ie;
        for (const Device& d : devices_) {
            if (d.fd < 0) continue;
            while (::read(d.fd, &ie, sizeof ie) == static_cast<ssize_t>(sizeof ie)) {
            }
        }
    }

    bool mapKey(Device& dev, uint16_t code, int32_t value, KeyEvent& ev) {
        if (code == KEY_LEFTCTRL || code == KEY_RIGHTCTRL) {
            dev.ctrl = (value != 0);
            return false;
        }

        const bool is_repeat = (value == 2);
        const bool pressed = (value != 0);

        Key k = Key::None;
        switch (code) {
            case KEY_UP: k = Key::Up; break;
            case KEY_DOWN: k = Key::Down; break;
            case KEY_1: case KEY_KP1: k = Key::Motor1; break;
            case KEY_2: case KEY_KP2: k = Key::Motor2; break;
            case KEY_3: case KEY_KP3: k = Key::Motor3; break;
            case KEY_4: case KEY_KP4: k = Key::Motor4; break;
            case KEY_V: if (dev.ctrl) k = Key::SetSpeed; break;
            case KEY_P: if (dev.ctrl) k = Key::PrintInfo; break;
            case KEY_C:
                // evdev 抢走按键，Ctrl+C 不会产生 SIGINT：转成全局终止请求。
                if (dev.ctrl) requestTerminate();
                return false;
            case KEY_Q: k = Key::Quit; break;
            case KEY_H: k = Key::Help; break;
            default: return false;
        }
        if (k == Key::None) return false;
        if (is_repeat && k != Key::Up && k != Key::Down) return false;

        ev.key = k;
        ev.pressed = pressed;
        return true;
    }
};

class TermiosKeyboard : public KeyboardSource {
public:
    static std::unique_ptr<TermiosKeyboard> create() {
        std::unique_ptr<TermiosKeyboard> kb(new TermiosKeyboard());
        if (!kb->term_.enter()) return nullptr;
        return kb;
    }

    ~TermiosKeyboard() override { term_.leave(); }

    bool hasReleaseEvents() const override { return false; }

    bool poll(KeyEvent& ev, int timeout_ms) override {
        uint8_t b = 0;
        if (!readByte(b, timeout_ms)) return false;
        ev.pressed = true;

        if (b == 0x1B) {
            uint8_t b2 = 0;
            if (!readByte(b2, kEscSeqTimeoutMs)) {
                ev.key = Key::Motor3;   // 部分终端把 Ctrl+3 编码为单个 ESC
                return true;
            }
            if (b2 != '[') return false;
            uint8_t b3 = 0;
            if (!readByte(b3, kEscSeqTimeoutMs)) return false;
            switch (b3) {
                case 'A': ev.key = Key::Up; return true;
                case 'B': ev.key = Key::Down; return true;
                default: return false;
            }
        }

        switch (b) {
            case 0x00: ev.key = Key::Motor2; return true;
            case 0x1C: ev.key = Key::Motor4; return true;
            case 0x16: ev.key = Key::SetSpeed; return true;
            case 0x10: ev.key = Key::PrintInfo; return true;
            case 0x03:
                // raw 模式 ISIG 关闭，Ctrl+C 只是一个字节：转成全局终止请求后不再上报按键。
                requestTerminate();
                return false;
            case '1': ev.key = Key::Motor1; return true;
            case '2': ev.key = Key::Motor2; return true;
            case '3': ev.key = Key::Motor3; return true;
            case '4': ev.key = Key::Motor4; return true;
            case 'q': case 'Q': ev.key = Key::Quit; return true;
            case 'h': case 'H': case '?': ev.key = Key::Help; return true;
            default: return false;
        }
    }

    void suspend() override { term_.leave(); }
    void resume() override {
        ::tcflush(STDIN_FILENO, TCIFLUSH);
        term_.enter();
    }

    /// 供信号处理恢复终端（tcsetattr 是 async-signal-safe）。
    void restoreTerminal() { term_.leave(); }

private:
    TermiosKeyboard() = default;
    RawTerminal term_;

    bool readByte(uint8_t& out, int timeout_ms) {
        fd_set fds;
        FD_ZERO(&fds);
        FD_SET(STDIN_FILENO, &fds);

        struct timeval tv;
        tv.tv_sec = timeout_ms / 1000;
        tv.tv_usec = (timeout_ms % 1000) * 1000;

        if (::select(STDIN_FILENO + 1, &fds, nullptr, nullptr, &tv) <= 0) return false;
        return ::read(STDIN_FILENO, &out, 1) == 1;
    }
};

/// 信号上下文里的终端恢复：只调 tcsetattr，安全。
void restoreTerminalInSignal() {
    RawTerminal::restoreInSignal();
}

// ── 屏幕输出 ───────────────────────────────────────────────────────────────
void drawStatusLine() {
    const int idx = g_motor_index.load();
    const int dir = g_direction.load();
    const char* dir_str = (dir > 0) ? "↑ 逆时针转动中"
                                    : (dir < 0) ? "↓ 顺时针转动中" : "停止（按住 ↑/↓ 转动）";

    std::lock_guard<std::mutex> lk(g_out_mutex);
    std::printf("\r\x1b[K[当前电机 ID=%u | 减速比 %.0f | 转速 %.1f rpm] %s",
                kMotorIds[idx], kMotorGearRatios[idx], g_rpm.load(), dir_str);
    std::fflush(stdout);
}

void printHelp() {
    std::lock_guard<std::mutex> lk(g_out_mutex);
    std::printf("\r\x1b[K\n");
    std::printf("----------------------------------------\n");
    std::printf("  快捷键一览\n");
    std::printf("----------------------------------------\n");
    std::printf("  Ctrl+V          重新设定转速（rpm，输出端）\n");
    std::printf("  Ctrl+1 / 1      切换控制电机 ID=1\n");
    std::printf("  Ctrl+2 / 2      切换控制电机 ID=2\n");
    std::printf("  Ctrl+3 / 3      切换控制电机 ID=3\n");
    std::printf("  Ctrl+4 / 4      切换控制电机 ID=4\n");
    std::printf("  ↑（按住）       当前电机逆时针转动，松手即停\n");
    std::printf("  ↓（按住）       当前电机顺时针转动，松手即停\n");
    std::printf("  Ctrl+P          打印当前电机 电压/电流/位置\n");
    std::printf("  h               显示本帮助\n");
    std::printf("  q               退出键盘控制（停止全部电机并抱闸）\n");
    std::printf("  Ctrl+C          终止整个程序（停止全部电机并抱闸）\n");
    std::printf("----------------------------------------\n");
    std::fflush(stdout);
}

void printMotorInfo(std::vector<std::unique_ptr<taihu::MotorController>>& motors, int idx) {
    int32_t voltage_v = 0;
    int32_t current_ma = 0;
    double pos_rad = 0.0;
    uint32_t err_bits = 0;

    const bool ok_v = motors[idx]->readBusVoltage(voltage_v);
    const bool ok_c = motors[idx]->readCurrent(current_ma);
    const bool ok_p = motors[idx]->readPosition(pos_rad);
    const bool ok_e = motors[idx]->readErrorState(err_bits);

    {
        std::lock_guard<std::mutex> lk(g_out_mutex);
        std::printf("\r\x1b[K\n");
        std::printf("--------- 电机 ID=%u 当前信息 ---------\n", kMotorIds[idx]);
        if (ok_v) std::printf("  电压：%d V\n", voltage_v);
        else std::printf("  电压：读取失败\n");
        if (ok_c) std::printf("  电流：%.3f A\n", current_ma / 1000.0);
        else std::printf("  电流：读取失败\n");
        if (ok_p) std::printf("  位置（相对零位）：%.2f °\n", radToDeg180(pos_rad));
        else std::printf("  位置（相对零位）：读取失败\n");
        if (ok_e) std::printf("  错误状态：0x%X%s\n", err_bits, err_bits == 0 ? "（无错误）" : "");
        std::printf("---------------------------------------\n");
        std::fflush(stdout);
    }
    drawStatusLine();
}

// ── 控制线程 ───────────────────────────────────────────────────────────────
void controlThread(std::vector<std::unique_ptr<taihu::MotorController>>& motors) {
    int last_idx = -1;
    int last_dir = 0;

    while (g_running.load()) {
        if (terminateRequested()) break;
        const int idx = g_motor_index.load();
        const int dir = g_direction.load();
        const double rpm = g_rpm.load();

        const bool need_stop_last =
            (last_idx >= 0) && ((last_idx != idx) || (last_dir != 0 && dir == 0));
        if (need_stop_last) {
            motors[last_idx]->setTargetVelocity(0.0);
            if (kBrakeOnRelease) motors[last_idx]->stop();
        }

        if (dir != 0) {
            motors[idx]->setTargetVelocity(dir * rpmToRadPerS(rpm));
        }

        last_idx = idx;
        last_dir = dir;

        if (g_print_request.exchange(false)) printMotorInfo(motors, idx);

        std::this_thread::sleep_for(std::chrono::milliseconds(kVelSendPeriodMs));
    }

    for (auto& m : motors) {
        m->setTargetVelocity(0.0);
        m->stop();
    }
}

// ── 交互动作 ───────────────────────────────────────────────────────────────
void switchMotor(int new_idx) {
    if (new_idx == g_motor_index.load()) return;
    g_direction.store(0);
    g_motor_index.store(new_idx);
    {
        std::lock_guard<std::mutex> lk(g_out_mutex);
        std::printf("\r\x1b[K[信息] 已切换控制电机 -> ID=%u（减速比 %.0f）\n", kMotorIds[new_idx],
                    kMotorGearRatios[new_idx]);
        std::fflush(stdout);
    }
    drawStatusLine();
}

void doSetSpeed(KeyboardSource& kb) {
    g_direction.store(0);
    std::this_thread::sleep_for(std::chrono::milliseconds(kVelSendPeriodMs * 3));

    kb.suspend();

    {
        std::lock_guard<std::mutex> lk(g_out_mutex);
        std::printf("\r\x1b[K[重新定义速度] 请输入转速（rpm，输出端，范围 %.1f~%.1f，当前 %.1f）：",
                    kMinRpm, kMaxRpm, g_rpm.load());
        std::fflush(stdout);
    }

    double v = 0.0;
    const int scanned = std::scanf("%lf", &v);
    if (terminateRequested()) {
        std::clearerr(stdin);
        kb.resume();
        return;
    }
    int c = 0;
    while ((c = std::getchar()) != '\n' && c != EOF) {
    }
    std::clearerr(stdin);

    {
        std::lock_guard<std::mutex> lk(g_out_mutex);
        if (scanned == 1 && v >= kMinRpm && v <= kMaxRpm) {
            g_rpm.store(v);
            std::printf("[信息] 转速已更新为 %.1f rpm\n", v);
        } else {
            std::printf("[提示] 输入无效或超出范围（%.1f~%.1f），保持 %.1f rpm\n", kMinRpm, kMaxRpm,
                        g_rpm.load());
        }
        std::fflush(stdout);
    }

    kb.resume();
    if (terminateRequested()) return;
    drawStatusLine();
}

bool handleAction(Key key, KeyboardSource& kb) {
    switch (key) {
        case Key::Motor1: switchMotor(0); return true;
        case Key::Motor2: switchMotor(1); return true;
        case Key::Motor3: switchMotor(2); return true;
        case Key::Motor4: switchMotor(3); return true;
        case Key::SetSpeed: doSetSpeed(kb); return true;
        case Key::PrintInfo: g_print_request.store(true); return true;
        case Key::Help:
            printHelp();
            drawStatusLine();
            return true;
        case Key::Quit: return false;
        default: return true;
    }
}

void runLoopWithRelease(KeyboardSource& kb) {
    while (g_running.load()) {
        if (terminateRequested()) break;
        KeyEvent ev;
        if (!kb.poll(ev, kIdleTimeoutMs)) {
            drawStatusLine();
            continue;
        }

        switch (ev.key) {
            case Key::Up:
                if (ev.pressed) g_direction.store(+1);
                else if (g_direction.load() == +1) g_direction.store(0);
                break;
            case Key::Down:
                if (ev.pressed) g_direction.store(-1);
                else if (g_direction.load() == -1) g_direction.store(0);
                break;
            default:
                if (ev.pressed && !handleAction(ev.key, kb)) {
                    g_running.store(false);
                    return;
                }
                break;
        }
        drawStatusLine();
    }
}

void runLoopWithoutRelease(KeyboardSource& kb) {
    bool got_repeat = false;

    while (g_running.load()) {
        if (terminateRequested()) break;
        const int dir = g_direction.load();
        int timeout = kIdleTimeoutMs;
        if (dir != 0) timeout = got_repeat ? kHoldRepeatTimeoutMs : kHoldFirstTimeoutMs;

        KeyEvent ev;
        if (!kb.poll(ev, timeout)) {
            if (dir != 0) {
                g_direction.store(0);
                got_repeat = false;
            }
            drawStatusLine();
            continue;
        }

        switch (ev.key) {
            case Key::Up:
                if (g_direction.load() == +1) {
                    got_repeat = true;
                } else {
                    g_direction.store(+1);
                    got_repeat = false;
                }
                break;
            case Key::Down:
                if (g_direction.load() == -1) {
                    got_repeat = true;
                } else {
                    g_direction.store(-1);
                    got_repeat = false;
                }
                break;
            default:
                got_repeat = false;
                if (!handleAction(ev.key, kb)) {
                    g_running.store(false);
                    return;
                }
                break;
        }
        drawStatusLine();
    }
}

}  // namespace

int runKeyboardControl(taihu::CanInterface& can) {
    // 每次进入都必须复位全部共享状态，否则上一次退出后残留的 atomic 会立刻停机。
    g_rpm.store(kDefaultRpm);
    g_direction.store(0);
    g_motor_index.store(0);
    g_print_request.store(false);
    g_running.store(true);

    std::printf("\n========================================\n");
    std::printf("  键盘速度控制\n");
    std::printf("========================================\n");
    std::printf("  一条腿：电机 ID 1~4（减速比 101/81/81/101）\n");
    std::printf("  ↑ 按住逆时针转，↓ 按住顺时针转，松手即停\n");
    std::printf("  Ctrl+V 改转速 | Ctrl+1~4 换电机 | Ctrl+P 看信息 | q 退出\n");
    std::printf("  Ctrl+C 终止整个程序\n");
    std::printf("----------------------------------------\n");

    // 1. 初始化四个电机
    std::vector<std::unique_ptr<taihu::MotorController>> motors;
    motors.reserve(4);
    for (std::size_t i = 0; i < 4; ++i) {
        auto m = std::make_unique<taihu::MotorController>(can, kMotorIds[i], kMotorIds[i]);
        m->setGearRatio(kMotorGearRatios[i]);
        m->clearError();
        if (kApplyVelocityGains) {
            m->setVelocityKp(kVelocityKp);
            m->setVelocityKi(kVelocityKi);
            m->setVelocityKd(kVelocityKd);
        }
        motors.push_back(std::move(m));
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    std::printf("[信息] 四个电机初始化完成（ID 1~4）\n");

    // 2. 输入初始转速
    std::printf("请输入初始转速（rpm，输出端，范围 %.1f~%.1f，默认 %.1f）：", kMinRpm, kMaxRpm,
                kDefaultRpm);
    double rpm = kDefaultRpm;
    const int rpm_scanned = std::scanf("%lf", &rpm);
    if (terminateRequested()) {
        std::clearerr(stdin);
        std::printf("\n[信息] 收到 Ctrl+C，键盘控制已取消\n");
        return -1;
    }
    if (rpm_scanned != 1 || rpm < kMinRpm || rpm > kMaxRpm) {
        std::printf("[提示] 输入无效或超出范围，使用默认值 %.1f rpm\n", kDefaultRpm);
        rpm = kDefaultRpm;
    }
    g_rpm.store(rpm);
    std::clearerr(stdin);
    int c = 0;
    while ((c = std::getchar()) != '\n' && c != EOF) {
    }

    // 3. 键盘后端：evdev 优先，失败回退终端 raw 模式
    std::vector<std::string> evdev_devices;
    std::unique_ptr<KeyboardSource> kb = EvdevKeyboard::create(evdev_devices);
    if (kb) {
        std::printf("[信息] 键盘后端：evdev（/dev/input）—— 支持真实按下/松开，松手立即停止\n");
        for (const std::string& dev : evdev_devices)
            std::printf("       已监听键盘设备：%s\n", dev.c_str());
    } else {
        auto tkb = TermiosKeyboard::create();
        if (!tkb) {
            std::printf("[错误] 无法初始化键盘：stdin 不是终端，且 /dev/input 不可读\n");
            return -1;
        }
        kb = std::move(tkb);

        std::printf("[提示] 键盘后端：终端 raw 模式（未能读取 /dev/input，普通用户默认如此）\n");
        std::printf("       该模式收不到真实「松开」事件，改用按键自动重复判定松手，\n");
        std::printf("       松手后停机延迟约 %d ms。\n", kHoldRepeatTimeoutMs);
        std::printf("       如需松手立即停止，可把自己加入 input 组后注销重登：\n");
        std::printf("         sudo usermod -aG input $USER\n");
    }

    // 4. 终端 raw 模式下若收到 Ctrl+C，先恢复终端再退出
    setTerminalRestoreHook(&restoreTerminalInSignal);

    printHelp();
    drawStatusLine();

    // 5. 启动控制线程，进入键盘主循环
    std::thread ctrl_thread(controlThread, std::ref(motors));

    if (kb->hasReleaseEvents()) runLoopWithRelease(*kb);
    else runLoopWithoutRelease(*kb);

    // 6. 退出清理
    g_running.store(false);
    g_direction.store(0);
    ctrl_thread.join();

    setTerminalRestoreHook(nullptr);
    kb.reset();

    if (terminateRequested()) {
        std::printf("\n[信息] 收到 Ctrl+C，键盘控制已终止，全部电机停止并抱闸\n");
        return -1;
    }
    std::printf("\n[信息] 键盘控制已退出，全部电机停止并抱闸\n");
    return 0;
}

}  // namespace leg_tools