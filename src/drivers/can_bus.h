#ifndef WS_CAN_BUS_H
#define WS_CAN_BUS_H

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "mit_protocol.h"
#include "can_interface.h"
#include "socket_can.h"

namespace ws {

using Clock = std::chrono::steady_clock;

/**
 * @file can_bus.h
 * @brief 一条 CAN 总线的独占管理者：单接收线程 + 按电机 ID 分发。
 *
 * 为什么必须这样设计（原 4 个 demo 不能直接照搬到一条腿上）：
 *   - 原本每个 demo 都是「单进程独占一条总线，send() 之后自己 readMotorFeedback()」，
 *     一条总线上只有 1 个电机，随便抢帧都不会错。
 *   - 一条腿的 4 个关节编号分别挂在同一条总线（ID 1/2/3/4）。如果 4 个关节各自
 *     调用 receive()，任何一个关节都会把别人的帧读走，导致对方饿死。
 *   - SocketCanInterface 没有装硬件过滤器（无 can_filter），去重只能靠软件。
 *
 * 所以本类的职责是：
 *   1. 独占一条 CAN 接口，只有一个线程调用 can_.receive()；
 *   2. 收到的每一帧按 `frame.id` 分类：
 *        - dlc==8 且 data[0] 是错误码+1（1..0x10）→ MIT 反馈帧，投递到该 ID 的信箱；
 *        - dlc>=5 且 data[0] 是命令码        → 写命令应答，唤醒等待该命令的同步调用；
 *        - 其它                              → 计入 unknown，丢弃；
 *   3. 上层「读反馈」只是抄信箱，不再碰 socket，因此 200Hz 控制环与
 *      初始化阶段的同步命令（0x71 / 0x0A / 0x14 / 0x1C ...）可以共存。
 *
 * ★ 刻意不提供 drain()：清空 socket 缓冲区会把相邻关节的帧一起丢掉。
 *   原 demo 里 read8ByteMode()/setMitMode() 内部的 can.drain() 在这里已全部去掉。
 */
class CanBus {
public:
    /// 判定「MIT 反馈帧」时 data[0] 的上界：协议里 data[0] = error_code + 1，
    /// 已定义的错误位只到 0x0D，取 0x10 留余量。写命令应答的 data[0] 都是命令码
    /// （0x02/0x0A/0x0B/0x0C/0x14/0x71/0x8C ...），全部 > 0x10，不会混淆。
    static constexpr uint8_t kMaxMitErrorByte = 0x10;

    explicit CanBus(std::string interface_name, int bitrate = 1000000);
    ~CanBus();

    CanBus(const CanBus&) = delete;
    CanBus& operator=(const CanBus&) = delete;

    const std::string& interfaceName() const { return interface_; }

    /**
     * @brief 登记这条总线上需要闭环的关节。
     * @param motor_id 电机 CAN ID（同时是收发标识符）
     * @param model    电机型号参数，用于反馈解码
     *
     * 必须在 start() 之前调用：接收线程启动后 slots_ 不再变动，
     * 这样分发路径上不需要为容器结构加锁。
     */
    void attachJoint(unsigned motor_id, const ws::MitModel& model);
    bool hasJoint(unsigned motor_id) const;
    std::vector<unsigned> jointIds() const;

    // ── 手爪帧信箱（本项目新增：手爪与电机共总线，ID=base+1/+2/+3）─────────
    /// 登记手爪反馈 ID 区间（base+1..base+3）。必须在 start() 之前调用。
    void attachClaw(unsigned base_id);
    /// 取手爪某偏移 ID（base+offset，offset=1..3）最近一帧原始字节。
    bool latestClawFrame(unsigned offset, uint8_t data[8], uint8_t* dlc,
                         Clock::time_point* stamp) const;
    /// 手爪命令帧（8 字节，发往 base_id）。
    bool sendClawFrame(unsigned base_id, const uint8_t data[8]);

    /// 打开 SocketCAN 接口并启动接收线程。打开失败抛 std::runtime_error。
    void start();
    /// 停止接收线程并关闭接口。可重复调用。
    void stop();
    bool opened() const { return opened_.load(); }

    // ── 反馈信箱（200Hz 控制环用，绝不阻塞）──────────────────────────────
    /// 取该 ID 最近一次 MIT 反馈。返回 false 表示本轮从未收到过。
    bool latestFeedback(unsigned motor_id, ws::MitFeedback* out,
                        Clock::time_point* stamp) const;
    /// 最近一次 MIT 反馈的年龄（秒）。从未收到返回一个很大的值。
    double feedbackAgeSec(unsigned motor_id) const;

    // ── 发送 ────────────────────────────────────────────────────────────
    bool sendFrame(const ws::CanFrame& frame);
    /// 打包并发送 Kp=Kd=0 的纯力矩 MIT 帧（本工程外环 PD 在关节端算）。
    bool sendMitTorque(unsigned motor_id, double motor_torque_nm);
    /// 0x02 停止/抱闸帧。发送失败时打印「请使用现场急停」。
    void sendStop(unsigned motor_id);

    // ── 同步读写命令（初始化阶段用）──────────────────────────────────────
    /// 0x71 写 0 = 人型接口（PT/MIT）。写入无应答，内部读回复核一次。
    bool setMitMode(unsigned motor_id);
    /// 0x71 读回当前的 8 字节模式。
    bool readMitMode(unsigned motor_id, uint32_t* mode);
    /// 无应答写命令（dlc=5，小端 int32）。
    bool writeInt32(unsigned motor_id, uint8_t cmd, int32_t value);
    /// 有应答读命令（dlc=1 发命令，等同一 ID、同一命令码、dlc>=5 的应答）。
    bool readInt32(unsigned motor_id, uint8_t cmd, int32_t* value,
                   int timeout_ms = 500);
    /// 0x14 读母线电压（V）。
    bool readBusVoltage(unsigned motor_id, int32_t* voltage_v);
    /// 0x8C 读低压保护阈值（V）。
    bool readLowVoltageThreshold(unsigned motor_id, int32_t* voltage_v);
    /// 0x0A 读错误状态位域（锁存：原因消失后仍为 1）。
    bool readErrorBits(unsigned motor_id, uint32_t* bits);
    /// 0x0B 清除电机错误。无参数命令，**DLC=1**，无应答。
    ///
    /// 发出去只代表字节进了 socket；是否真的清掉必须再读 0x0A 复核。
    /// 别把这帧写成 DLC=5：0x0B 没有参数，驱动器会整帧丢弃，表现成「清不掉」。
    bool clearErrorBits(unsigned motor_id);
    /// 把当前力矩清零，用于「解抱闸」：0x1C 写 0。
    ///
    /// 0x1C 是**无应答**写命令，发出去只代表字节进了 socket，不代表驱动器收到了。
    /// 旧实现只发一次就置位，一旦这一帧丢失/被驱动器丢弃，后续会全程对着锁死的
    /// 抱闸发满力矩而电流恒为零（现场表现：{关节} 无抱闸"咔"声 → [3/5] 零位移）。
    /// 这里改为「重发 attempts 次 + 每次都用 0x71 读回证明链路还活着」。
    bool releaseBrake(unsigned motor_id, int attempts = 3);

    // ── 诊断 ────────────────────────────────────────────────────────────
    struct Stats {
        unsigned long long received = 0;   ///< 收到并成功解码的总帧数
        unsigned long long feedback = 0;   ///< 分发到关节信箱的 MIT 反馈帧
        unsigned long long responses = 0;  ///< 判定为写命令应答的帧
        unsigned long long unknown = 0;    ///< 无法归类/未登记的 ID
        unsigned long long send_failures = 0;
    };
    Stats stats() const;
    std::string statsLine() const;

private:
    struct JointSlot {
        unsigned motor_id = 0;
        ws::MitModel model;
        ws::MitFeedback value;
        Clock::time_point stamp{};
        bool valid = false;
        unsigned long long received = 0;
    };

    struct ResponseSlot {
        bool ready = false;
        uint8_t cmd = 0;
        ws::CanFrame frame{};
    };

    struct ClawSlot {
        unsigned base_id = 0;
        struct Entry {
            bool valid = false;
            ws::CanFrame frame{};
            Clock::time_point stamp{};
        };
        Entry entries[4];   ///< 下标 = id − base_id（1..3 有效）
    };
    ClawSlot claw_;
    mutable std::mutex claw_mutex_;

    JointSlot* findSlot(unsigned motor_id);
    const JointSlot* findSlot(unsigned motor_id) const;

    void receiveLoop();
    void bumpReceived();
    void bumpUnknown();
    void bumpResponses();
    void bumpFeedback();

    /// 注册待收应答 → 发命令 → 等应答。payload 为空时按 dlc=1 只发命令码。
    bool commandRoundTrip(unsigned motor_id, uint8_t cmd, const uint8_t* payload,
                          uint8_t dlc, ws::CanFrame* out, int timeout_ms);

    std::string interface_;
    int bitrate_ = 1000000;
    ws::SocketCanInterface can_;
    std::atomic<bool> opened_{false};

    /// start() 之后不再增删，因此可以无锁读结构、只对 feedback 字段加锁。
    std::vector<JointSlot> slots_;
    mutable std::mutex slots_mutex_;

    std::map<unsigned, ResponseSlot> responses_;
    std::mutex response_mutex_;
    std::condition_variable response_cv_;

    /// socket 的 write() 虽然对单次小帧是原子的，但多关节同拍发帧时
    /// 仍要保证「一帧写完再写下一帧」，避免部分写导致帧交错。
    std::mutex send_mutex_;

    std::atomic<bool> stop_{false};
    std::thread receiver_;

    mutable std::mutex stats_mutex_;
    Stats stats_;
};

} // namespace ws

#endif // WS_CAN_BUS_H