// =============================================================================
//  real_backend.h —— 真实硬件后端（--backend real）
//
//  组成（全部拷贝改写自 Walking_System，不修改原工程任何文件）：
//    - CanBus ×2（can0/can1）：单接收线程+信箱，含手爪帧路由（新增）
//    - 编码器线程：4 颗 MPT 共享 /dev/ttyUSB0（地址 1..4，BUS 协议），
//      单线程轮询 200Hz/颗，差分+unwrap+坏帧拦截+中值+IIR（照 encoderLoop）
//    - 电机使能序列：0x0A==0 → 0x08 → 0x71=0 → 0x1C=0 → 20ms → 0x71 复核
//    - 手爪 worker ×2：边沿指令 → settle(换向 0.35s) → SeekOpen/Grip →
//      到位确认（HOLD/target_reached）→ GripState；心跳 0.2s，看门狗 500ms
//
//  安全边界：零位校验（|MPT − 电机换算| < zero_tolerance）通过才解抱闸；
//  任何启动步骤失败 → start() 返回 false，主程序不进入控制环。
// =============================================================================
#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "ws/mit_ctl.h"
#include "can_bus.h"
#include "mpt_encoder.h"
#include "claw_protocol.h"

namespace ws {

class RealBackend : public Backend {
public:
    explicit RealBackend(const AppConfig& cfg);
    ~RealBackend() override;
    bool start(std::string& err) override;
    void exchange(const double motor_tau[kNumJoints],
                  const GripCmd grip[kNumLegs], double dt) override;
    void fillRaw(State& s) override;
    void stop() override;

    /// 标定观测口（--calib）：最近一帧手爪诊断帧的三路霍尔码。
    /// 只读 CAN 信箱缓存，不发帧、不进控制路径。无帧返回 false。
    bool latestHall(int leg, uint8_t codes[3]) const;

private:
    // ── 编码器共享总线（4 颗 MPT，一条 RS485）──
    struct EncChannel {
        int joint = -1;                  ///< 全局关节索引
        std::unique_ptr<MptEncoder> enc;
        // 线程内私有滤波状态
        bool init = false;
        double prev_wrapped = 0.0;
        double unwrapped = 0.0;
        double prev_raw_vel = 0.0;
        double prev2_raw_vel = 0.0;
        int raw_vel_count = 0;
        double filtered_vel = 0.0;
        Clock::time_point prev_stamp{};
        // 共享输出
        std::mutex mtx;
        bool valid = false;
        double angle_rad = 0.0;          ///< 关节端口径（已乘 direction）
        double vel_rad_s = 0.0;
        Clock::time_point stamp{};
        int consecutive_failures = 0;
    };

    void encoderLoop();
    bool enableMotors(std::string& err);
    bool zeroCheck(std::string& err);
    void clawLoop(int leg);
    void clawSendCmd(int leg, hands2can::Opcode op, uint8_t byte6 = 0);
    bool clawWaitDone(int leg, hands2can::Opcode op, double timeout_s);

    const AppConfig& cfg_;
    std::unique_ptr<CanBus> bus_[kNumLegs];
    std::unique_ptr<Rs485Port> enc_port_;
    EncChannel enc_ch_[4];
    std::thread enc_thread_;
    std::atomic<bool> enc_stop_{false};

    // 手爪 worker
    struct ClawWorker {
        std::thread th;
        std::atomic<int> request{0};       ///< 0=无 1=Close 2=Open（边沿）
        std::atomic<int> phase{static_cast<int>(GripPhase::Open)};
        std::mutex mtx;
        double confirm_t = 0.0;
        uint8_t seq = 0;
        double next_beat = 0.0;
        GripCmd last_dir = GripCmd::Hold;
        bool seen_fb = false;
        // ── 三层时序（阶段 1a）：物理确认与实测时长 ──
        bool verified = false;             ///< clawWaitDone 成功（mtx 保护）
        double motion_start = -1.0;        ///< 指令发出时刻（静默后）
        double measured = -1.0;            ///< 最近实测动作时长
    } claw_[kNumLegs];
    std::atomic<bool> claw_stop_{false};
    Clock::time_point t0_{};

    bool started_ = false;
    bool motors_enabled_ = false;

    double nowS() const {
        return std::chrono::duration<double>(Clock::now() - t0_).count();
    }
};

} // namespace ws