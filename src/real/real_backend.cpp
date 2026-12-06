#include "real_backend.h"

#include <cmath>
#include <cstring>

#include "claw_codec.h"
#include "mit_protocol.h"

namespace ws {

namespace {
inline double wrapRad(double a) {
    while (a > kPi) a -= 2.0 * kPi;
    while (a <= -kPi) a += 2.0 * kPi;
    return a;
}
inline double median3(double a, double b, double c) {
    return (a > b) ? ((b > c) ? b : ((a > c) ? c : a))
                   : ((a > c) ? a : ((b > c) ? c : b));
}
inline double lowPassAlpha(double dt, double fc_hz) {
    const double rc = 1.0 / (2.0 * kPi * fc_hz);
    return dt / (rc + dt);
}
constexpr double kMotorCpr = 262144.0;   ///< 0x08 位置 cnt/圈（照原工程）
} // namespace

RealBackend::RealBackend(const AppConfig& cfg) : cfg_(cfg) {
    t0_ = Clock::now();
}

RealBackend::~RealBackend() { stop(); }

// ── 启动 ────────────────────────────────────────────────────────────────────
bool RealBackend::start(std::string& err) {
    // ① CAN 总线 ×2：登记电机 + 手爪 ID
    for (int leg = 0; leg < kNumLegs; ++leg) {
        bus_[leg] = std::make_unique<CanBus>(cfg_.legs[leg].can_interface);
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const JointConfig& j = cfg_.legs[leg].joints[k];
            bus_[leg]->attachJoint(j.motor_id, mitModel(j.motor_model));
        }
        bus_[leg]->attachClaw(cfg_.claw_base_id[leg]);
        try {
            bus_[leg]->start();
        } catch (const std::exception& e) {
            err = std::string("打开 CAN 失败：") + e.what();
            return false;
        }
    }

    // ② 编码器串口（4 颗共享一条 RS485）
    enc_port_ = std::make_unique<Rs485Port>();
    std::string port_err;
    const std::string dev = cfg_.legs[0].joints[1].enc_device;
    if (!enc_port_->open(dev, cfg_.legs[0].joints[1].enc_baud, &port_err)) {
        err = "打开编码器串口失败（" + dev + "）：" + port_err;
        return false;
    }
    int ch = 0;
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const JointConfig& j = cfg_.legs[leg].joints[k];
            if (!j.is_p) continue;
            enc_ch_[ch].joint = leg * kJointsPerLeg + k;
            enc_ch_[ch].enc = std::make_unique<MptEncoder>(
                *enc_port_, MptEncoder::Protocol::BUS,
                static_cast<uint8_t>(j.enc_address), MptEncoder::Output::Single24);
            ++ch;
        }
    }
    // 上电先各读一次：确认 4 颗都在线
    for (auto& c : enc_ch_) {
        MptEncoder::Sample s{};
        if (!c.enc->readPosition(s) || s.error) {
            err = "编码器地址 " + std::to_string(c.enc->address()) +
                  " 上电读取失败：" + c.enc->lastError();
            return false;
        }
    }

    // ③ 电机错误检查 + 零位校验（此时抱闸仍锁，电机不出力）
    if (!enableMotors(err)) return false;   // 只查错+读位置，不解抱闸
    if (!zeroCheck(err)) return false;

    // ④ 解抱闸（0x71=0 → 0x1C=0 → 20ms → 复核）
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const JointConfig& j = cfg_.legs[leg].joints[k];
            if (!bus_[leg]->setMitMode(j.motor_id)) {
                err = j.name + " 写 0x71=0（PT/MIT）失败";
                return false;
            }
            if (!bus_[leg]->releaseBrake(j.motor_id)) {
                err = j.name + " 解抱闸（0x1C=0）失败";
                return false;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (!bus_[leg]->setMitMode(j.motor_id)) {
                err = j.name + " 解抱闸后复核 0x71=0 失败";
                return false;
            }
        }
    }
    motors_enabled_ = true;

    // ⑤ 编码器线程 + 手爪 worker
    enc_stop_.store(false);
    enc_thread_ = std::thread(&RealBackend::encoderLoop, this);
    claw_stop_.store(false);
    for (int leg = 0; leg < kNumLegs; ++leg)
        claw_[leg].th = std::thread(&RealBackend::clawLoop, this, leg);

    started_ = true;
    return true;
}

// 错误检查 + 读位置（照原使能序列前半段，抱闸不动）
bool RealBackend::enableMotors(std::string& err) {
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const JointConfig& j = cfg_.legs[leg].joints[k];
            uint32_t bits = 0;
            if (!bus_[leg]->readErrorBits(j.motor_id, &bits)) {
                err = j.name + " 读错误状态（0x0A）失败";
                return false;
            }
            if (bits != 0) {
                if (!bus_[leg]->clearErrorBits(j.motor_id) ||
                    !bus_[leg]->readErrorBits(j.motor_id, &bits) || bits != 0) {
                    err = j.name + " 存在电机故障（0x0A=" + std::to_string(bits) +
                          "），拒绝启动";
                    return false;
                }
            }
            int32_t cnt = 0;
            if (!bus_[leg]->readInt32(j.motor_id, 0x08, &cnt)) {
                err = j.name + " 读位置（0x08）失败";
                return false;
            }
        }
    }
    return true;
}

// 零位校验：|MPT 关节角 − sign·电机位置/R| < zero_tolerance
bool RealBackend::zeroCheck(std::string& err) {
    for (auto& c : enc_ch_) {
        const int i = c.joint;
        const JointConfig& j =
            cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
        const int leg = i / kJointsPerLeg;
        MptEncoder::Sample s{};
        if (!c.enc->readPosition(s) || s.error) {
            err = j.name + " 零位校验读编码器失败";
            return false;
        }
        int32_t cnt = 0;
        if (!bus_[leg]->readInt32(j.motor_id, 0x08, &cnt)) {
            err = j.name + " 零位校验读电机位置失败";
            return false;
        }
        const double motor_rad = cnt * 2.0 * kPi / kMotorCpr;
        const double joint_from_motor = j.sign * motor_rad / j.R;
        const double joint_from_enc = j.enc_direction * s.angle_deg * kDeg;
        const double diff = std::abs(wrapRad(joint_from_enc - joint_from_motor));
        if (diff > j.zero_tolerance) {
            err = j.name + " 零位校验失败：编码器 " +
                  std::to_string(joint_from_enc / kDeg) + "° vs 电机换算 " +
                  std::to_string(joint_from_motor / kDeg) + "°（差 " +
                  std::to_string(diff / kDeg) + "° > 容差 " +
                  std::to_string(j.zero_tolerance / kDeg) + "°）";
            return false;
        }
    }
    return true;
}

// ── 编码器线程（单线程轮询 4 颗，每颗目标 200Hz）────────────────────────────
void RealBackend::encoderLoop() {
    // 每轮 4 颗各读一次 ≈ 4×0.8ms = 3.2ms < 5ms 预算。
    // 坏帧拦截/unwrap/差分+中值+IIR 逐行照原 encoderLoop。
    const auto round_period = std::chrono::microseconds(5000);
    auto tick = Clock::now();
    while (!enc_stop_.load()) {
        for (auto& c : enc_ch_) {
            if (enc_stop_.load()) break;
            const int i = c.joint;
            const JointConfig& j =
                cfg_.legs[i / kJointsPerLeg].joints[i % kJointsPerLeg];
            MptEncoder::Sample sample{};
            const bool sent = c.enc->sendReadRequest();
            const bool received =
                sent && c.enc->receiveSample(sample, j.enc_timeout_ms);
            if (!received || sample.error) {
                std::lock_guard<std::mutex> lk(c.mtx);
                ++c.consecutive_failures;
                if (c.consecutive_failures > j.enc_max_errors) c.valid = false;
                continue;
            }
            const double wrapped = wrapRad(sample.angle_deg * kDeg);
            if (!c.init) {
                c.init = true;
                c.prev_wrapped = wrapped;
                c.unwrapped = wrapped;
                c.prev_stamp = sample.stamp;
            } else {
                const double dt = std::chrono::duration<double>(
                                      sample.stamp - c.prev_stamp).count();
                const double delta = wrapRad(wrapped - c.prev_wrapped);
                // 单帧跳变上限 = 电机限速/R × dt × 裕度（拦 CRC 自洽坏帧）
                const double max_step =
                    j.max_fb_speed_motor / j.R * dt * j.enc_step_margin;
                if (dt > 1e-6 && std::abs(delta) > max_step) {
                    std::lock_guard<std::mutex> lk(c.mtx);
                    ++c.consecutive_failures;
                    if (c.consecutive_failures > j.enc_max_errors) c.valid = false;
                    continue;   // stamp 不推进，恢复帧按累计 dt 差分
                }
                c.unwrapped += delta;
                c.prev_wrapped = wrapped;
                c.prev_stamp = sample.stamp;
                if (dt > 1e-3) {
                    const double raw_vel = j.enc_direction * delta / dt;
                    double denoised = raw_vel;
                    if (c.raw_vel_count >= 2)
                        denoised = median3(c.prev2_raw_vel, c.prev_raw_vel, raw_vel);
                    c.prev2_raw_vel = c.prev_raw_vel;
                    c.prev_raw_vel = raw_vel;
                    if (c.raw_vel_count == 0) c.filtered_vel = denoised;
                    else c.filtered_vel += lowPassAlpha(dt, j.vel_filter_hz) *
                                           (denoised - c.filtered_vel);
                    if (c.raw_vel_count < 2) ++c.raw_vel_count;
                }
            }
            std::lock_guard<std::mutex> lk(c.mtx);
            c.valid = true;
            c.angle_rad = j.enc_direction * c.unwrapped;
            c.vel_rad_s = c.filtered_vel;
            c.stamp = sample.stamp;
            c.consecutive_failures = 0;
        }
        tick += round_period;
        if (tick < Clock::now()) tick = Clock::now();
        std::this_thread::sleep_until(tick);
    }
}

// ── 手爪 worker ─────────────────────────────────────────────────────────────
void RealBackend::clawSendCmd(int leg, hands2can::Opcode op, uint8_t byte6) {
    ClawWorker& w = claw_[leg];
    const auto f = hands2can::encode_command(w.seq++, op, 0, 0, byte6);
    bus_[leg]->sendClawFrame(cfg_.claw_base_id[leg], f.data());
}

// 等动作完成：HOLD/target_reached（SeekOpen 也接受 Idle+fault 锁存）。
// 期间维持心跳（0.2s）。返回 false = 超时/真故障。
bool RealBackend::clawWaitDone(int leg, hands2can::Opcode op, double timeout_s) {
    ClawWorker& w = claw_[leg];
    const double deadline = nowS() + timeout_s;
    bool seen_moving = false;
    while (!claw_stop_.load() && nowS() < deadline) {
        if (nowS() >= w.next_beat) {
            clawSendCmd(leg, hands2can::Opcode::Heartbeat);
            w.next_beat = nowS() + hands2can::kHeartbeatSeconds;
        }
        uint8_t data[8]; uint8_t dlc; Clock::time_point stamp;
        // 状态帧 base+2；故障也走状态帧
        if (bus_[leg]->latestClawFrame(2, data, &dlc, &stamp)) {
            const auto fb = hands2can::decode_frame(
                data, dlc, cfg_.claw_base_id[leg] + 2, cfg_.claw_base_id[leg]);
            if (fb.kind == hands2can::Feedback::Kind::Status ||
                fb.kind == hands2can::Feedback::Kind::Fault) {
                const auto& st = fb.status;
                if (st.state == hands2can::State::Moving) seen_moving = true;
                const bool done = seen_moving &&
                    (st.target_reached || st.state == hands2can::State::Hold ||
                     (op == hands2can::Opcode::SeekOpen &&
                      st.state == hands2can::State::Idle));
                if (done) return true;
                if (st.fault_mask != 0) {
                    const uint8_t real = st.fault_mask &
                        (hands2can::kFaultSync | hands2can::kFaultCommTimeout);
                    if (op == hands2can::Opcode::Grip && real == 0) return true;
                    if (op == hands2can::Opcode::SeekOpen) return true;  // 堵转正常
                    if (real != 0) return false;
                }
            }
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }
    return false;
}

void RealBackend::clawLoop(int leg) {
    ClawWorker& w = claw_[leg];
    w.next_beat = nowS();
    // 初始相位：读一帧状态判断（HOLD=Closed，Idle=Open）；读不到按 Open。
    {
        uint8_t data[8]; uint8_t dlc; Clock::time_point stamp;
        for (int tries = 0; tries < 20 && !claw_stop_.load(); ++tries) {
            clawSendCmd(leg, hands2can::Opcode::Heartbeat);
            std::this_thread::sleep_for(std::chrono::milliseconds(20));
            if (bus_[leg]->latestClawFrame(2, data, &dlc, &stamp)) {
                const auto fb = hands2can::decode_frame(
                    data, dlc, cfg_.claw_base_id[leg] + 2, cfg_.claw_base_id[leg]);
                if (fb.kind == hands2can::Feedback::Kind::Status) {
                    w.phase.store(fb.status.state == hands2can::State::Hold
                                      ? static_cast<int>(GripPhase::Closed)
                                      : static_cast<int>(GripPhase::Open));
                    w.last_dir = fb.status.state == hands2can::State::Hold
                                     ? GripCmd::Close : GripCmd::Open;
                    w.seen_fb = true;
                    w.verified = true;   // 固件状态帧即物理证据
                    break;
                }
            }
        }
    }
    while (!claw_stop_.load()) {
        const int req = w.request.exchange(0);
        if (req == 0) {
            // 空闲：维持心跳（喂 500ms 看门狗）
            if (nowS() >= w.next_beat) {
                clawSendCmd(leg, hands2can::Opcode::Heartbeat);
                w.next_beat = nowS() + hands2can::kHeartbeatSeconds;
            }
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
            continue;
        }
        const GripCmd cmd = (req == 1) ? GripCmd::Close : GripCmd::Open;
        const bool reversing =
            (w.last_dir == GripCmd::Close && cmd == GripCmd::Open) ||
            (w.last_dir == GripCmd::Open && cmd == GripCmd::Close);
        w.phase.store(cmd == GripCmd::Close ? static_cast<int>(GripPhase::Closing)
                                            : static_cast<int>(GripPhase::Opening));
        // 换向：先 Stop 再静默 0.35s（固件硬门 300ms 无霍尔边沿 + 裕度）
        if (reversing) {
            clawSendCmd(leg, hands2can::Opcode::Stop);
            const double until = nowS() + hands2can::kDirectionSettleSeconds;
            while (!claw_stop_.load() && nowS() < until) {
                if (nowS() >= w.next_beat) {
                    clawSendCmd(leg, hands2can::Opcode::Heartbeat);
                    w.next_beat = nowS() + hands2can::kHeartbeatSeconds;
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(10));
            }
        }
        bool ok = false;
        const double t_cmd = nowS();
        if (cmd == GripCmd::Close) {
            clawSendCmd(leg, hands2can::Opcode::Grip);
            ok = clawWaitDone(leg, hands2can::Opcode::Grip, 1.5);
        } else {
            clawSendCmd(leg, hands2can::Opcode::SeekOpen, 0);   // 三路同帧
            ok = clawWaitDone(leg, hands2can::Opcode::SeekOpen, 2.0);
        }
        if (ok) {
            std::lock_guard<std::mutex> lk(w.mtx);
            w.phase.store(cmd == GripCmd::Close ? static_cast<int>(GripPhase::Closed)
                                                : static_cast<int>(GripPhase::Open));
            w.confirm_t = nowS();
            w.last_dir = cmd;
            w.verified = true;
            w.motion_start = t_cmd;
            w.measured = w.confirm_t - t_cmd;
        } else {
            clawSendCmd(leg, hands2can::Opcode::Stop);
            w.phase.store(static_cast<int>(GripPhase::Fault));
            std::lock_guard<std::mutex> lk(w.mtx);
            w.verified = false;
        }
    }
}

// ── 每拍交换 ────────────────────────────────────────────────────────────────
void RealBackend::exchange(const double motor_tau[kNumJoints],
                           const GripCmd grip[kNumLegs], double dt) {
    (void)dt;
    if (!started_) return;
    // PT 帧：kp=kd=pos=spd=0，只有力矩（驱动器请求-应答：发帧才有反馈）
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const JointConfig& j = cfg_.legs[leg].joints[k];
            bus_[leg]->sendMitTorque(j.motor_id,
                                     motor_tau[leg * kJointsPerLeg + k]);
        }
    }
    // 手爪边沿指令（电平→边沿由 worker 的 request.exchange 保证）
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (grip[leg] == GripCmd::Close) claw_[leg].request.store(1);
        else if (grip[leg] == GripCmd::Open) claw_[leg].request.store(2);
    }
}

bool RealBackend::latestHall(int leg, uint8_t codes[3]) const {
    if (leg < 0 || leg >= kNumLegs || !bus_[leg]) return false;
    uint8_t data[8]; uint8_t dlc;
    if (!bus_[leg]->latestClawFrame(3, data, &dlc, nullptr)) return false;
    const auto fb = hands2can::decode_frame(
        data, dlc, cfg_.claw_base_id[leg] + 3, cfg_.claw_base_id[leg]);
    if (fb.kind != hands2can::Feedback::Kind::Diagnostic) return false;
    for (int m = 0; m < 3; ++m) codes[m] = fb.diagnostic.hall_codes[m];
    return true;
}

void RealBackend::fillRaw(State& s) {
    const auto now = Clock::now();
    for (int leg = 0; leg < kNumLegs; ++leg) {
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const int i = leg * kJointsPerLeg + k;
            const JointConfig& j = cfg_.legs[leg].joints[k];
            MitFeedback fb{};
            Clock::time_point stamp{};
            const bool have = bus_[leg]->latestFeedback(j.motor_id, &fb, &stamp);
            const double age = have
                ? std::chrono::duration<double>(now - stamp).count() : 1e9;
            s.motor_q[i] = fb.position_rad;
            s.motor_v[i] = fb.speed_rad_s;
            s.current_a[i] = fb.current_a;
            s.tau_fb[i] = fb.torque_nm;      // 电机端；MitCtl 换算关节端
            s.coil_temp[i] = fb.coil_temp_c;
            s.board_temp[i] = fb.board_temp_c;
            s.fb_age_us[i] = static_cast<uint64_t>(age * 1e6);
            if (j.is_p) {
                // P：编码器口径（线程已做差分+中值+IIR）
                for (auto& c : enc_ch_) {
                    if (c.joint != i) continue;
                    std::lock_guard<std::mutex> lk(c.mtx);
                    const double enc_age = c.valid
                        ? std::chrono::duration<double>(now - c.stamp).count() : 1e9;
                    s.q[i] = c.angle_rad;
                    s.v[i] = c.vel_rad_s;
                    s.fb_valid[i] = c.valid && enc_age < j.enc_fb_timeout_s;
                    s.fb_age_us[i] = static_cast<uint64_t>(enc_age * 1e6);
                }
            } else {
                s.fb_valid[i] = have && age < j.motor_fb_timeout_s;
            }
        }
    }
    for (int leg = 0; leg < kNumLegs; ++leg) {
        ClawWorker& w = claw_[leg];
        std::lock_guard<std::mutex> lk(w.mtx);
        s.grip[leg].phase = static_cast<GripPhase>(w.phase.load());
        s.grip[leg].confirm_time_s = w.confirm_t;
        s.grip[leg].confirmed =
            s.grip[leg].phase == GripPhase::Closed ||
            s.grip[leg].phase == GripPhase::Open;
        // 实机相位本就由固件完成标志驱动（物理真值），verified 与之同步；
        // 实测时长供 EMA 监控与 1b 标定统计。
        s.grip[leg].verified = w.verified && s.grip[leg].confirmed;
        s.grip[leg].action_start_s = w.motion_start;
        s.grip[leg].measured_action_s = w.measured;
    }
}

void RealBackend::stop() {
    if (!started_ && !motors_enabled_) return;
    claw_stop_.store(true);
    for (auto& w : claw_)
        if (w.th.joinable()) w.th.join();
    enc_stop_.store(true);
    if (enc_thread_.joinable()) enc_thread_.join();
    // 零力矩一拍 → 0x02 停止/抱闸
    for (int leg = 0; leg < kNumLegs; ++leg) {
        if (!bus_[leg]) continue;
        for (int k = 0; k < kJointsPerLeg; ++k) {
            const JointConfig& j = cfg_.legs[leg].joints[k];
            bus_[leg]->sendMitTorque(j.motor_id, 0.0);
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        for (int k = 0; k < kJointsPerLeg; ++k)
            bus_[leg]->sendStop(cfg_.legs[leg].joints[k].motor_id);
        bus_[leg]->stop();
    }
    if (enc_port_) enc_port_->close();
    started_ = false;
    motors_enabled_ = false;
}

std::unique_ptr<Backend> makeRealBackend(const AppConfig& cfg) {
    return std::make_unique<RealBackend>(cfg);
}

} // namespace ws