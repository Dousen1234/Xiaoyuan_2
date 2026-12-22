#include "joint_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <sstream>
#include <stdexcept>
#include <thread>

namespace legs_single {
namespace {

constexpr double kPi = 3.14159265358979323846;

double wrapRad(double x) {
    double wrapped = std::fmod(x + kPi, 2.0 * kPi);
    if (wrapped < 0.0)
        wrapped += 2.0 * kPi;
    return wrapped - kPi;
}

double median3(double a, double b, double c) {
    return std::max(std::min(a, b), std::min(std::max(a, b), c));
}

double lowPassAlphaFor(double dt, double cutoff_hz) {
    if (dt <= 0.0 || cutoff_hz <= 0.0)
        return 1.0;
    const double rc = 1.0 / (2.0 * kPi * cutoff_hz);
    return std::clamp(dt / (rc + dt), 0.0, 1.0);
}

// 五次多项式：s(0)=0, s(1)=1, s'(0)=s'(1)=s''(0)=s''(1)=0。
// 用它从 q0 插值到 0 时，q(u) = q0·(1−s(u)) 全程落在 q0 与 0 之间，
// 单调且两端速度/加速度为零 —— 这是「绝不绕整周、绝不走错方向」的保证。
double quinticS(double u) {
    const double u2 = u * u;
    const double u3 = u2 * u;
    return u3 * (10.0 + u * (-15.0 + 6.0 * u));
}

double quinticDS(double u) {
    const double u2 = u * u;
    return 30.0 * u2 * (1.0 + u * (-2.0 + u));
}

// ── 0x0A 错误位分类（docs/腿臂状态反馈与状态码说明.md 附录 B）──────────────
// 可恢复位：0x0B 清一下就该消失。清掉了还在 ⇒ 清错通道本身有问题，别硬使能。
constexpr uint32_t kRecoverableErrorBits =
    0x00000001u |  // bit0  内部软件错误
    0x00000010u |  // bit4  启动错误
    0x00000020u |  // bit5  速度反馈错误
    0x00000080u;   // bit7  软件错误
// 需人工位：电源/过流/温度/线束/驱动芯片这类物理原因。清不掉是正常的，
// 必须先排除物理原因，程序只能提醒、不能替人决定。
constexpr uint32_t kNeedsHumanErrorBits =
    0x00000002u |  // bit1  过压
    0x00000004u |  // bit2  欠压
    0x00000040u |  // bit6  过流
    0x00010000u |  // bit16 编码器通讯错误
    0x00020000u |  // bit17 电机温度过高
    0x00040000u |  // bit18 电路板温度过高
    0x00080000u;   // bit19 驱动芯片错误

// 定义在文件后半段的「供电与故障诊断」小节里。先声明，好让更早的 selfCheck()
// 也能拿它格式化错误位文本。
std::string decodeErrorBits(uint32_t bits);

} // namespace

const char* jointStateName(JointState state) {
    switch (state) {
    case JointState::Closed: return "Closed";
    case JointState::Preparing: return "Preparing";
    case JointState::SelfChecked: return "SelfChecked";
    case JointState::Ready: return "Ready";
    case JointState::Running: return "Running";
    case JointState::Faulted: return "Faulted";
    }
    return "Unknown";
}

JointController::JointController(const JointParams& params, CanBus& bus)
    : params_(params), bus_(bus) {
    params_.validate();
    model_ = taihu::mitModel(params_.motor_model);
}

JointController::~JointController() {
    shutdown();
}

double JointController::lowPassAlpha(double dt) const {
    return lowPassAlphaFor(dt, params_.velocity_filter_cutoff_hz);
}

double JointController::feedforwardTorque(double target_pos, double target_vel,
                                         double error_rad) {
    if (target_vel >= params_.ff_velocity_deadband) {
        latch_sign_ = 1.0;
    } else if (target_vel <= -params_.ff_velocity_deadband) {
        latch_sign_ = -1.0;
    } else if (std::abs(error_rad) > params_.ff_latch_realign_deg * kPi / 180.0) {
        latch_sign_ = (error_rad > 0.0) ? 1.0 : -1.0;
    }
    // 二元重力前馈：P1 的 G_2 含 sin(q2+q3)、P2 的 G_3 也含 sin(q2+q3)。
    // coupling_pos_rad_ 由 LegController 每拍设成"另一个关节的目标角"，
    // 与一元项同样用 target（不是实测），保证口径一致。
    // ff_couple_nm=0（Y 关节）时这一项恒为 0，退化成原一元模型。
    const double couple_term =
        params_.ff_couple_nm * std::sin(target_pos + coupling_pos_rad_);
    return params_.ff_A * std::cos(target_pos) + params_.ff_B * std::sin(target_pos) +
           params_.ff_C + params_.ff_Fc * latch_sign_ + params_.ff_b * target_vel +
           couple_term;
}

JointController::EncoderState JointController::encoderSnapshot() const {
    std::lock_guard<std::mutex> lock(encoder_mutex_);
    return encoder_state_;
}

JointFeedback JointController::snapshot() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return feedback_snapshot_;
}

JointTelemetry JointController::lastTelemetry() const {
    std::lock_guard<std::mutex> lock(snapshot_mutex_);
    return telemetry_snapshot_;
}

// ── 编码器（仅 P 关节）────────────────────────────────────────────────────

bool JointController::startEncoder(std::string* out_error, bool zero_encoder) {
    if (!isPJoint()) {
        if (out_error)
            *out_error = "关节 " + params_.name + " 不是 P 关节，不能启动编码器";
        return false;
    }
    // 共享模式下借用外部串口（多颗编码器共一条总线），自己不开 fd；
    // 未注入时保持原行为，每个 P 关节独占一个串口。
    taihu::Rs485Port* port = nullptr;
    if (shared_port_) {
        std::string error;
        if (!shared_port_->open(params_.encoder_device, params_.encoder_baud, &error)) {
            if (out_error)
                *out_error = "打开共享编码器串口失败（" + params_.encoder_device + "）：" +
                             error;
            return false;
        }
        port = &shared_port_->port();
    } else {
        port_ = std::make_unique<taihu::Rs485Port>();
        std::string error;
        if (!port_->open(params_.encoder_device, params_.encoder_baud, &error)) {
            port_.reset();
            if (out_error)
                *out_error = "打开编码器串口失败（" + params_.encoder_device + "）：" + error;
            return false;
        }
        port = port_.get();
    }
    encoder_ = std::make_unique<taihu::MptEncoder>(
        *port, taihu::MptEncoder::Protocol::BUS, params_.encoder_address,
        taihu::MptEncoder::Output::Single24);

    // 标零/读验证也要走总线。双腿场景下腿 A 的采集线程此时可能已经在跑，
    // 共享模式必须同样加锁，否则这两条序列会被插进别人的 drain() 里。
    std::unique_lock<std::timed_mutex> bus_lock;
    if (shared_port_) {
        bus_lock = shared_port_->acquire(params_.encoder_receive_timeout_ms * 8);
        if (!bus_lock.owns_lock()) {
            if (out_error)
                *out_error = "关节 " + params_.name + " 取共享编码器总线超时，拒绝继续";
            return false;
        }
    }

    if (zero_encoder) {
        if (!encoder_->setZero()) {
            if (out_error)
                *out_error = "编码器标零失败：" + encoder_->lastError();
            return false;
        }
        taihu::MptEncoder::Sample zero_sample{};
        if (!encoder_->readPosition(zero_sample) || zero_sample.error ||
            std::abs(wrapRad(zero_sample.angle_deg * kPi / 180.0)) >
                params_.zero_tolerance_deg * kPi / 180.0) {
            if (out_error)
                *out_error = "编码器标零后读回不在零位，拒绝继续";
            return false;
        }
    } else {
        taihu::MptEncoder::Sample current{};
        if (!encoder_->readPosition(current) || current.error) {
            if (out_error)
                *out_error = "沿用已有零点时读取编码器失败，拒绝继续";
            return false;
        }
    }

    encoder_stop_.store(false);
    encoder_thread_ = std::thread(&JointController::encoderLoop, this);
    return true;
}

void JointController::stopEncoder() {
    encoder_stop_.store(true);
    if (encoder_thread_.joinable())
        encoder_thread_.join();
}

void JointController::encoderLoop() {
    // 迁移自 tests/p_joint_mit_test_P1.cpp:617 的 readEncoderLoop。
    // 唯一改动：状态变量全部局部化，共享的 state 由 encoder_mutex_ 保护；
    // 退出条件从全局 stop_requested 换成成员 encoder_stop_。
    bool initialized = false;
    double previous_wrapped = 0.0;
    double unwrapped = 0.0;
    Clock::time_point previous_stamp{};

    constexpr int kVelocityBaselineFrames = 1;
    constexpr int kVelocityHistory = kVelocityBaselineFrames + 1;
    double angle_history[kVelocityHistory] = {};
    Clock::time_point stamp_history[kVelocityHistory] = {};
    int angle_history_count = 0;
    int angle_history_head = 0;
    double raw_velocity_prev1 = 0.0;
    double raw_velocity_prev2 = 0.0;
    int raw_velocity_count = 0;
    double filtered_velocity = 0.0;

    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / params_.encoder_hz));
    auto tick = Clock::now();

    while (!encoder_stop_.load() && !stopped_.load()) {
        taihu::MptEncoder::Sample sample{};
        // 共享总线时「请求 + 应答」必须整对原子：中间被别的编码器的 drain()
        // 插进来会直接丢帧。锁按接收超时的 2 倍等，等不到就按读失败计。
        std::unique_lock<std::timed_mutex> bus_lock;
        if (shared_port_) {
            bus_lock = shared_port_->acquire(params_.encoder_receive_timeout_ms * 2);
            if (!bus_lock.owns_lock()) {
                std::lock_guard<std::mutex> lock(encoder_mutex_);
                ++encoder_state_.consecutive_failures;
                encoder_state_.last_error = "共享编码器总线忙，本轮跳过";
                tick += period;
                if (tick < Clock::now())
                    tick = Clock::now() + period;
                std::this_thread::sleep_until(tick);
                continue;
            }
        }
        const bool sent = encoder_->sendReadRequest();
        const bool received =
            sent && encoder_->receiveSample(sample, params_.encoder_receive_timeout_ms);
        if (bus_lock.owns_lock())
            bus_lock.unlock();

        if (received && sample.error) {
            std::lock_guard<std::mutex> lock(encoder_mutex_);
            encoder_state_.error = true;
            encoder_state_.status = sample.status;
            ++encoder_state_.consecutive_errors;
            encoder_state_.consecutive_failures = 0;
            encoder_state_.last_error = "编码器状态错误";
        } else if (received) {
            const double wrapped = wrapRad(sample.angle_deg * kPi / 180.0);
            bool have_velocity = false;
            if (!initialized) {
                initialized = true;
                previous_wrapped = wrapped;
                unwrapped = wrapped;
                previous_stamp = sample.stamp;
                for (int i = 0; i < kVelocityHistory; ++i) {
                    angle_history[i] = unwrapped;
                    stamp_history[i] = sample.stamp;
                }
                angle_history_count = 1;
                angle_history_head = 0;
            } else {
                const double dt =
                    std::chrono::duration<double>(sample.stamp - previous_stamp).count();
                const double delta = wrapRad(wrapped - previous_wrapped);
                // 合理性检查：单帧角度跳变不得超过关节物理限速 × dt × 裕度。
                // 拦截 CRC 自洽的编码器坏帧（实测坏帧单帧跳 8~57°，正常帧
                // < 0.15°）。超限帧整帧丢弃：角度/速度保持上一有效值，
                // stamp 不推进（恢复帧按累计 dt 差分，unwrap 不会脱轨）；
                // 计入连续失败，持续坏帧走既有「样点过旧」保护停机。
                const double max_step =
                    params_.max_feedback_motor_speed_rad_s /
                    params_.motor_output_per_joint * dt * params_.encoder_max_step_margin;
                if (std::abs(delta) > max_step) {
                    std::lock_guard<std::mutex> lock(encoder_mutex_);
                    ++encoder_state_.consecutive_failures;
                    encoder_state_.last_error =
                        "编码器角度跳变 " + std::to_string(delta * 180.0 / kPi) +
                        "° 超过单帧上限 " + std::to_string(max_step * 180.0 / kPi) +
                        "°，按坏帧丢弃";
                    tick += period;
                    if (tick < Clock::now())
                        tick = Clock::now() + period;
                    std::this_thread::sleep_until(tick);
                    continue;
                }
                unwrapped += delta;
                previous_wrapped = wrapped;
                previous_stamp = sample.stamp;

                angle_history_head = (angle_history_head + 1) % kVelocityHistory;
                angle_history[angle_history_head] = unwrapped;
                stamp_history[angle_history_head] = sample.stamp;
                if (angle_history_count < kVelocityHistory)
                    ++angle_history_count;

                if (dt > 1e-3 && angle_history_count == kVelocityHistory) {
                    const int oldest_index =
                        (angle_history_head + kVelocityHistory - kVelocityBaselineFrames) %
                        kVelocityHistory;
                    const double baseline_delta =
                        params_.encoder_direction *
                        (unwrapped - angle_history[oldest_index]);
                    const double baseline_dt =
                        std::chrono::duration<double>(sample.stamp -
                                                      stamp_history[oldest_index])
                            .count();
                    if (baseline_dt > 1e-4) {
                        const double raw_velocity = baseline_delta / baseline_dt;
                        const bool first_sample = (raw_velocity_count == 0);
                        double denoised = raw_velocity;
                        if (raw_velocity_count >= 2)
                            denoised =
                                median3(raw_velocity_prev2, raw_velocity_prev1, raw_velocity);
                        raw_velocity_prev2 = raw_velocity_prev1;
                        raw_velocity_prev1 = raw_velocity;
                        if (raw_velocity_count < 2)
                            ++raw_velocity_count;
                        // IIR 的时间步长必须是「滤波器更新间隔」（每帧 dt），
                        // 不是 baseline_dt —— 否则跨帧差分时等效截止频率会漂。
                        filtered_velocity =
                            first_sample
                                ? denoised
                                : filtered_velocity + lowPassAlphaFor(dt,
                                                                      params_
                                                                          .velocity_filter_cutoff_hz) *
                                                          (denoised - filtered_velocity);
                        have_velocity = true;
                    }
                }
            }
            {
                std::lock_guard<std::mutex> lock(encoder_mutex_);
                encoder_state_.valid = true;
                encoder_state_.error = sample.error;
                encoder_state_.angle_rad = params_.encoder_direction * unwrapped;
                encoder_state_.raw_angle_deg = sample.angle_deg;
                encoder_state_.status = sample.status;
                encoder_state_.stamp = sample.stamp;
                encoder_state_.consecutive_failures = 0;
                encoder_state_.consecutive_errors = 0;
                encoder_state_.last_error.clear();
                if (have_velocity)
                    encoder_state_.velocity_rad_s = filtered_velocity;
            }
        } else {
            std::lock_guard<std::mutex> lock(encoder_mutex_);
            ++encoder_state_.consecutive_failures;
            encoder_state_.last_error =
                sent ? encoder_->lastError() : "发送读取请求失败：" + encoder_->lastError();
        }

        tick += period;
        if (tick < Clock::now())
            tick = Clock::now() + period;
        std::this_thread::sleep_until(tick);
    }
}

// ── 反馈解析 ──────────────────────────────────────────────────────────────

bool JointController::resolveFeedback(double loop_dt, JointFeedback* out) {
    taihu::MitFeedback motor{};
    Clock::time_point motor_stamp{};
    const bool have_motor = bus_.latestFeedback(params_.motor_id, &motor, &motor_stamp);
    const double motor_age =
        have_motor ? std::chrono::duration<double>(Clock::now() - motor_stamp).count() : 1e9;

    out->motor_position_rad = motor.position_rad;
    out->motor_velocity_rad_s = motor.speed_rad_s;
    out->motor_current_a = motor.current_a;
    out->motor_torque_nm = motor.torque_nm;
    out->motor_age_s = motor_age;

    if (isPJoint()) {
        const EncoderState e = encoderSnapshot();
        out->encoder_status = e.status;
        out->encoder_age_s =
            e.valid ? std::chrono::duration<double>(Clock::now() - e.stamp).count() : 1e9;
        out->valid = e.valid;
        out->position_rad = e.angle_rad;
        // P 关节速度由编码器线程完成差分 + 中值 + IIR，这里不再二次滤波。
        out->velocity_rad_s = e.velocity_rad_s;
        // 编码器状态还要回传给保护逻辑，由 step() 通过 encoderSnapshot() 直接读。
        (void)loop_dt;
        return true;
    }

    // Y 关节：电机端 -> 关节端。直驱，比值 1，只剩方向符号。
    out->valid = have_motor;
    out->position_rad = params_.joint_to_motor_sign * motor.position_rad;
    const double raw_joint_vel = params_.joint_to_motor_sign * motor.speed_rad_s;
    if (!velocity_filter_primed_) {
        // 首帧直接置原始值，避免从 0 起步造成 kd 突跳。
        filtered_joint_velocity_ = raw_joint_vel;
        velocity_filter_primed_ = true;
    } else {
        filtered_joint_velocity_ += lowPassAlpha(loop_dt) * (raw_joint_vel -
                                                             filtered_joint_velocity_);
    }
    out->velocity_rad_s = filtered_joint_velocity_;
    out->encoder_age_s = 0.0;
    return true;
}

// ── 反馈流建立 ──────────────────────────────────────────────────────────────

bool JointController::kickFeedbackStream() {
    // 位置/速度/kp/kd 全 0、力矩 0：驱动器收到后只回一帧状态，不产生任何出力。
    return bus_.sendMitTorque(params_.motor_id, 0.0);
}

bool JointController::awaitFirstFeedback(double timeout_s, JointFeedback* out,
                                         std::size_t* out_frames_sent) {
    const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                             std::chrono::duration<double>(timeout_s));
    std::size_t frames_sent = 0;
    bool got = false;
    while (Clock::now() < deadline && !stopped_.load()) {
        // 驱动器是纯请求-应答：不主动周期上报，只在收到 8 字节 MIT 指令后回一帧状态。
        // 所以「只读信箱不发帧」必然等不到数据，每拍必须补一帧零力矩指令。
        if (kickFeedbackStream()) ++frames_sent;
        resolveFeedback(1.0 / params_.control_hz, out);
        const bool position_ok = out->valid;
        const bool motor_ok = out->motor_age_s <= params_.motor_feedback_timeout_s;
        if (position_ok && motor_ok) {
            got = true;
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (out_frames_sent != nullptr) *out_frames_sent = frames_sent;
    return got;
}

bool JointController::warmUpFeedbackStream(std::string* out_error) {
    if (state_ == JointState::Faulted) {
        if (out_error)
            *out_error = "关节 " + params_.name + "：已故障，无法预热反馈流（" + fault_reason_ +
                         "）";
        return false;
    }
    JointFeedback feedback{};
    std::size_t frames_sent = 0;
    if (awaitFirstFeedback(params_.startup_timeout_s, &feedback, &frames_sent))
        return true;

    std::ostringstream msg;
    msg << "关节 " << params_.name << "：反馈流预热失败（补发 " << frames_sent
        << " 帧零力矩请求后仍无应答；电机反馈 age=" << feedback.motor_age_s * 1000.0 << " ms";
    if (isPJoint())
        msg << "；编码器 valid=" << (feedback.valid ? "true" : "false")
            << " age=" << feedback.encoder_age_s * 1000.0 << " ms";
    msg << "）";
    if (out_error)
        *out_error = msg.str();
    return false;
}

// ── 自检 / 解抱闸 / 对齐 ───────────────────────────────────────────────────

bool JointController::clearErrorsWithRetry(int attempts, uint32_t* out_bits,
                                           std::string* out_report) {
    auto hex = [](uint32_t value) {
        std::ostringstream oss;
        oss << "0x" << std::hex << std::uppercase << value << std::dec;
        return oss.str();
    };

    std::ostringstream report;
    if (attempts < 1)
        attempts = 1;

    uint32_t residual = 0;
    // 首次读取也重试：驱动器刚上电时对 0x0A 可能还没准备好应答，
    // 一次超时就判「读不到」会把「上电慢」误报成「驱动器坏了」。
    bool readable = false;
    for (int i = 1; i <= attempts; ++i) {
        if (bus_.readErrorBits(params_.motor_id, &residual)) {
            readable = true;
            if (i > 1)
                report << "  第 " << i << " 次读 0x0A 才成功（前 "
                       << (i - 1) << " 次超时，驱动器应答偏慢）\n";
            break;
        }
        report << "  读 0x0A 超时（第 " << i << "/" << attempts << " 次）\n";
        if (i < attempts)
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (!readable) {
        if (out_report)
            *out_report = report.str();
        if (out_bits)
            *out_bits = 0xFFFFFFFFu;
        return false;
    }

    report << "  清错前 0x0A            ：" << hex(residual) << "（" << decodeErrorBits(residual)
           << "）\n";
    if (residual == 0) {
        report << "  无需清除（错误位已为 0）\n";
        if (out_report)
            *out_report = report.str();
        if (out_bits)
            *out_bits = 0;
        return true;
    }

    // 0x0B 无应答，所以「发出去」不等于「清掉了」。唯一可信的判据是重读 0x0A。
    // 留 100 ms 给驱动器处理：0x0B 与紧随其后的 0x0A 之间不给间隔，
    // 有可能读到清除前的旧值而误判成「清不掉」。
    for (int i = 1; i <= attempts; ++i) {
        const bool sent = bus_.clearErrorBits(params_.motor_id);
        std::this_thread::sleep_for(std::chrono::milliseconds(100));

        uint32_t after = 0;
        if (!bus_.readErrorBits(params_.motor_id, &after)) {
            report << "  第 " << i << " 次清错         ：0x0B " << (sent ? "已发" : "发送失败")
                   << " → 重读 0x0A 超时\n";
            continue;
        }
        report << "  第 " << i << " 次清错         ：0x0B " << (sent ? "已发" : "发送失败")
               << " → 重读 0x0A = " << hex(after) << "（" << decodeErrorBits(after) << "）\n";
        residual = after;
        if (after == 0) {
            report << "  ✔ 错误位已清空\n";
            if (out_report)
                *out_report = report.str();
            if (out_bits)
                *out_bits = 0;
            return true;
        }
    }

    report << "  ✗ " << attempts << " 次清错后仍残留 " << hex(residual) << "（"
           << decodeErrorBits(residual) << "）→ 属活动故障\n";
    if (out_report)
        *out_report = report.str();
    if (out_bits)
        *out_bits = residual;
    return false;
}

bool JointController::selfCheck(double start_position_rad, bool zero_encoder,
                                bool enable_probe, std::string* out_error) {
    auto fail = [&](const std::string& message) {
        stop(message);
        shutdown();
        if (out_error)
            *out_error = message;
        return false;
    };

    (void)start_position_rad; // 对齐校验必须在 energize() 之后做，此刻角度还未确定
    state_ = JointState::Preparing;

    // ⓪ 0x0B 清错 + 0x0A 复核。
    //    必须排在 ① 之前：0x0A 是锁存的，驱动器把上电自检期间遇到的欠压/过压一直记着
    //    并闭锁输出级。此时 0x71 照常写得进、0x0A 照常读得出，但驱动器就是不出力
    //    —— 现场表现成「命令 −3.57 Nm、电流 −0.002 A、零位移、无抱闸声」。
    //    清不掉就当场判死，不拖到走轨迹时靠「零位移」去猜。
    {
        uint32_t residual = 0;
        clear_report_.clear();
        clear_residual_ = 0;
        const bool cleared = clearErrorsWithRetry(3, &residual, &clear_report_);
        if (!cleared) {
            std::ostringstream msg;
            msg << "关节 " << params_.name << "：开机自检第 ⓪ 步（清错）失败。\n"
                << clear_report_;
            if (residual == 0xFFFFFFFFu) {
                msg << "  → 0x0A 读不回来：驱动器可能未供电、不在总线上，或 ID 不是 "
                    << params_.motor_id << "。读不到错误状态就无从判断能否使能。\n";
            } else {
                // 按 docs/腿臂状态反馈与状态码说明.md 的分类给出处置建议：
                //   可恢复位清不掉 ⇒ 0x0B 这条通道本身有问题（帧格式/ID），程序层面就得修；
                //   需人工位清不掉 ⇒ 物理原因还在，程序只能提醒，替不了人。
                const uint32_t recoverable = residual & kRecoverableErrorBits;
                const uint32_t needs_human = residual & kNeedsHumanErrorBits;
                const uint32_t unknown =
                    residual & ~(kRecoverableErrorBits | kNeedsHumanErrorBits);
                msg << "  → 残留 0x" << std::hex << std::uppercase << residual << std::dec
                    << "（" << decodeErrorBits(residual) << "）\n";
                if (recoverable != 0)
                    msg << "     · 含可恢复位 0x" << std::hex << std::uppercase << recoverable
                        << std::dec << "：0x0B 清不掉说明清错通道本身有问题（帧格式/ID/"
                           "总线），不要强行使能。\n";
                if (needs_human != 0)
                    msg << "     · 含需人工位 0x" << std::hex << std::uppercase << needs_human
                        << std::dec << "：请先排除物理原因（供电跌落/过流/过温/"
                           "编码器线束/驱动芯片）。\n";
                if (unknown != 0)
                    msg << "     · 含未定义位 0x" << std::hex << std::uppercase << unknown
                        << std::dec << "：协议文档未定义，按故障处理。\n";
                msg << "     错误位是**锁存**的：原因消失后仍为 1，必须 0x0B 清一次才归零；"
                       "但清完 100 ms 内又回到 1，就说明原因还在。\n";
            }
            return fail(msg.str());
        }
        clear_residual_ = residual; // 清错成功 ⇒ 必为 0；非 0 的路径上面已经判死返回了
    }

    // ① 0x71=0 写入并读回复核（PT/MIT 帧格式）。
    if (!bus_.setMitMode(params_.motor_id))
        return fail("关节 " + params_.name +
                    "：写入 0x71=0（PT/MIT）后读回不一致，拒绝运动");

    // ② P 关节：打开编码器串口、可选标零、启动采集线程。
    if (isPJoint()) {
        std::string encoder_error;
        if (!startEncoder(&encoder_error, zero_encoder))
            return fail("关节 " + params_.name + "：" + encoder_error);
    }

    // ③ 等首个有效反馈帧。MitFeedback 默认 position=0，
    //    直接进控制环会算出错误的跟踪误差而立刻触发保护。
    //    ★ 驱动器是纯请求-应答，不主动周期上报：必须每拍补发一帧零力矩 MIT 指令
    //      才能拿到反馈帧。此时驱动器去使能 + 抱闸锁死，该帧不出力。
    JointFeedback feedback{};
    std::size_t frames_sent = 0;
    const bool got_feedback =
        awaitFirstFeedback(params_.startup_timeout_s, &feedback, &frames_sent);
    if (!got_feedback) {
        std::ostringstream msg;
        msg << "关节 " << params_.name << "：等待首个有效反馈帧超时（"
            << params_.startup_timeout_s << " s）";
        msg << "；期间已发送 " << frames_sent << " 帧零力矩请求，收到 0 帧有效反馈";
        if (isPJoint())
            msg << "；编码器 valid=" << (feedback.valid ? "true" : "false")
                << " age=" << feedback.encoder_age_s * 1000.0 << " ms";
        msg << "；电机反馈 age=" << feedback.motor_age_s * 1000.0 << " ms";
        if (frames_sent == 0)
            msg << "（一帧都没发出去：CAN 口可能未 up 或 socket 未打开）";
        else
            msg << "（字节已发出但驱动器无应答：查电机供电、ID 是否为 "
                << params_.motor_id << "、总线波特率）";
        return fail(msg.str());
    }

    // ④ 通道自检（解抱闸前）。此时驱动器应当处于去使能状态，这个窗口就是基线。
    //     与原 demo 一致，这一轮**只做诊断、不判失败**：它唯一的作用是把
    //     「解抱闸前就不出力」和「解抱闸之后才不出力」两种情况区分开，
    //     好在 energize() 失败时给出准确原因。
    ProbeResult probe_before{};
    if (enable_probe)
        probe_before = probeTorqueChannel();
    probe_before_alive_ = probe_before.alive;

    // 阶段边界快照：主程序可以在人工确认期间打印这一份状态。
    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        feedback_snapshot_ = feedback;
    }
    state_ = JointState::SelfChecked;
    return true;
}

bool JointController::releaseBrake(std::string* out_error, bool skip_unlock) {
    auto fail = [&](const std::string& message) {
        stop(message);
        shutdown();
        if (out_error)
            *out_error = message;
        return false;
    };

    if (state_ != JointState::SelfChecked)
        return fail("关节 " + params_.name + "：当前状态 " + jointStateName(state_) +
                    "，不允许解抱闸。必须先通过 selfCheck()");
    if (brake_released_)
        return true;

    if (skip_unlock) {
        // 对照实验：不发 0x1C，只确认 8 字节帧仍是 PT/MIT 语义。
        // 若这一步之后驱动器能出力而正常路径不能，即可锁定 0x1C 为元凶。
        if (!bus_.setMitMode(params_.motor_id))
            return fail("关节 " + params_.name +
                        "：--skip-unlock 下写入 0x71=0 复核失败");
        brake_released_ = true;
        return true;
    }

    // 0x1C 写电流=0 是「松抱闸」，不是「给零力矩」——
    // 写完要立刻复核 0x71 仍是 0，否则后续力矩帧会被当成 PT 指令。
    // releaseBrake() 内部已做「重发 + 0x71 复核」，失败说明这一路收发确实不通。
    constexpr int kBrakeAttempts = 3;
    if (!bus_.releaseBrake(params_.motor_id, kBrakeAttempts))
        return fail("关节 " + params_.name + "：解抱闸失败（0x1C=0 重发 " +
                    std::to_string(kBrakeAttempts) + " 次，每次后 0x71=0 读回复核均未成功）。"
                    "驱动器可能未上电、未接总线，或该 ID 无节点应答");
    brake_released_ = true;
    return true;
}

bool JointController::planHoming(std::string* out_error) {
    auto fail = [&](const std::string& message) {
        stop(message);
        shutdown();
        if (out_error)
            *out_error = message;
        return false;
    };

    if (state_ != JointState::SelfChecked)
        return fail("关节 " + params_.name + "：当前状态 " + jointStateName(state_) +
                    "，不允许规划回 0 位");
    if (!brake_released_)
        return fail("关节 " + params_.name + "：抱闸未松开，不能回 0 位。请先调 releaseBrake()");

    // 取当前关节角作为轨迹起点。这里必须真的读到反馈：规划错起点等于规划错方向。
    // ★ 驱动器纯请求-应答：信箱里没有新鲜帧时，必须补发零力矩指令把反馈流踢起来再读。
    //   此刻抱闸已松开但驱动器仍未使能，零力矩帧不产生任何出力。
    JointFeedback feedback{};
    resolveFeedback(1.0 / params_.control_hz, &feedback);
    if (!feedback.valid || feedback.motor_age_s > params_.motor_feedback_timeout_s) {
        std::size_t frames_sent = 0;
        const bool got = awaitFirstFeedback(params_.startup_timeout_s, &feedback, &frames_sent);
        if (!got) {
            std::ostringstream msg;
            msg << "关节 " << params_.name << "：读不到有效位置反馈，无法规划回 0 位"
                << "（补发 " << frames_sent << " 帧零力矩请求后仍无应答";
            if (isPJoint())
                msg << "；编码器 valid=" << (feedback.valid ? "true" : "false")
                    << " age=" << feedback.encoder_age_s * 1000.0 << " ms";
            msg << "；电机反馈 age=" << feedback.motor_age_s * 1000.0 << " ms）";
            return fail(msg.str());
        }
    }

    const double min_rad = params_.joint_position_min_deg * kPi / 180.0;
    const double max_rad = params_.joint_position_max_deg * kPi / 180.0;
    const double margin_rad = params_.homing_position_margin_deg * kPi / 180.0;

    // 用户要求：当前角已在限位外就拒绝回 0，报错停机，由人工把腿摆回范围内再重来。
    // 半度死区是为了让「正好停在限位上」不被编码器噪声判成越界。
    constexpr double kEdgeEpsilonRad = 0.5 * kPi / 180.0;
    if (feedback.position_rad < min_rad - margin_rad - kEdgeEpsilonRad ||
        feedback.position_rad > max_rad + margin_rad + kEdgeEpsilonRad) {
        std::ostringstream msg;
        msg << "关节 " << params_.name << " 当前位置 "
            << feedback.position_rad * 180.0 / kPi << "° 已超出许可区间 ["
            << params_.joint_position_min_deg << ", " << params_.joint_position_max_deg
            << "]°（含 " << params_.homing_position_margin_deg
            << "° 贴边余量），拒绝回 0 位。请人工把该关节摆回范围内后重新运行。";
        return fail(msg.str());
    }
    if (0.0 < min_rad || 0.0 > max_rad)
        return fail("关节 " + params_.name + "：0 位不在许可区间 [" +
                    std::to_string(params_.joint_position_min_deg) + ", " +
                    std::to_string(params_.joint_position_max_deg) +
                    "]° 内，回 0 必然越界，请先修正参数文档");

    const double travel_rad = std::abs(feedback.position_rad);
    const double v_max_rad_s = params_.homing_velocity_deg_per_s * kPi / 180.0;
    // 五次多项式的峰值速度是平均速度的 1.875 倍（max s'(u) = 1.875），
    // 所以 T 要按 1.875·|q0|/T ≤ v_max 反解，否则峰值会超速。
    double duration_s = 1.875 * travel_rad / v_max_rad_s;
    if (duration_s < params_.homing_min_duration_s)
        duration_s = params_.homing_min_duration_s;
    if (duration_s > params_.homing_max_duration_s)
        return fail("关节 " + params_.name + "：回 0 位预计耗时 " +
                    std::to_string(duration_s) + " s 超过上限 " +
                    std::to_string(params_.homing_max_duration_s) +
                    " s。请提高 homing_velocity_deg_per_s 或核对当前位置是否异常");

    homing_start_rad_ = feedback.position_rad;
    homing_duration_s_ = duration_s;
    homing_planned_ = true;
    homed_ = false;

    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        feedback_snapshot_ = feedback;
    }
    return true;
}

bool JointController::homingStep(double elapsed_s, double loop_dt, JointFeedback* feedback,
                                 JointTelemetry* telemetry) {
    if (feedback)
        *feedback = JointFeedback{};
    if (telemetry)
        *telemetry = JointTelemetry{};

    if (state_ != JointState::SelfChecked)
        return false;
    if (!homing_planned_)
        return false;

    const double duration_s = homing_duration_s_ > 0.0 ? homing_duration_s_ : 1e-9;
    double u = elapsed_s / duration_s;
    if (u < 0.0)
        u = 0.0;
    if (u > 1.0)
        u = 1.0;

    // q(u) = q0·(1−s(u))：全程在 q0 与 0 之间单调收敛，不会绕整周也不会越界。
    const double s = quinticS(u);
    const double target_rad = homing_start_rad_ * (1.0 - s);
    const double velocity_rad_s = -homing_start_rad_ * quinticDS(u) / duration_s;

    JointTarget target;
    target.position_rad = target_rad;
    target.velocity_rad_s = velocity_rad_s;

    const bool ok = torqueStep(target, loop_dt, params_.homing_tracking_error_deg,
                               params_.homing_position_margin_deg, feedback, telemetry);
    if (!ok)
        return false;

    // 到位判定：走完整段轨迹且残余误差已在容差内。
    if (u >= 1.0 && feedback && feedback->valid &&
        std::abs(feedback->position_rad) <= params_.homing_tolerance_deg * kPi / 180.0) {
        homed_ = true;
    }
    return true;
}

bool JointController::energize(double start_position_rad, bool enable_probe,
                               std::string* out_error) {
    auto fail = [&](const std::string& message) {
        stop(message);
        shutdown();
        if (out_error)
            *out_error = message;
        return false;
    };

    // 只有自检通过、已解抱闸、已回 0 位的关节才能上电。
    // 允许从 Preparing 进入是为了兼容 prepare() 这条「连续执行」的便利入口。
    if (state_ != JointState::SelfChecked && state_ != JointState::Preparing)
        return fail("关节 " + params_.name + "：当前状态 " + jointStateName(state_) +
                    "，不允许上电。必须先通过 selfCheck()");
    if (!brake_released_)
        return fail("关节 " + params_.name + "：抱闸未松开，不允许上电。请先调 releaseBrake()");

    state_ = JointState::Preparing;

    // ⑤ 解抱闸后到此刻之间可能有别的程序改过模式，再复核一次。
    //     力矩帧必须在 0x71=0 的 MIT 模式下才被解释成力矩。
    if (!bus_.setMitMode(params_.motor_id))
        return fail("关节 " + params_.name + "：上电前写入 0x71=0 复核失败");

    // ⑥ 通道自检（解抱闸后）。这是判断「驱动器能否出力」的唯一可靠依据：
    //     「读 0x71 回读」只证明命令被接收，不能证明输出级在工作。
    if (enable_probe) {
        const ProbeResult probe_after = probeTorqueChannel();
        if (!probe_after.alive) {
            std::ostringstream msg;
            msg << "关节 " << params_.name << "：驱动器不出力。MIT 力矩帧 "
                << params_.probe_motor_torque_nm << " Nm 未产生可分辨的电流增量"
                << "（基线 " << probe_after.base_mean_a << " A → 探针 "
                << probe_after.probe_mean_a << " A，Δ=" << probe_after.delta_a
                << " A，门限 " << probe_after.threshold_a << " A，预期约 "
                << probe_after.expected_a << " A）。"
                << (probe_before_alive_
                        ? "解抱闸前同一力矩有电流、解抱闸后没有，说明 0x1C 电流=0 把驱动器"
                          "切出了力矩可控状态。"
                        : "解抱闸前后都无电流，请查母线电压、急停回路、抱闸是否卡死。");
            return fail(msg.str());
        }
    }

    // ⑦ 启动对齐校验：控制环第一拍的目标就是轨迹首点，且跟踪误差保护从第一拍
    //     立即生效。若此刻实际关节角与轨迹首点相差过大，就会被判成跟踪超差，
    //     表现为「一启动就抱闸」。提前核对并给出可读原因。
    JointFeedback feedback{};
    resolveFeedback(1.0 / params_.control_hz, &feedback);
    if (!feedback.valid)
        return fail("关节 " + params_.name + "：读不到有效位置反馈，无法对齐");

    const double align_error_deg =
        std::abs(feedback.position_rad - start_position_rad) * 180.0 / kPi;
    if (align_error_deg > params_.startup_align_tolerance_deg) {
        std::ostringstream msg;
        msg << "关节 " << params_.name << " 启动对齐校验失败：当前 "
            << feedback.position_rad * 180.0 / kPi << "°，轨迹首点 "
            << start_position_rad * 180.0 / kPi << "°，偏差 " << align_error_deg
            << "° 超过容差 " << params_.startup_align_tolerance_deg
            << "°。请先把关节摆到轨迹首点位置（P 关节可重新标零）后再运行。";
        return fail(msg.str());
    }

    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        feedback_snapshot_ = feedback;
    }
    state_ = JointState::Ready;
    return true;
}

bool JointController::prepare(double start_position_rad, bool zero_encoder,
                              bool enable_probe, std::string* out_error) {
    if (!selfCheck(start_position_rad, zero_encoder, enable_probe, out_error))
        return false;
    if (!releaseBrake(out_error))
        return false;
    return energize(start_position_rad, enable_probe, out_error);
}

// ── 通道自检探针 ──────────────────────────────────────────────────────────

JointController::ProbeResult JointController::probeTorqueChannel() {
    ProbeResult result;
    result.expected_a =
        std::abs(params_.probe_motor_torque_nm) / (model_.gear_ratio * model_.kt_nm_per_a);

    auto collect = [&](double torque_nm, double* mean_a, double* std_a) {
        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / params_.control_hz));
        const auto deadline =
            Clock::now() + std::chrono::duration_cast<Clock::duration>(
                               std::chrono::duration<double>(params_.probe_window_s));
        double sum = 0.0;
        double sum_sq = 0.0;
        std::size_t count = 0;
        auto tick = Clock::now();
        Clock::time_point last_counted{};
        while (Clock::now() < deadline && !stopped_.load()) {
            // 探针力矩刻意不乘 safety_scale：它必须小于安全阈值才能做诊断。
            if (!bus_.sendMitTorque(params_.motor_id, torque_nm))
                break;
            taihu::MitFeedback feedback{};
            Clock::time_point stamp{};
            // 只统计「新到的」反馈帧。latestFeedback 是信箱语义，同一帧会被反复
            // 读出；若不去重，样本数虚高、标准差被压小，信噪比会偏离真实值。
            if (bus_.latestFeedback(params_.motor_id, &feedback, &stamp) && stamp != last_counted) {
                last_counted = stamp;
                sum += feedback.current_a;
                sum_sq += feedback.current_a * feedback.current_a;
                ++count;
            }
            tick += period;
            if (tick < Clock::now())
                tick = Clock::now() + period;
            std::this_thread::sleep_until(tick);
        }
        if (count == 0)
            return std::size_t{0};
        const double n = static_cast<double>(count);
        *mean_a = sum / n;
        const double var = std::max(0.0, sum_sq / n - (*mean_a) * (*mean_a));
        *std_a = std::sqrt(var);
        return count;
    };

    double base_mean = 0.0, base_std = 0.0, probe_mean = 0.0, probe_std = 0.0;
    const std::size_t base_count = collect(0.0, &base_mean, &base_std);
    const std::size_t probe_count =
        collect(params_.probe_motor_torque_nm, &probe_mean, &probe_std);
    if (base_count == 0 || probe_count == 0)
        return result;

    result.base_mean_a = base_mean;
    result.probe_mean_a = probe_mean;
    result.delta_a = probe_mean - base_mean;
    const double var_diff = base_std * base_std / static_cast<double>(base_count) +
                            probe_std * probe_std / static_cast<double>(probe_count);
    result.std_error_a = std::sqrt(std::max(0.0, var_diff));
    result.threshold_a = params_.probe_snr_threshold * result.std_error_a;
    result.snr = (result.std_error_a > 0.0) ? result.delta_a / result.std_error_a : 0.0;
    // 三重判据：超过噪声门限、方向与探针同号、且不低于预期值的 25%。
    result.alive = result.delta_a > result.threshold_a && result.delta_a > 0.0 &&
                   result.delta_a > 0.25 * result.expected_a;
    return result;
}

// ── 供电与故障诊断 ────────────────────────────────────────────────────────

namespace {

/// 0x0A 错误位 → 可读文本。表项来自 docs/腿臂状态反馈与状态码说明.md 附录 B。
std::string decodeErrorBits(uint32_t bits) {
    struct Entry {
        uint32_t mask;
        const char* name;
    };
    static const Entry kTable[] = {
        {0x00000001u, "内部软件错误"},
        {0x00000002u, "过压"},
        {0x00000004u, "欠压"},
        {0x00000010u, "启动错误"},
        {0x00000020u, "速度反馈错误"},
        {0x00000040u, "过流"},
        {0x00000080u, "软件错误"},
        {0x00010000u, "编码器通讯错误"},
        {0x00020000u, "电机温度过高"},
        {0x00040000u, "电路板温度过高"},
        {0x00080000u, "驱动芯片错误"},
    };
    std::string text;
    uint32_t covered = 0;
    for (const Entry& e : kTable) {
        if ((bits & e.mask) == 0)
            continue;
        covered |= e.mask;
        if (!text.empty())
            text += ", ";
        text += e.name;
    }
    const uint32_t unknown = bits & ~covered;
    if (unknown != 0) {
        char tail[48];
        std::snprintf(tail, sizeof(tail), "%s未定义位 0x%08X", text.empty() ? "" : ", ",
                      unknown);
        text += tail;
    }
    if (text.empty())
        text = "无";
    return text;
}

} // namespace

bool JointController::diagnosePowerAndFault(std::string* out_report) {
    std::ostringstream report;
    report << "── 关节 " << params_.name << " 供电/故障诊断 ──\n";

    // ① 母线电压与低压阈值。必须先于错误位：欠压会把 bit2 置起来，
    //    先读错误位就会把「电压不够」误报成「驱动器故障」。
    int32_t bus_v = 0;
    int32_t low_v = 0;
    const bool has_voltage = bus_.readBusVoltage(params_.motor_id, &bus_v);
    const bool has_threshold = bus_.readLowVoltageThreshold(params_.motor_id, &low_v);
    bool undervoltage = false;
    if (has_voltage) {
        report << "  母线电压 (0x14)      ：" << bus_v << " V";
        if (has_threshold) {
            report << "（低压阈值 (0x8C) = " << low_v << " V）";
            if (bus_v < low_v) {
                report << " → ★ 低于阈值，驱动器会闭锁输出级";
                undervoltage = true;
            } else {
                report << " → 高于阈值，余量 " << (bus_v - low_v) << " V";
            }
        } else {
            report << "（0x8C 读取失败，无法判断是否活动欠压）";
        }
        report << "\n";
    } else {
        report << "  母线电压 (0x14)      ：读取失败（驱动器可能未供电）\n";
    }

    // ② 错误位。0x0A 是**锁存**的：原因消失后位仍为 1，必须 0x0B 才清得掉。
    //    清错动作已经在 selfCheck() 的 ⓪ 步做过一轮（并复核过），这里只读、不再发 0x0B：
    //      · 避免对同一 ID 在一条流程里连发两条无应答写命令，两边的结论互相打架；
    //      · 这里残留的就是「清不掉」的位，归 selfCheck() 判死，本函数只负责报出来。
    uint32_t bits = 0;
    if (!bus_.readErrorBits(params_.motor_id, &bits)) {
        report << "  错误状态 (0x0A)      ：读取失败\n";
        if (out_report)
            *out_report = report.str();
        return !undervoltage;
    }
    report << "  错误状态 (0x0A)      ：0x" << std::hex << std::uppercase << bits
           << std::nouppercase << std::dec << "（" << decodeErrorBits(bits) << "）\n";

    // 本阶段只读不改，但「只读」不等于「不看」：清错那一刻还没有、现在冒出来的位，
    // 说明故障是在自检与解抱闸之间**新发生**的（最典型：开编码器串口时把它碰掉了，
    // 或者驱动器在去使能窗口里自己又报了过流/过温）。这种必须判失败，
    // 否则就会带着新故障去解抱闸，然后在走轨迹时表现为「电流恒为零、零位移」。
    const uint32_t new_bits = bits & ~clear_residual_;
    const bool has_new_fault = new_bits != 0;

    if (undervoltage)
        report << "  结论：活动欠压，驱动器已闭锁输出级 —— 此时命令照常写入、反馈照常"
                  "回读、电流恒为零。请先修正供电。\n";
    else if (has_new_fault)
        report << "  结论：★ 清错之后新出现错误位 0x" << std::hex << std::uppercase << new_bits
               << std::nouppercase << std::dec << "（" << decodeErrorBits(new_bits)
               << "）—— 故障发生在自检与解抱闸之间，拒绝继续。\n";
    else if (bits != 0)
        report << "  结论：残留错误位见上。锁存位由 selfCheck() ⓪ 步清除并复核，"
                  "本阶段只读不写；若 [1/4] 已报「清错失败」，按那份报告排查。\n";
    else
        report << "  结论：供电与错误位均正常，若仍不出力则问题在使能/抱闸/机械侧。\n";

    if (out_report)
        *out_report = report.str();
    return !undervoltage && !has_new_fault;
}

// ── 闭环单拍 ──────────────────────────────────────────────────────────────

bool JointController::step(const JointTarget& target, double loop_dt,
                           JointFeedback* feedback, JointTelemetry* telemetry) {
    if (feedback)
        *feedback = JointFeedback{};
    if (telemetry)
        *telemetry = JointTelemetry{};

    if (state_ != JointState::Running)
        return false;

    return torqueStep(target, loop_dt, params_.max_tracking_error_deg, 0.0, feedback, telemetry);
}

// 单拍力矩闭环的实体。step() 与 homingStep() 共用，保证两条路径的保护逻辑
// 完全一致，只有「跟踪误差门限」和「位置区间余量」两个参数不同。
bool JointController::torqueStep(const JointTarget& target, double loop_dt,
                                 double tracking_error_limit_deg, double position_margin_deg,
                                 JointFeedback* feedback, JointTelemetry* telemetry) {
    JointFeedback fb{};
    resolveFeedback(loop_dt, &fb);
    const double tracking_error = target.position_rad - fb.position_rad;

    // ── 保护（顺序与 demo 一致：反馈/跟踪/限位 → 力矩 → 发送 → 反馈门限）──
    auto fault = [&](const std::string& reason) {
        stop(reason);
        return false;
    };

    if (isPJoint()) {
        const EncoderState e = encoderSnapshot();
        if (!e.valid)
            return fault("关节 " + params_.name + "：从未收到有效编码器样点");
        if (fb.encoder_age_s > params_.feedback_timeout_s)
            return fault("关节 " + params_.name + "：编码器样点过旧，年龄 " +
                         std::to_string(fb.encoder_age_s * 1000.0) + " ms 超过阈值 " +
                         std::to_string(params_.feedback_timeout_s * 1000.0) + " ms");
        if (e.consecutive_errors >= params_.max_consecutive_encoder_errors)
            return fault("关节 " + params_.name + "：编码器连续错误 " +
                         std::to_string(e.consecutive_errors) + " 帧");
    }
    if (fb.motor_age_s > params_.motor_feedback_timeout_s)
        return fault("关节 " + params_.name + "：电机反馈超时，年龄 " +
                     std::to_string(fb.motor_age_s * 1000.0) + " ms");

    if (!fb.valid)
        return fault("关节 " + params_.name + "：位置反馈无效");

    if (std::abs(tracking_error) > tracking_error_limit_deg * kPi / 180.0)
        return fault("关节 " + params_.name + "：跟踪误差 " +
                     std::to_string(std::abs(tracking_error) * 180.0 / kPi) + "° 超过 " +
                     std::to_string(tracking_error_limit_deg) + "°");

    const double margin_rad = position_margin_deg * kPi / 180.0;
    if (fb.position_rad < params_.joint_position_min_deg * kPi / 180.0 - margin_rad ||
        fb.position_rad > params_.joint_position_max_deg * kPi / 180.0 + margin_rad)
        return fault("关节 " + params_.name + "：位置 " +
                     std::to_string(fb.position_rad * 180.0 / kPi) + "° 超出许可区间");

    // ── 前馈 + PD（关节端）──
    const double feedforward_joint =
        feedforwardTorque(target.position_rad, target.velocity_rad_s, tracking_error) +
        params_.feedforward_joint_nm;
    const double raw_joint_torque =
        params_.kp_joint * tracking_error +
        params_.kd_joint * (target.velocity_rad_s - fb.velocity_rad_s) + feedforward_joint;

    // 关节端 -> 电机端：除以锥齿轮比，再乘方向符号（虚功原理）。
    // P 关节的 joint_to_motor_sign 在 JSON 里配成 +1.0，与原 P1 demo 数值恒等。
    const double raw_motor_torque =
        params_.joint_to_motor_sign * raw_joint_torque / params_.motor_output_per_joint;
    if (!std::isfinite(raw_motor_torque))
        return fault("关节 " + params_.name + "：外环力矩非有限值");

    const double safe_motor_torque = raw_motor_torque * params_.safety_scale;
    const double safe_joint_torque = params_.joint_to_motor_sign * safe_motor_torque *
                                    params_.motor_output_per_joint;

    // 发送侧力矩钳位必须先于反馈侧门限生效，否则钳位形同虚设。
    if (std::abs(safe_motor_torque) > params_.max_command_motor_torque_nm) {
        return fault("关节 " + params_.name + "：力矩 " +
                     std::to_string(safe_motor_torque) + " Nm 超过发送上限 ±" +
                     std::to_string(params_.max_command_motor_torque_nm) + " Nm");
    }

    if (!bus_.sendMitTorque(params_.motor_id, safe_motor_torque))
        return fault("关节 " + params_.name + "：MIT 力矩帧发送失败");

    if (std::abs(fb.motor_current_a) > params_.max_feedback_current_a ||
        std::abs(fb.motor_torque_nm) > params_.max_feedback_motor_torque_nm ||
        std::abs(fb.motor_velocity_rad_s) > params_.max_feedback_motor_speed_rad_s) {
        return fault("关节 " + params_.name + "：电机反馈超限 current=" +
                     std::to_string(fb.motor_current_a) + " A torque=" +
                     std::to_string(fb.motor_torque_nm) + " Nm speed=" +
                     std::to_string(fb.motor_velocity_rad_s) + " rad/s");
    }

    // ── 未使能判别：「命令满力矩但电流恒为零」──
    // 阈值按电机量程缩放：5060 ±13.2 Nm 用 0.5/2.0 A，3040 ±3.3 Nm 用 0.12/0.5 A。
    const bool is_p = isPJoint();
    const double tau_floor = is_p ? 0.5 : 0.12;
    const double current_floor = is_p ? 0.05 : 0.02;
    // 只要不满足「大力矩 + 零电流」就必须清零。旧实现只在 |力矩| > tau_reset
    // 时清零，于是「命令 0 力矩但电流也接近 0」的正常帧永远不会把计数归零，
    // 计数器只增不减，任何一次轻微超阈都会被累积成误报。
    if (std::abs(safe_motor_torque) > tau_floor &&
        std::abs(fb.motor_current_a) < current_floor) {
        ++unpowered_frames_;
    } else {
        unpowered_frames_ = 0;
    }
    if (unpowered_frames_ > static_cast<long long>(params_.control_hz * 0.5)) {
        return fault("关节 " + params_.name + "：疑似未使能（连续 " +
                     std::to_string(unpowered_frames_) + " 帧命令 " +
                     std::to_string(safe_motor_torque) + " Nm 但电流仅 " +
                     std::to_string(fb.motor_current_a) + " A）");
    }

    // ── 统计 ──
    if (!joint_range_initialized_) {
        joint_range_initialized_ = true;
        joint_min_rad_ = fb.position_rad;
        joint_max_rad_ = fb.position_rad;
    }
    joint_min_rad_ = std::min(joint_min_rad_, fb.position_rad);
    joint_max_rad_ = std::max(joint_max_rad_, fb.position_rad);
    tracking_err_max_rad_ = std::max(tracking_err_max_rad_, std::abs(tracking_error));
    peak_joint_torque_ = std::max(peak_joint_torque_, std::abs(raw_joint_torque));
    peak_motor_current_ = std::max(peak_motor_current_, std::abs(fb.motor_current_a));

    JointTelemetry tel{};
    tel.feedforward_joint_nm = feedforward_joint;
    tel.raw_joint_torque_nm = raw_joint_torque;
    tel.safe_joint_torque_nm = safe_joint_torque;
    tel.raw_motor_torque_nm = raw_motor_torque;
    tel.safe_motor_torque_nm = safe_motor_torque;
    tel.tracking_error_rad = tracking_error;

    {
        std::lock_guard<std::mutex> lock(snapshot_mutex_);
        feedback_snapshot_ = fb;
        telemetry_snapshot_ = tel;
    }
    if (feedback)
        *feedback = fb;
    if (telemetry)
        *telemetry = tel;
    return true;
}

// ── 停机 ──────────────────────────────────────────────────────────────────

void JointController::stop(const std::string& reason) {
    if (state_ == JointState::Faulted)
        return;
    state_ = JointState::Faulted;
    fault_reason_ = reason;
    stopped_.store(true);
    if (bus_.opened())
        bus_.sendStop(params_.motor_id);
}

void JointController::shutdown() {
    if (shutdown_done_.exchange(true))
        return;
    stopped_.store(true);
    if (state_ == JointState::Running || state_ == JointState::Ready ||
        state_ == JointState::SelfChecked)
        state_ = JointState::Faulted;
    stopEncoder();
    // 总线没开就不发帧。这条路径对应「构造后未 prepare 直接销毁」的离线场景，
    // 硬发只会打出一串误导性的「请使用现场急停」。
    if (bus_.opened())
        bus_.sendStop(params_.motor_id);
    encoder_.reset();
    // 共享模式下串口由 SharedRs485Port 的持有者负责关闭，这里绝不能碰。
    if (!shared_port_)
        port_.reset();
}

} // namespace legs_single