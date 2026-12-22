#include "taihu/motor_controller.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <csignal>
#include <fstream>
#include <iomanip>
#include <stdexcept>
#include <thread>

namespace taihu {

namespace {

// —— 5 字节请求-应答模式的功能码（依据《电机协议_双编_Can版本_20250623.xlsx》）——
constexpr uint8_t kCmdStop         = 0x02; // 停止（1 字节）
constexpr uint8_t kCmdClearError   = 0x0B; // 清除错误（1 字节）
constexpr uint8_t kCmdSaveParams   = 0x0E; // 保存参数（1 字节）
constexpr uint8_t kCmdResetFactory = 0x0F; // 恢复出厂设置（1 字节）
constexpr uint8_t kCmdSetCurrent   = 0x1C; // 设置目标电流
constexpr uint8_t kCmdSetVelocity  = 0x1D; // 设置目标速度
constexpr uint8_t kCmdSetPosition  = 0x1E; // 设置目标位置
constexpr uint8_t kCmdEightByteMode = 0x71; // 8 字节控制帧模式选择
constexpr uint8_t kCmdSetVelKp     = 0x29; // 速度环 KP
constexpr uint8_t kCmdSetVelKi     = 0x2A; // 速度环 KI
constexpr uint8_t kCmdSetPosKp     = 0x2B; // 位置环 KP
constexpr uint8_t kCmdSetPosKd     = 0x2D; // 位置环 KD
constexpr uint8_t kCmdSetCanId     = 0x2E; // 设置 CAN ID
constexpr uint8_t kCmdSetVelKd     = 0x33; // 速度环 KD
constexpr uint8_t kCmdSetZeroPos   = 0x50; // 编码器归零
constexpr uint8_t kCmdSetPosOffset = 0x53; // 位置偏移值
constexpr uint8_t kCmdGetPosOffset = 0x54; // 读位置偏移值
constexpr uint8_t kCmdGetCurrent   = 0x04; // 读电流
constexpr uint8_t kCmdGetVelocity  = 0x06; // 读速度
constexpr uint8_t kCmdGetPosition  = 0x08; // 读位置
constexpr uint8_t kCmdGetError     = 0x0A; // 读错误状态
constexpr uint8_t kCmdGetBusVoltage = 0x14; // 读母线电压
constexpr uint8_t kCmdGetCurVelPos = 0x41; // 一次性读电流+速度+位置（8 字节回复）
constexpr uint8_t kCmdSetLowVoltage = 0x89; // 设置低压阈值
constexpr uint8_t kCmdGetLowVoltage = 0x8C; // 读低压阈值

/// 单次读命令的总超时：帧间 200 ms，最多累计到 1 s。
constexpr int kPerFrameTimeoutMs = 200;
constexpr int kReadTotalTimeoutMs = 1000;

/// 判定「MIT 反馈帧」时 data[0] 的上界，取值与 CanBus::kMaxMitErrorByte 一致：
/// 协议里 data[0] = error_code + 1，已定义的错误位只到 0x0D，取 0x10 留余量。
/// 写命令应答的 data[0] 都是命令码（0x02/0x0A/0x0B/0x14/0x71 ...），全部 > 0x10。
constexpr uint8_t kMaxMitErrorByte = 0x10;

/// 进主循环前给反馈流预热的最长等待时间。
constexpr double kWarmupTimeoutS = 0.5;

using Clock = std::chrono::steady_clock;

volatile std::sig_atomic_t g_stop_requested = 0;

void onSignal(int) { g_stop_requested = 1; }

// —— MIT 指令量程校验（超出协议范围直接抛异常，不静默截断）——
bool isFinite(double v) { return std::isfinite(v); }

void checkCommand(const MitModel& model, double kp, double kd,
                  double position, double velocity, double torque) {
    if (!isFinite(kp) || !isFinite(kd) || !isFinite(position) ||
        !isFinite(velocity) || !isFinite(torque)) {
        throw std::runtime_error("MIT 指令包含非有限数值");
    }
    if (kp < 0.0 || kp > 1000.0 || kd < 0.0 || kd > 30.0 ||
        std::fabs(position) > 12.5 || std::fabs(velocity) > 18.0 ||
        torque < model.torque_min_nm || torque > model.torque_max_nm) {
        throw std::runtime_error("单关节 MIT 指令超出协议量程");
    }
}

/// 读回 0x71 的当前值（0 = PT/力位混合，1 = 轮廓位置）。
bool readMitMode(CanInterface& can, uint32_t can_id, uint32_t& mode) {
    can.drain();
    CanFrame request{};
    request.id = can_id;
    request.dlc = 1;
    request.data[0] = kCmdEightByteMode;
    if (!can.send(request)) return false;
    const auto deadline = Clock::now() + std::chrono::milliseconds(500);
    while (Clock::now() < deadline) {
        CanFrame frame{};
        if (!can.receive(frame, 20)) continue;
        if (frame.id != can_id || frame.is_extended) continue;
        if (frame.dlc != 5 || frame.data[0] != kCmdEightByteMode) continue;
        mode = static_cast<uint32_t>(frame.data[1]) |
               (static_cast<uint32_t>(frame.data[2]) << 8) |
               (static_cast<uint32_t>(frame.data[3]) << 16) |
               (static_cast<uint32_t>(frame.data[4]) << 24);
        return true;
    }
    return false;
}

/// 写入 0x71=0（PT/力位混合）并回读确认。
bool setMitMode(CanInterface& can, uint32_t can_id) {
    can.drain();
    CanFrame request{};
    request.id = can_id;
    request.dlc = 5;
    request.data[0] = kCmdEightByteMode;
    request.data[1] = 0;
    request.data[2] = 0;
    request.data[3] = 0;
    request.data[4] = 0;
    if (!can.send(request)) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
    uint32_t mode = 1;
    return readMitMode(can, can_id, mode) && mode == 0;
}

/// 收帧诊断计数，超时报错时用来区分「一帧没来」和「来了但没过过滤」。
struct FeedbackStats {
    unsigned consumed = 0;     ///< 从 socket 取走的帧总数（含其它 CAN ID）
    unsigned id_matched = 0;   ///< CAN ID 与本电机一致的标准帧数
    unsigned accepted = 0;     ///< 成功解析成反馈帧的数量
};

/// 非阻塞收走总线上所有 8 字节 MIT 反馈帧，取最后一帧有效值。
///
/// 帧判定与 CanBus::receiveLoop() 保持一致：data[0] = error_code + 1，
/// 已定义的错误位只到 0x0D，故上界取 kMaxMitErrorByte。带故障码的反馈帧
/// 仍然算「收到了反馈」，否则电机上电带锁存故障时会被整帧丢弃，
/// 表现为「反馈超时」这一误导性报错（真正原因得靠 error_code 才能看出来）。
bool receiveFeedback(CanInterface& can, uint32_t can_id, const MitModel& model,
                     MitFeedback& feedback, Clock::time_point& stamp,
                     FeedbackStats* stats = nullptr) {
    bool received = false;
    for (int i = 0; i < 64; ++i) {
        CanFrame frame{};
        if (!can.receive(frame, 0)) break;
        if (stats) ++stats->consumed;
        if (frame.id != can_id || frame.is_extended) continue;
        if (stats) ++stats->id_matched;
        if (frame.dlc != 8 || frame.data[0] > kMaxMitErrorByte) continue;
        MitFeedback parsed{};
        if (!unpackMitFeedback(model, frame, parsed)) continue;
        feedback = parsed;
        stamp = Clock::now();
        received = true;
        if (stats) ++stats->accepted;
    }
    return received;
}

/// 补发零力矩 MIT 帧，把驱动器的反馈流踢起来。
///
/// 驱动器是纯请求-应答的：不主动周期上报，只有收到 8 字节 MIT 指令后才回一帧状态。
/// 所以「只读信箱不发帧」永远等不到数据。kp/kd/位置/速度/力矩全填 0 的指令
/// 不会产生任何出力，纯粹用来触发一帧状态回复。
///
/// @return true = 预热期内收到了至少一帧反馈；false 时 detail 写入诊断原因。
bool warmupFeedbackStream(CanInterface& can, uint32_t motor_id, const MitModel& model,
                          double timeout_s, MitFeedback& feedback,
                          Clock::time_point& stamp, std::string* detail) {
    FeedbackStats stats;
    const auto deadline = Clock::now() + std::chrono::duration_cast<Clock::duration>(
                                             std::chrono::duration<double>(timeout_s));
    unsigned kick_sent = 0;
    while (!g_stop_requested && Clock::now() < deadline) {
        const CanFrame kick = packMitCommand(model, motor_id, 0.0, 0.0, 0.0, 0.0, 0.0);
        if (can.send(kick)) ++kick_sent;
        if (receiveFeedback(can, motor_id, model, feedback, stamp, &stats)) return true;
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (detail) {
        *detail = "启动预热 " + std::to_string(static_cast<int>(timeout_s * 1000.0)) +
                  " ms 内未收到任何反馈帧（已发 " + std::to_string(kick_sent) +
                  " 帧，取走 " + std::to_string(stats.consumed) +
                  " 帧，其中的 ID 匹配 " + std::to_string(stats.id_matched) +
                  " 帧）；请检查电机是否上电、CAN 接线与终端电阻";
    }
    return false;
}

}  // namespace

// ===========================================================================
// Config 静态预设
// ===========================================================================

MotorController::Config MotorController::Config::pJoint() {
    Config config;
    config.can_id = 2;
    config.gear_ratio = 81.0;
    config.motor_model = "5060";
    config.motor_output_per_joint = 2.0; // 外部 1:2 锥齿轮副
    return config;
}

MotorController::Config MotorController::Config::yJoint() {
    Config config;
    config.can_id = 1;
    config.gear_ratio = 101.0;
    config.motor_model = "3040";
    config.motor_output_per_joint = 1.0; // 电机输出端直连关节
    return config;
}

// ===========================================================================
// 构造 / 析构
// ===========================================================================

MotorController::MotorController(CanInterface& can, const Config& config)
    : config_(config),
      model_(mitModel(config.motor_model)),
      can_(&can),
      owns_can_(false),
      tx_id_(config.can_id),
      rx_id_(config.can_id),
      gear_ratio_(config.gear_ratio) {}

MotorController::MotorController(CanInterface& can, uint32_t tx_id, uint32_t rx_id)
    : model_(mitModel(config_.motor_model)),
      can_(&can),
      owns_can_(false),
      tx_id_(tx_id),
      rx_id_(rx_id),
      gear_ratio_(config_.gear_ratio) {
    config_.can_id = tx_id;
}

MotorController::MotorController(const Config& config)
    : config_(config),
      model_(mitModel(config.motor_model)),
      can_(&owned_can_),
      owns_can_(true),
      tx_id_(config.can_id),
      rx_id_(config.can_id),
      gear_ratio_(config.gear_ratio) {}

MotorController::~MotorController() {
    if (owns_can_ && can_open_) stop();
}

// ===========================================================================
// MIT / PT 力位混合模式
// ===========================================================================

MotorController::Trajectory MotorController::loadTrajectory(const std::string& path) const {
    if (config_.feedback_source != FeedbackSource::Motor) {
        throw std::runtime_error("关节端编码器反馈尚未接入单关节封装");
    }
    if (config_.motor_output_per_joint <= 0.0 || config_.command_scale <= 0.0 ||
        config_.command_scale > 1.0) {
        throw std::runtime_error("单关节配置的传动比或 command_scale 无效");
    }

    const double torque_per_amp = model_.gear_ratio * model_.kt_nm_per_a;
    auto trajectory = experiment::load(path, torque_per_amp);
    for (const auto& point : trajectory) {
        const double motor_position = point.pos * config_.motor_output_per_joint;
        const double motor_velocity = point.vel * config_.motor_output_per_joint;
        const double motor_torque = point.torque / config_.motor_output_per_joint;
        checkCommand(model_, point.kp, point.kd,
                     motor_position, motor_velocity, motor_torque);
    }
    return trajectory;
}

bool MotorController::runMitTrajectory(const Trajectory& trajectory,
                                      const std::string& log_path,
                                      bool execute,
                                      std::string* error) {
    auto fail = [&](const std::string& message) {
        if (error) *error = message;
        stop();
        return false;
    };

    try {
        if (!owns_can_) {
            return fail("MIT 模式需要由 MotorController 自行持有 CAN 接口");
        }
        if (trajectory.size() < 2) return fail("轨迹至少需要两个点");
        if (config_.send_hz <= 0.0 || config_.log_hz <= 0.0 ||
            config_.log_hz > config_.send_hz) {
            return fail("控制或记录频率无效");
        }
        if (!execute) return true;
        if (config_.feedback_source != FeedbackSource::Motor) {
            return fail("当前单关节封装只允许使用电机反馈");
        }
        g_stop_requested = 0;
        std::signal(SIGINT, onSignal);
        std::signal(SIGTERM, onSignal);

        if (!owned_can_.open(config_.can_interface.c_str(), 1000000)) {
            return fail("打开 CAN 失败：" + config_.can_interface);
        }
        can_open_ = true;
        const uint32_t motor_id = config_.can_id;

        uint32_t error_bits = 0;
        if (!readErrorState(error_bits)) return fail("读取电机错误状态失败");
        if (error_bits != 0) return fail("电机存在故障，拒绝开始单关节控制");

        double motor_position = 0.0;
        if (!readPosition(motor_position) || !std::isfinite(motor_position)) {
            return fail("读取电机当前位置失败");
        }
        if (!setMitMode(owned_can_, motor_id)) {
            return fail("写入并确认 0x71=0（PT/MIT）失败");
        }
        if (!setTargetCurrent(0)) return fail("发送 0x1C=0 解抱闸失败");
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
        if (!setMitMode(owned_can_, motor_id)) {
            return fail("解抱闸后复核 0x71=0 失败");
        }

        std::ofstream log;
        if (!log_path.empty()) {
            log.open(log_path);
            if (!log) return fail("无法打开日志文件：" + log_path);
            log << "time_s,target_joint_pos_rad,target_joint_vel_rad_s,target_joint_torque_nm,"
                   "motor_cmd_kp,motor_cmd_kd,motor_cmd_pos_rad,motor_cmd_vel_rad_s,"
                   "motor_cmd_torque_nm,motor_pos_rad,motor_vel_rad_s,motor_current_a,"
                   "motor_torque_nm,joint_pos_rad,joint_vel_rad_s,joint_torque_nm,"
                   "feedback_valid\n";
            log << std::fixed << std::setprecision(9);
        }

        const auto period = std::chrono::duration_cast<Clock::duration>(
            std::chrono::duration<double>(1.0 / config_.send_hz));
        const double log_period = 1.0 / config_.log_hz;
        auto last_feedback = Clock::now();
        MitFeedback feedback{};
        bool have_feedback = false;

        // —— 启动预热 ——
        // 驱动器是纯请求-应答的：不主动周期上报，只在收到 8 字节 MIT 帧后回一帧状态。
        // 本程序到此为止只发过 5 字节命令帧，所以直接进主循环时第一拍必然收不到反馈，
        // 旧代码用 `!have_feedback` 短路超时判定，实际上把 0.15 s 的容忍窗口压成了 0 s，
        // 于是必然误报「电机 MIT 反馈超时」。这里先补发零力矩 MIT 帧把反馈流踢起来。
        {
            std::string detail;
            have_feedback = warmupFeedbackStream(owned_can_, motor_id, model_,
                                                 kWarmupTimeoutS, feedback,
                                                 last_feedback, &detail);
            if (g_stop_requested) return fail("收到中止信号，已取消 MIT 轨迹");
            if (!have_feedback) return fail("电机 MIT 反馈超时：" + detail);
            if (feedback.error_code != 0) {
                return fail("电机 MIT 反馈报故障码 " +
                            std::to_string(feedback.error_code) +
                            "，拒绝开始 MIT 轨迹");
            }
        }

        // 预热消耗的时间不能算进轨迹时间轴，否则会跳过轨迹开头一段。
        auto tick = Clock::now();
        auto start = tick;
        double next_log = 0.0;
        FeedbackStats run_stats;

        while (!g_stop_requested) {
            const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
            const double t = std::min(elapsed, trajectory.back().t);
            const auto target = experiment::sample(trajectory, t);

            // 轨迹位置/速度/前馈力矩以关节端为单位，转换到电机输出端。
            const double anchor = trajectory.front().pos * config_.motor_output_per_joint;
            const double raw_motor_position = target.pos * config_.motor_output_per_joint;
            const double motor_position_cmd =
                anchor + config_.command_scale * (raw_motor_position - anchor);
            const double motor_velocity_cmd =
                config_.command_scale * target.vel * config_.motor_output_per_joint;
            const double motor_torque_cmd =
                config_.command_scale * target.torque / config_.motor_output_per_joint;
            checkCommand(model_, target.kp, target.kd,
                         motor_position_cmd, motor_velocity_cmd, motor_torque_cmd);

            const CanFrame command_frame = packMitCommand(
                model_, motor_id, target.kp, target.kd,
                motor_position_cmd, motor_velocity_cmd, motor_torque_cmd);
            if (!owned_can_.send(command_frame)) return fail("发送 MIT 指令失败");
            receiveFeedback(owned_can_, motor_id, model_, feedback, last_feedback,
                            &run_stats);
            const double feedback_age =
                std::chrono::duration<double>(Clock::now() - last_feedback).count();
            if (feedback_age > config_.feedback_timeout_s) {
                return fail(
                    "电机 MIT 反馈超时：" + std::to_string(feedback_age * 1000.0) +
                    " ms 未收到新反馈帧（阈值 " +
                    std::to_string(config_.feedback_timeout_s * 1000.0) +
                    " ms，累计取走 " + std::to_string(run_stats.consumed) +
                    " 帧，其中的 ID 匹配 " + std::to_string(run_stats.id_matched) +
                    " 帧）；请确认电机已上电且 CAN 总线未掉线");
            }

            const double motor_joint_position =
                feedback.position_rad / config_.motor_output_per_joint;
            const double motor_joint_velocity =
                feedback.speed_rad_s / config_.motor_output_per_joint;
            const double motor_joint_torque =
                feedback.torque_nm * config_.motor_output_per_joint;
            const double now = std::chrono::duration<double>(Clock::now() - start).count();
            if (log && (now >= next_log || t >= trajectory.back().t)) {
                log << now << ',' << target.pos << ',' << target.vel << ',' << target.torque << ','
                    << target.kp << ',' << target.kd << ',' << motor_position_cmd << ','
                    << motor_velocity_cmd << ',' << motor_torque_cmd << ','
                    << feedback.position_rad << ',' << feedback.speed_rad_s << ','
                    << feedback.current_a << ',' << feedback.torque_nm << ','
                    << motor_joint_position << ',' << motor_joint_velocity << ','
                    << motor_joint_torque << ','
                    << (feedback_age <= config_.feedback_timeout_s ? 1 : 0) << '\n';
                log.flush();
                next_log += log_period;
            }
            if (t >= trajectory.back().t) break;
            tick += period;
            if (tick < Clock::now()) tick = Clock::now() + period;
            std::this_thread::sleep_until(tick);
        }

        stop();
        return true;
    } catch (const std::exception& exception) {
        return fail(exception.what());
    }
}

// ===========================================================================
// 基本控制
// ===========================================================================

bool MotorController::stop() {
    if (owns_can_ && !can_open_) return false;
    CanFrame frame{};
    frame.id = tx_id_;
    frame.dlc = 1;
    frame.data[0] = kCmdStop;
    const bool ok = can_->send(frame);
    if (owns_can_) {
        owned_can_.close();
        can_open_ = false;
    }
    return ok;
}

bool MotorController::clearError() {
    CanFrame frame{};
    frame.id = tx_id_;
    frame.dlc = 1;
    frame.data[0] = kCmdClearError;
    return can_->send(frame);
}

// ===========================================================================
// 参数管理
// ===========================================================================

bool MotorController::setMotorId(uint32_t new_id) {
    return sendWriteCmd(kCmdSetCanId, static_cast<int32_t>(new_id));
}

bool MotorController::saveParams() {
    CanFrame frame{};
    frame.id = tx_id_;
    frame.dlc = 1;
    frame.data[0] = kCmdSaveParams;
    return can_->send(frame);
}

bool MotorController::resetFactory() {
    CanFrame frame{};
    frame.id = tx_id_;
    frame.dlc = 1;
    frame.data[0] = kCmdResetFactory;
    return can_->send(frame);
}

// ===========================================================================
// 编码器零点
// ===========================================================================

bool MotorController::setZeroPosition() {
    return sendWriteCmd(kCmdSetZeroPos, 0);
}

bool MotorController::setPositionOffset(int32_t offset_cnt) {
    return sendWriteCmd(kCmdSetPosOffset, offset_cnt);
}

bool MotorController::readPositionOffset(int32_t& offset_cnt) {
    return readInt32(kCmdGetPosOffset, offset_cnt);
}

bool MotorController::readPositionCnt(int32_t& cnt) {
    return readInt32(kCmdGetPosition, cnt);
}

// ===========================================================================
// 位置 / 速度 / 电流控制
// ===========================================================================

bool MotorController::setTargetPosition(double position_rad) {
    return sendWriteCmd(kCmdSetPosition, radToCnt(position_rad));
}

bool MotorController::setTargetVelocity(double velocity_rad_s) {
    return sendWriteCmd(kCmdSetVelocity, radPerSToVel(velocity_rad_s));
}

bool MotorController::setTargetCurrent(int32_t current_ma) {
    return sendWriteCmd(kCmdSetCurrent, current_ma);
}

bool MotorController::setEightByteMode(uint32_t mode) {
    if (mode > 1) return false;
    return sendWriteCmd(kCmdEightByteMode, static_cast<int32_t>(mode));
}

bool MotorController::readEightByteMode(uint32_t& mode) {
    int32_t value = 0;
    if (!readInt32(kCmdEightByteMode, value) || value < 0) return false;
    mode = static_cast<uint32_t>(value);
    return true;
}

bool MotorController::setPositionKp(int32_t kp) {
    return sendWriteCmd(kCmdSetPosKp, kp);
}

bool MotorController::setPositionKd(int32_t kd) {
    return sendWriteCmd(kCmdSetPosKd, kd);
}

bool MotorController::setVelocityKp(int32_t kp) {
    return sendWriteCmd(kCmdSetVelKp, kp);
}

bool MotorController::setVelocityKi(int32_t ki) {
    return sendWriteCmd(kCmdSetVelKi, ki);
}

bool MotorController::setVelocityKd(int32_t kd) {
    return sendWriteCmd(kCmdSetVelKd, kd);
}

// ===========================================================================
// 状态读取
// ===========================================================================

bool MotorController::readPosition(double& position_rad) {
    int32_t cnt = 0;
    if (!readInt32(kCmdGetPosition, cnt)) return false;
    position_rad = cntToRad(cnt);
    return true;
}

bool MotorController::readVelocity(double& velocity_rad_s) {
    int32_t vel = 0;
    if (!readInt32(kCmdGetVelocity, vel)) return false;
    velocity_rad_s = velToRadPerS(vel);
    return true;
}

bool MotorController::readCurrent(int32_t& current_ma) {
    return readInt32(kCmdGetCurrent, current_ma);
}

bool MotorController::readCurrentVelocityPosition(int32_t& current_ma,
                                                  double& velocity_rad_s,
                                                  double& position_rad) {
    CanFrame tx{};
    tx.id = tx_id_;
    tx.dlc = 1;
    tx.data[0] = kCmdGetCurVelPos;
    can_->drain();
    if (!can_->send(tx)) return false;
    // 0x41 的回复不带功能码回显，直接是 8 字节数据。
    if (!receiveMotorFrame(false, 0)) return false;
    const CanFrame& rx = last_rx_;
    if (rx.dlc < 8) return false;
    const int16_t current = static_cast<int16_t>(rx.data[0] | (rx.data[1] << 8));
    const int16_t velocity = static_cast<int16_t>(rx.data[2] | (rx.data[3] << 8));
    const int32_t position = static_cast<int32_t>(
        static_cast<uint32_t>(rx.data[4]) |
        (static_cast<uint32_t>(rx.data[5]) << 8) |
        (static_cast<uint32_t>(rx.data[6]) << 16) |
        (static_cast<uint32_t>(rx.data[7]) << 24));
    current_ma = current;
    velocity_rad_s = velToRadPerS(velocity);
    position_rad = cntToRad(position);
    return true;
}

bool MotorController::readErrorState(uint32_t& error_bits) {
    int32_t value = 0;
    if (!readInt32(kCmdGetError, value)) return false;
    error_bits = static_cast<uint32_t>(value);
    return true;
}

bool MotorController::readBusVoltage(int32_t& voltage_v) {
    return readInt32(kCmdGetBusVoltage, voltage_v);
}

bool MotorController::readLowVoltageThreshold(int32_t& voltage_v) {
    return readInt32(kCmdGetLowVoltage, voltage_v);
}

bool MotorController::setLowVoltageThreshold(int32_t voltage_v) {
    return sendWriteCmd(kCmdSetLowVoltage, voltage_v);
}

// ===========================================================================
// 私有：帧收发与换算
// ===========================================================================

bool MotorController::sendWriteCmd(uint8_t cmd, int32_t data) {
    CanFrame frame{};
    frame.id = tx_id_;
    frame.dlc = 5;
    frame.data[0] = cmd;
    frame.data[1] = static_cast<uint8_t>(data & 0xFF);
    frame.data[2] = static_cast<uint8_t>((data >> 8) & 0xFF);
    frame.data[3] = static_cast<uint8_t>((data >> 16) & 0xFF);
    frame.data[4] = static_cast<uint8_t>((data >> 24) & 0xFF);
    return can_->send(frame);
}

bool MotorController::readInt32(uint8_t cmd, int32_t& value) {
    CanFrame tx{};
    tx.id = tx_id_;
    tx.dlc = 1;
    tx.data[0] = cmd;
    can_->drain();
    if (!can_->send(tx)) return false;
    if (!receiveMotorFrame(true, cmd)) return false;
    const CanFrame& rx = last_rx_;
    if (rx.dlc < 5) return false;
    value = static_cast<int32_t>(
        static_cast<uint32_t>(rx.data[1]) |
        (static_cast<uint32_t>(rx.data[2]) << 8) |
        (static_cast<uint32_t>(rx.data[3]) << 16) |
        (static_cast<uint32_t>(rx.data[4]) << 24));
    return true;
}

bool MotorController::receiveMotorFrame(bool want_cmd_echo, uint8_t expected_cmd) {
    // 总线上可能混有扭矩传感器、编码器网关等其它节点的帧：
    // 必须按 rx_id_ + 期望的功能码/长度逐帧甄别，不能拿到第一帧就当结果。
    const auto deadline =
        Clock::now() + std::chrono::milliseconds(kReadTotalTimeoutMs);
    while (Clock::now() < deadline) {
        CanFrame rx{};
        if (!can_->receive(rx, kPerFrameTimeoutMs)) continue;
        if (rx.id != rx_id_) continue;
        if (want_cmd_echo) {
            if (rx.dlc < 5) continue;
            if (rx.data[0] != expected_cmd) continue;
        } else {
            if (rx.dlc < 8) continue;
        }
        last_rx_ = rx;
        return true;
    }
    return false;
}

int32_t MotorController::radToCnt(double rad) {
    return static_cast<int32_t>(rad / kTwoPi * kEncoderCpr);
}

double MotorController::cntToRad(int32_t cnt) {
    return static_cast<double>(cnt) * kTwoPi / kEncoderCpr;
}

int32_t MotorController::radPerSToVel(double rad_s) const {
    // rad/s（输出端）→ rev/s → ×gear_ratio 得电机端 rev/s → ×100 得 0.01 Hz
    return static_cast<int32_t>(rad_s / kTwoPi * gear_ratio_ * 100.0);
}

double MotorController::velToRadPerS(int32_t vel) const {
    return static_cast<double>(vel) / 100.0 / gear_ratio_ * kTwoPi;
}

} // namespace taihu