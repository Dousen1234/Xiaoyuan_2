#include "data_logger.h"

#include <chrono>
#include <cstdio>
#include <utility>

#include "Data_logger/claw_logger.h"
#include "can_bus.h"
#include "leg_controller.h"
#include "taihu_tools.h" // taihu::MotorStatus

namespace legs_single {
namespace {

using Clock = std::chrono::steady_clock;

} // namespace

DataLogger::DataLogger(const Options& opts, LegController* leg)
    : opts_(opts), leg_(leg) {
    if (opts_.joint_hz <= 0.0) opts_.joint_hz = 10.0;
    if (opts_.motor_hz <= 0.0) opts_.motor_hz = 10.0;
    if (opts_.slow_read_min_interval_s < 0.0) opts_.slow_read_min_interval_s = 0.0;
    if (opts_.stale_feedback_s <= 0.0) opts_.stale_feedback_s = 0.1;

    const std::size_t n = opts_.motor_ids.size();
    motor_voltage_v_.assign(n, 0);
    motor_error_bits_.assign(n, 0u);
    last_slow_read_s_.assign(n, -1.0e9);
}

DataLogger::~DataLogger() {
    stop();
}

void DataLogger::warn(const std::string& text) const {
    const std::string who = opts_.leg_name.empty() ? std::string() : ("腿" + opts_.leg_name + " ");
    std::fprintf(stderr, "⚠ %s%s\n", who.c_str(), text.c_str());
}

bool DataLogger::open(std::string* out_error) {
    stop();
    opened_ = false;

    const bool want_joint = !opts_.joint_path.empty();
    const bool want_motor = !opts_.motor_path.empty();
    const bool want_claw = !opts_.claw_path.empty();
    if (!want_joint && !want_motor && !want_claw) {
        opened_ = true; // 三层都不记：视为成功，后续全是空操作
        return true;
    }

    // ── 关节 / 腿臂层：失败即阻断（跑动作却不知道有没有记录更危险）──────
    if (want_joint) {
        if (opts_.joint_names.empty()) {
            if (out_error != nullptr) *out_error = "关节日志缺少列名（joint_names 为空）";
            return false;
        }
        joint_ = std::make_unique<JointLogger>(opts_.joint_path, opts_.joint_names, opts_.joint_hz);
        std::string error;
        if (!joint_->open(&error)) {
            if (out_error != nullptr) {
                *out_error = "关节日志打开失败：" + opts_.joint_path;
                if (!error.empty()) *out_error += "（" + error + "）";
            }
            joint_.reset();
            return false;
        }
        joint_rows_.assign(opts_.joint_names.size(), JointLogRow{});
    }

    // ── 电机层：失败只告警，不阻断 ─────────────────────────────────────
    if (want_motor) {
        if (leg_ == nullptr) {
            warn("电机日志已请求但未提供 LegController，跳过电机表：" + opts_.motor_path);
        } else if (opts_.motor_ids.empty()) {
            warn("电机日志已请求但 motor_ids 为空，跳过电机表：" + opts_.motor_path);
        } else {
            motor_ = std::make_unique<taihu::MotorLogger>(opts_.motor_path);
            if (!motor_->isOpen()) {
                warn("电机日志打开失败（本次不记录电机数据）：" + opts_.motor_path);
                motor_.reset();
            } else {
                motor_->writeHeader(opts_.motor_ids);
            }
        }
    }

    // ── 手爪层：失败只告警，不阻断 ─────────────────────────────────────
    if (want_claw) {
        claw_ = std::make_unique<hands::ClawLogger>(opts_.claw_path, opts_.claw_base_id);
        if (!claw_->isOpen()) {
            warn("手爪日志打开失败（本次不记录手爪数据）：" + opts_.claw_path);
            claw_.reset();
        }
    }

    opened_ = true;
    return true;
}

void DataLogger::start() {
    if (!opened_) return;
    if (joint_ != nullptr) joint_->start();

    if (motor_ == nullptr) return;
    {
        std::lock_guard<std::mutex> lock(motor_mutex_);
        if (motor_thread_.joinable()) return; // 已经起过
        motor_quit_ = false;
    }
    motor_thread_ = std::thread(&DataLogger::motorLoop, this);
}

void DataLogger::stop() {
    if (motor_thread_.joinable()) {
        {
            std::lock_guard<std::mutex> lock(motor_mutex_);
            motor_quit_ = true;
        }
        motor_cv_.notify_all();
        motor_thread_.join();
    }

    if (joint_ != nullptr) {
        joint_->stop();
        joint_.reset();
    }
    if (motor_ != nullptr) {
        motor_->close();
        motor_.reset();
    }
    if (claw_ != nullptr) {
        claw_->close();
        claw_.reset();
    }
    joint_rows_.clear();
    opened_ = false;
}

void DataLogger::update(double loop_time_s, const std::array<JointLogRow, 4>& rows) {
    if (joint_ == nullptr) return;
    joint_rows_.assign(rows.begin(), rows.end());
    joint_->update(loop_time_s, joint_rows_);
}

void DataLogger::update(double loop_time_s, const std::vector<JointLogRow>& rows) {
    if (joint_ == nullptr) return;
    joint_rows_ = rows;
    joint_->update(loop_time_s, joint_rows_);
}

unsigned long long DataLogger::jointRows() const {
    return joint_ != nullptr ? joint_->writtenRows() : 0ULL;
}

void DataLogger::motorLoop() {
    const auto period = std::chrono::duration_cast<Clock::duration>(
        std::chrono::duration<double>(1.0 / opts_.motor_hz));
    auto next = Clock::now();

    std::unique_lock<std::mutex> lock(motor_mutex_);
    while (!motor_quit_) {
        lock.unlock();
        sampleMotors();
        lock.lock();

        next += period;
        const auto now = Clock::now();
        // 落后超过 5 拍就直接重新对齐，不补发（与 MotorHolder 的策略一致）
        if (next + period * 5 < now) next = now;
        motor_cv_.wait_until(lock, next, [this] { return motor_quit_; });
    }
}

void DataLogger::sampleMotors() {
    if (motor_ == nullptr || leg_ == nullptr) return;

    CanBus& bus = leg_->bus();
    const double now_s =
        std::chrono::duration<double>(Clock::now().time_since_epoch()).count();

    std::string fault_reason;
    const bool leg_faulted = leg_->faulted(&fault_reason);

    std::vector<taihu::MotorStatus> status;
    status.reserve(opts_.motor_ids.size());
    bool any_valid = false;
    std::size_t slow_candidate = opts_.motor_ids.size(); // == size 表示本拍不补读

    for (std::size_t i = 0; i < opts_.motor_ids.size(); ++i) {
        taihu::MotorStatus s;
        s.can_id = opts_.motor_ids[i];

        taihu::MitFeedback feedback;
        if (bus.latestFeedback(opts_.motor_ids[i], &feedback, nullptr)) {
            any_valid = true;
            s.position_rad = feedback.position_rad;
            s.velocity_rad_s = feedback.speed_rad_s;
            s.current_ma = static_cast<int32_t>(feedback.current_a * 1000.0);

            // 慢列补读触发条件：该电机报错 / 反馈变陈旧 / 整腿已进故障态
            const bool stale = bus.feedbackAgeSec(opts_.motor_ids[i]) > opts_.stale_feedback_s;
            const bool triggered = feedback.error_code != 0 || stale || leg_faulted;
            if (triggered && slow_candidate == opts_.motor_ids.size() &&
                now_s - last_slow_read_s_[i] >= opts_.slow_read_min_interval_s) {
                slow_candidate = i;
            }
        }

        // 慢列沿用粘滞值，未补读的拍不会把已有数据清掉
        s.bus_voltage_v = motor_voltage_v_[i];
        s.error_bits = motor_error_bits_[i];
        status.push_back(s);
    }

    if (!any_valid) return; // 一拍完整反馈都没收到：写出去只会是 4 组 0

    // 每拍最多补读一颗电机（同步命令默认阻塞 500 ms，不能连发）
    if (slow_candidate < opts_.motor_ids.size()) {
        const unsigned id = opts_.motor_ids[slow_candidate];
        int32_t voltage_v = 0;
        uint32_t error_bits = 0;
        // 失败必须静默：故障态下同 ID 的同步命令很可能正被关节的
        // clearErrorsWithRetry 占用，报错只会刷屏。
        if (bus.readBusVoltage(id, &voltage_v)) {
            motor_voltage_v_[slow_candidate] = voltage_v;
            status[slow_candidate].bus_voltage_v = voltage_v;
        }
        if (bus.readErrorBits(id, &error_bits)) {
            motor_error_bits_[slow_candidate] = error_bits;
            status[slow_candidate].error_bits = error_bits;
        }
        last_slow_read_s_[slow_candidate] = now_s;
    }

    motor_->log(now_s, status);
    motor_rows_.fetch_add(1);
}

} // namespace legs_single