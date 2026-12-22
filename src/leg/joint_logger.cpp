#include "joint_logger.h"

#include <chrono>
#include <filesystem>
#include <iomanip>

namespace legs_single {
namespace {

const char* const kColumnSuffixes[5] = {
    "_target_joint_pos_rad",
    "_actual_joint_pos_rad",
    "_actual_motor_pos_rad",
    "_actual_joint_vel_rad_s",
    "_safe_motor_torque_nm",
};

} // namespace

JointLogger::JointLogger(std::string path, std::vector<std::string> joint_names, double sample_hz)
    : path_(std::move(path)), joint_names_(std::move(joint_names)), sample_hz_(sample_hz) {
    if (sample_hz_ <= 0.0)
        sample_hz_ = 10.0;
}

JointLogger::~JointLogger() {
    stop();
}

bool JointLogger::open(std::string* out_error) {
    if (joint_names_.empty()) {
        if (out_error)
            *out_error = "日志未指定任何关节列";
        return false;
    }

    std::error_code ec;
    const std::filesystem::path target(path_);
    if (target.has_parent_path()) {
        std::filesystem::create_directories(target.parent_path(), ec);
        if (ec) {
            if (out_error)
                *out_error = "无法创建日志目录 " + target.parent_path().string() + "：" + ec.message();
            return false;
        }
    }

    // 默认的 std::ofstream 打开方式即截断，天然满足「每次运行覆盖」。
    stream_.open(path_, std::ios::out | std::ios::trunc);
    if (!stream_.is_open()) {
        if (out_error)
            *out_error = "无法打开日志文件 " + path_;
        return false;
    }

    stream_ << "time_s";
    for (const std::string& name : joint_names_) {
        for (const char* suffix : kColumnSuffixes)
            stream_ << ',' << name << suffix;
    }
    stream_ << '\n';
    stream_.flush();
    if (!stream_) {
        if (out_error)
            *out_error = "写入日志表头失败 " + path_;
        stream_.close();
        return false;
    }

    std::lock_guard<std::mutex> lock(mutex_);
    latest_rows_.assign(joint_names_.size(), JointLogRow{});
    opened_ = true;
    return true;
}

void JointLogger::start() {
    if (!opened_)
        return;
    std::lock_guard<std::mutex> lock(mutex_);
    if (thread_.joinable())
        return;
    thread_ = std::thread(&JointLogger::loop, this);
}

void JointLogger::update(double loop_time_s, const std::vector<JointLogRow>& rows) {
    if (!opened_)
        return;
    std::lock_guard<std::mutex> lock(mutex_);
    latest_time_s_ = loop_time_s;
    latest_rows_ = rows;
    has_sample_ = true;
}

void JointLogger::stop() {
    {
        std::lock_guard<std::mutex> lock(mutex_);
        stop_ = true;
    }
    cv_.notify_all();
    if (thread_.joinable())
        thread_.join();

    if (stream_.is_open()) {
        stream_.flush();
        stream_.close();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    opened_ = false;
    has_sample_ = false;
}

unsigned long long JointLogger::writtenRows() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return written_rows_;
}

void JointLogger::loop() {
    const auto period = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
        std::chrono::duration<double>(1.0 / sample_hz_));
    auto next = std::chrono::steady_clock::now() + period;

    for (;;) {
        {
            std::unique_lock<std::mutex> lock(mutex_);
            if (cv_.wait_until(lock, next, [this] { return stop_; }))
                return;
        }

        std::vector<JointLogRow> rows;
        double time_s = 0.0;
        {
            std::lock_guard<std::mutex> lock(mutex_);
            if (!has_sample_) {
                // 还没有任何一拍落进来（例如 prepare 阶段），本轮不写，避免写入全零行。
                next += period;
                continue;
            }
            rows = latest_rows_;
            time_s = latest_time_s_;
        }

        // 控制环在 200Hz 上跑，日志只有 10Hz —— 写盘发生在锁外，
        // update() 全程只做一次赋值，不会被磁盘 IO 拖慢。
        stream_ << std::fixed << std::setprecision(9) << time_s;
        for (const JointLogRow& row : rows) {
            stream_ << ',' << row.target_position_rad << ',' << row.actual_position_rad << ','
                    << row.actual_motor_position_rad << ',' << row.actual_velocity_rad_s << ','
                    << row.safe_motor_torque_nm;
        }
        stream_ << '\n';

        {
            std::lock_guard<std::mutex> lock(mutex_);
            ++written_rows_;
        }

        next += period;
        const auto now = std::chrono::steady_clock::now();
        if (next < now) {
            // 磁盘卡顿导致追不上节拍时直接跳过错过的槽位，不做补偿性连写，
            // 否则一次卡顿会写出一串时间戳几乎相同的行。
            const auto behind = now - next;
            const auto skipped = behind / period + 1;
            next += skipped * period;
        }
    }
}

} // namespace legs_single