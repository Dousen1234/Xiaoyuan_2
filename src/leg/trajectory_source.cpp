#include "trajectory_source.h"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <sstream>

namespace legs_single {
namespace {

std::string trim(const std::string& text) {
    const std::size_t begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos)
        return {};
    const std::size_t end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::vector<std::string> splitComma(const std::string& text) {
    std::vector<std::string> cells;
    std::string cell;
    std::istringstream stream(text);
    while (std::getline(stream, cell, ','))
        cells.push_back(trim(cell));
    // 行尾若是逗号，getline 不会产出最后一个空字段，这里补不补都不影响校验，
    // 因为表头/数据的列数会被严格比对。
    return cells;
}

bool parseNumber(const std::string& text, double* out) {
    if (text.empty())
        return false;
    try {
        std::size_t consumed = 0;
        const double value = std::stod(text, &consumed);
        if (consumed != text.size() || !std::isfinite(value))
            return false;
        *out = value;
        return true;
    } catch (const std::exception&) {
        return false;
    }
}

} // namespace

CsvTrajectorySource::CsvTrajectorySource(std::string path, std::vector<std::string> joint_names)
    : path_(std::move(path)), joint_names_(std::move(joint_names)) {}

bool CsvTrajectorySource::load(std::string* out_error) {
    std::ifstream stream(path_);
    if (!stream.is_open()) {
        if (out_error)
            *out_error = "无法打开轨迹文件 " + path_;
        return false;
    }

    std::string line;
    std::size_t line_number = 0;
    std::vector<std::string> header;

    // 跳过空行与注释行（# 开头），方便手工准备样本文件。
    while (std::getline(stream, line)) {
        ++line_number;
        const std::string stripped = trim(line);
        if (stripped.empty() || stripped.front() == '#')
            continue;
        header = splitComma(stripped);
        break;
    }

    if (header.size() < 2) {
        if (out_error)
            *out_error = path_ + ":" + std::to_string(line_number) +
                         "：表头至少需要 time_s 与一个关节列";
        return false;
    }
    if (header.front() != "time_s") {
        if (out_error)
            *out_error = path_ + ":" + std::to_string(line_number) + "：首列必须是 time_s，实际为 " +
                         header.front();
        return false;
    }

    const std::vector<std::string> file_joints(header.begin() + 1, header.end());

    if (joint_names_.empty()) {
        joint_names_ = file_joints;
    } else {
        // 指定的关节顺序必须与文件列一一对应，否则会静默地把 A2 的数据喂给 A3。
        if (file_joints.size() != joint_names_.size()) {
            if (out_error)
                *out_error = path_ + "：文件有 " + std::to_string(file_joints.size()) +
                             " 个关节列，期望 " + std::to_string(joint_names_.size());
            return false;
        }
        for (std::size_t i = 0; i < file_joints.size(); ++i) {
            if (file_joints[i] != joint_names_[i]) {
                if (out_error)
                    *out_error = path_ + "：第 " + std::to_string(i + 2) + " 列应为 " +
                                 joint_names_[i] + "，实际为 " + file_joints[i];
                return false;
            }
        }
    }

    times_.clear();
    positions_.clear();

    while (std::getline(stream, line)) {
        ++line_number;
        const std::string stripped = trim(line);
        if (stripped.empty() || stripped.front() == '#')
            continue;

        const std::vector<std::string> cells = splitComma(stripped);
        if (cells.size() != header.size()) {
            if (out_error)
                *out_error = path_ + ":" + std::to_string(line_number) + "：期望 " +
                             std::to_string(header.size()) + " 列，实际 " +
                             std::to_string(cells.size());
            return false;
        }

        double time_s = 0.0;
        if (!parseNumber(cells[0], &time_s)) {
            if (out_error)
                *out_error = path_ + ":" + std::to_string(line_number) + "：时间列不是有效数字";
            return false;
        }
        if (!times_.empty() && time_s <= times_.back()) {
            if (out_error)
                *out_error = path_ + ":" + std::to_string(line_number) +
                             "：时间必须严格递增（前值 " + std::to_string(times_.back()) +
                             "，当前 " + std::to_string(time_s) + "）";
            return false;
        }

        std::vector<double> row;
        row.reserve(joint_names_.size());
        for (std::size_t i = 0; i < joint_names_.size(); ++i) {
            double value = 0.0;
            if (!parseNumber(cells[i + 1], &value)) {
                if (out_error)
                    *out_error = path_ + ":" + std::to_string(line_number) + "：关节 " +
                                 joint_names_[i] + " 的数值无效（" + cells[i + 1] + "）";
                return false;
            }
            row.push_back(value);
        }

        times_.push_back(time_s);
        positions_.push_back(std::move(row));
    }

    if (times_.size() < 2) {
        if (out_error)
            *out_error = path_ + "：至少需要 2 个数据点，实际 " + std::to_string(times_.size());
        return false;
    }

    const double span = times_.back() - times_.front();
    if (span <= 0.0) {
        if (out_error)
            *out_error = path_ + "：轨迹时长必须为正";
        return false;
    }

    duration_ = span;
    sample_hz_ = static_cast<double>(times_.size() - 1) / span;
    loaded_ = true;
    return true;
}

TrajectorySample CsvTrajectorySource::sample(double t) const {
    const std::size_t count = times_.size();
    if (count == 0)
        return {};

    // 端点保持：不线性外推。外推会让超出末点的目标继续爬升，
    // 而控制环的跟踪误差保护会立刻判定超差，反而掩盖真实原因。
    if (t <= times_.front()) {
        TrajectorySample result(positions_.front().size());
        for (std::size_t i = 0; i < result.size(); ++i) {
            result[i].position_rad = positions_.front()[i];
            result[i].velocity_rad_s = 0.0;
        }
        return result;
    }
    if (t >= times_.back()) {
        TrajectorySample result(positions_.back().size());
        for (std::size_t i = 0; i < result.size(); ++i) {
            result[i].position_rad = positions_.back()[i];
            result[i].velocity_rad_s = 0.0;
        }
        return result;
    }

    const auto upper = std::upper_bound(times_.begin(), times_.end(), t);
    const std::size_t hi = static_cast<std::size_t>(upper - times_.begin());
    const std::size_t lo = hi - 1;

    const double t0 = times_[lo];
    const double t1 = times_[hi];
    const double dt = t1 - t0;
    const double ratio = dt > 0.0 ? (t - t0) / dt : 0.0;

    TrajectorySample result(positions_[lo].size());
    for (std::size_t i = 0; i < result.size(); ++i) {
        const double p0 = positions_[lo][i];
        const double p1 = positions_[hi][i];
        result[i].position_rad = p0 + (p1 - p0) * ratio;
        // 速度取所在区间的差分；50Hz 轨迹喂 200Hz 控制环时它就是该段的平均速度，
        // 与位置插值保持一致的斜率，前馈里的粘滞项不会跳变。
        result[i].velocity_rad_s = dt > 0.0 ? (p1 - p0) / dt : 0.0;
    }
    return result;
}

std::vector<double> CsvTrajectorySource::initialPositions() const {
    if (positions_.empty())
        return {};
    return positions_.front();
}

std::vector<double> CsvTrajectorySource::finalPositions() const {
    if (positions_.empty())
        return {};
    return positions_.back();
}

} // namespace legs_single