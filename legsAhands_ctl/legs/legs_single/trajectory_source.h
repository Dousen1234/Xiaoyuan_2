#ifndef LEGS_SINGLE_TRAJECTORY_SOURCE_H
#define LEGS_SINGLE_TRAJECTORY_SOURCE_H

#include <string>
#include <vector>

#include "joint_controller.h"

namespace legs_single {

/// 一条轨迹在时刻 t 的采样结果，按调用方给定的关节顺序排列。
using TrajectorySample = std::vector<JointTarget>;

/**
 * @file trajectory_source.h
 * @brief 轨迹输入的抽象接口。
 *
 * 最终交付形态是「另一个程序以 50Hz 实时下发」。现阶段没有那个程序，
 * 所以先用文件回放顶上。把输入抽成接口，主程序完全不关心数据从哪来：
 * 将来接入实时通道时只加一个实现了本接口的类，控制环一行不改。
 *
 * 刻意不引入 Xlsx/JSON 第三方库（用户已确认）：C++ 侧只认 CSV，
 * Xlsx 转 CSV 用 Python 预处理，两边职责清晰。
 */
class ITrajectorySource {
public:
    virtual ~ITrajectorySource() = default;

    /// 轨迹总时长（秒）。回放/实时两种形态都用它判断何时结束。
    virtual double duration() const = 0;

    /// 采样频率（Hz）。50Hz 即 0.02s 一帧；实时通道用它匹配下发节奏。
    virtual double sampleHz() const = 0;

    /// 在时刻 t（秒）采样，返回每个关节一个目标，顺序同 `jointNames()`。
    /// t 超出 [0, duration()] 时按端点保持（不外推）。
    virtual TrajectorySample sample(double t) const = 0;

    /// 关节名，顺序与 `sample()` 返回的向量一致。
    virtual const std::vector<std::string>& jointNames() const = 0;

    /// 轨迹首点的位置（弧度），用于启动对齐基准。
    virtual std::vector<double> initialPositions() const = 0;

    /// 轨迹末点的位置（弧度），用于判断是否回到原点。
    virtual std::vector<double> finalPositions() const = 0;
};

/**
 * @brief 从 CSV 回放轨迹。
 *
 * 文件格式（每个关节一列位置，首列是时间）：
 * ```
 * time_s,A1,A2,A3,A4
 * 0.00,  0.000000000, 0.000000000, 0.000000000, 0.000000000
 * 0.02, -0.001234567,-0.002469135, 0.002469135,-0.001234567
 * ...
 * ```
 *
 * 设计取舍：
 *   - 单一文件多列 > 每关节一个文件。16 关节时单文件仍是 17 列，一个
 *     `taihu::experiment::load` 就能读完；每关节一文件则要 16 次打开、
 *     16 次时间戳对齐校验，还得额外保证它们时间轴完全一致。
 *   - 时间列名固定为 `time_s`，其余列名必须与 `joint_names` 逐一对应。
 *   - 位置单位是**关节端弧度**（不是电机端、不是角度），与控制环一致，
 *     避免在 IO 边界上做单位换算而引入静默的方向/比例错误。
 *   - 采样用线性插值。50Hz 轨迹喂 200Hz 控制环时，插值让目标连续，
 *     比零阶保持少一份阶梯冲击；五次多项式的曲率误差在 0.02s 步长下
 *     已经远小于编码器噪声，无需三次样条。
 */
class CsvTrajectorySource : public ITrajectorySource {
public:
    /// @param path CSV 路径
    /// @param joint_names 期望的关节列顺序；为空则采用文件里的列顺序
    CsvTrajectorySource(std::string path, std::vector<std::string> joint_names = {});

    /// 读文件并校验。失败返回 false 且 `out_error` 带文件名与行号。
    bool load(std::string* out_error);

    double duration() const override { return duration_; }
    double sampleHz() const override { return sample_hz_; }
    TrajectorySample sample(double t) const override;
    const std::vector<std::string>& jointNames() const override { return joint_names_; }
    std::vector<double> initialPositions() const override;
    std::vector<double> finalPositions() const override;

    std::size_t rowCount() const { return times_.size(); }
    const std::string& path() const { return path_; }

private:
    std::string path_;
    std::vector<std::string> joint_names_;
    std::vector<double> times_;
    /// positions_[row][joint]
    std::vector<std::vector<double>> positions_;
    double duration_ = 0.0;
    double sample_hz_ = 0.0;
    bool loaded_ = false;
};

} // namespace legs_single

#endif // LEGS_SINGLE_TRAJECTORY_SOURCE_H