#ifndef LEGS_SINGLE_JOINT_LOGGER_H
#define LEGS_SINGLE_JOINT_LOGGER_H

#include <condition_variable>
#include <cstddef>
#include <fstream>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace legs_single {

/// 一个关节在一拍里要落盘的内容。
struct JointLogRow {
    double target_position_rad = 0.0;        ///< 下发的目标位置（预期）
    double actual_position_rad = 0.0;        ///< 关节端实测位置（实际）
    double actual_motor_position_rad = 0.0;  ///< 电机端实测位置（原始反馈，未乘减速比）
    double actual_velocity_rad_s = 0.0;      ///< 关节端实测速度
    double safe_motor_torque_nm = 0.0;       ///< 实际下发的电机端力矩（已乘安全系数）
};

/**
 * @file joint_logger.h
 * @brief 独立线程的 CSV 记录器：固定频率（默认 10Hz）把最新一拍的快照写入文件。
 *
 * 为什么用「最新值单槽 + 条件变量」而不是队列：
 *   控制环跑 200Hz、日志只写 10Hz。若用队列，控制环每拍都要入队、日志线程要
 *   消化 20 倍的数据，内存和延迟都白花。控制环只需要 `update()` 覆盖单槽
 *   （一次互斥锁、一次赋值），日志线程按自己的节拍取最新值即可 —— 落盘的
 *   永远是「最近完成的控制拍」，不会阻塞控制环，也不会写出滞后数据。
 *
 * 文件语义：**每次运行覆盖**（构造即截断），与 4 个 demo 的 CSV 行为一致。
 */
class JointLogger {
public:
    /// @param path 目标 CSV 路径，父目录需已存在（或由调用方创建）
    /// @param joint_names 列前缀，顺序与 `update()` 传入的行一致
    /// @param sample_hz 落盘频率，默认 10Hz
    JointLogger(std::string path, std::vector<std::string> joint_names, double sample_hz = 10.0);
    ~JointLogger();

    JointLogger(const JointLogger&) = delete;
    JointLogger& operator=(const JointLogger&) = delete;

    /// 打开文件并写表头（截断已有内容）。
    bool open(std::string* out_error);

    /// 起记录线程。未 `open()` 成功时调用是空操作。
    /// 一次生命周期内只 `start()` 一次；`stop()` 后若需重启记录，要重新 `open()`。
    void start();

    /// 覆盖单槽快照。控制环每拍调用一次，不阻塞。
    /// @param loop_time_s 该拍的控制时间戳（秒），直接写入 `time_s` 列
    void update(double loop_time_s, const std::vector<JointLogRow>& rows);

    /// 停线程 + flush + close。可重复调用。
    void stop();

    bool opened() const { return opened_; }
    const std::string& path() const { return path_; }
    unsigned long long writtenRows() const;

private:
    void loop();

    std::string path_;
    std::vector<std::string> joint_names_;
    double sample_hz_ = 10.0;

    std::ofstream stream_;
    bool opened_ = false;

    mutable std::mutex mutex_;
    std::condition_variable cv_;
    double latest_time_s_ = 0.0;
    std::vector<JointLogRow> latest_rows_;
    bool has_sample_ = false;
    bool stop_ = false;

    std::thread thread_;
    unsigned long long written_rows_ = 0;
};

} // namespace legs_single

#endif // LEGS_SINGLE_JOINT_LOGGER_H