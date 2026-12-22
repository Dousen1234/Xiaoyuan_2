#ifndef TAIHU_LOG_PATHS_H
#define TAIHU_LOG_PATHS_H

/**
 * @file log_paths.h
 * @brief 运行数据目录约定。
 *
 * **所有运行数据都用固定文件名、每次运行覆盖上一份**，不再自动加序号、
 * 也不按日期分目录：
 * @code
 *   data_logger/
 *   ├── trajectories/
 *   │   ├── trajectory.csv              轨迹（generate_mit_trajectory 覆盖写）
 *   │   ├── p_joint_trajectory.csv      P 关节轨迹
 *   │   └── y_joint_trajectory.csv      Y 关节轨迹
 *   ├── measurements/
 *   │   ├── mit_log.csv                 单电机 MIT 真机日志
 *   │   ├── p_joint_mit_log.csv         P 关节 MIT 日志
 *   │   ├── y_joint_mit_log.csv         Y 关节 MIT 日志
 *   │   └── p_joint_mit_test_log.csv    P 关节编码器联调日志
 *   ├── simulation/
 *   │   └── sim_log.csv                 --simulate 软件模拟日志
 *   ├── logs/
 *   │   ├── motor/                      motor_log_<总线名>.csv
 *   │   ├── encoder/                    encoder_log.csv、encoder_can_bridge.csv
 *   │   └── torque/                     torque_log.csv
 *   └── archive/                        历史数据（原 record/ 内容，只读）
 * @endcode
 *
 * 本头文件里的函数都会**先建好父目录**再把路径返回，避免 std::ofstream /
 * std::fopen 因父目录不存在而静默失败。
 */

#include <filesystem>
#include <string>

namespace taihu {
namespace log_paths {

/// 数据根目录名（相对当前工作目录）。
inline constexpr const char* kRoot = "data_logger";

/// 历史数据目录名。
inline constexpr const char* kArchive = "data_logger/archive";

/// 返回 `<root>/<sub>/` 路径，目录不存在则创建。
inline std::string dir(const std::string& sub) {
    const std::filesystem::path p = std::filesystem::path(kRoot) / sub;
    std::error_code ec;
    std::filesystem::create_directories(p, ec);
    return p.string();
}

// ── MIT 实验专用的固定路径 ────────────────────────────────────────────────

/// 固定的 MIT 轨迹目录 `data_logger/trajectories/`。
inline std::string mitTrajectoryDir() { return dir("trajectories"); }

/// 固定的 MIT 真机日志目录 `data_logger/measurements/`。
inline std::string mitMeasurementDir() { return dir("measurements"); }

/// 固定的 MIT 仿真日志目录 `data_logger/simulation/`。
inline std::string mitSimulationDir() { return dir("simulation"); }

/// 固定轨迹文件 `data_logger/trajectories/<name>.csv`（name 不含扩展名）。
/// 单电机 MIT 用默认名 trajectory；多关节程序各用独立名字，避免互相覆盖。
inline std::string mitTrajectoryFile(const std::string& name = "trajectory") {
    return (std::filesystem::path(mitTrajectoryDir()) / (name + ".csv")).string();
}

/// 固定日志文件 `data_logger/measurements/<name>.csv`（name 不含扩展名）。
inline std::string mitMeasurementFile(const std::string& name) {
    return (std::filesystem::path(mitMeasurementDir()) / (name + ".csv")).string();
}

/// 固定仿真日志 `data_logger/simulation/<name>.csv`。
inline std::string mitSimulationFile(const std::string& name) {
    return (std::filesystem::path(mitSimulationDir()) / (name + ".csv")).string();
}

// ── 非 MIT 程序（整机步态 / 编码器 / 力矩传感器）的固定路径 ──────────────
// 文件名同样固定，每次运行覆盖。

/// 电机状态日志目录 `data_logger/logs/motor/`。
inline std::string motorLogDir() { return dir("logs/motor"); }

/// 编码器日志目录 `data_logger/logs/encoder/`。
inline std::string encoderLogDir() { return dir("logs/encoder"); }

/// 力矩传感器日志目录 `data_logger/logs/torque/`。
inline std::string torqueLogDir() { return dir("logs/torque"); }

/// `data_logger/logs/motor/<filename>`；父目录自动创建。
inline std::string motorLogFile(const std::string& filename) {
    return (std::filesystem::path(motorLogDir()) / filename).string();
}

/// `data_logger/logs/encoder/<filename>`；父目录自动创建。
inline std::string encoderLogFile(const std::string& filename) {
    return (std::filesystem::path(encoderLogDir()) / filename).string();
}

/// `data_logger/logs/torque/<filename>`；父目录自动创建。
inline std::string torqueLogFile(const std::string& filename) {
    return (std::filesystem::path(torqueLogDir()) / filename).string();
}

} // namespace log_paths
} // namespace taihu

#endif // TAIHU_LOG_PATHS_H
