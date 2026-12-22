// 离线自检工具：只读参数文档 + 读轨迹 + 走日志线程，全程不打开 CAN、不发任何帧。
//
// 用途：在没有（或不允许接触）硬件时验证「参数文档 → 轨迹 → 日志」这条链是否自洽。
// 控制环本身需要真实反馈，离线无法验证，这里只把 16 个关节的目标序列与
// 采样相位（50Hz 轨迹 vs 200Hz 控制）打出来，供人工核对。
#include <chrono>
#include <cmath>
#include <cstdio>
#include <filesystem>
#include <string>
#include <thread>
#include <vector>

#include "joint_logger.h"
#include "joint_params.h"
#include "trajectory_source.h"

namespace {

using namespace legs_single;

std::vector<std::string> allJointNames(const LegsConfig& config) {
    std::vector<std::string> names;
    for (const JointParams* joint : config.allJoints())
        names.push_back(joint->name);
    return names;
}

/// 造一份与最终交付同构的 50Hz 四关节轨迹（五次多项式往返），仅用于自检。
void writeSampleTrajectory(const std::string& path, const std::vector<std::string>& names,
                           double travel_deg, double duration_s) {
    std::filesystem::path target(path);
    if (target.has_parent_path())
        std::filesystem::create_directories(target.parent_path());

    std::FILE* file = std::fopen(path.c_str(), "w");
    if (!file)
        return;

    std::fprintf(file, "time_s");
    for (const std::string& name : names)
        std::fprintf(file, ",%s", name.c_str());
    std::fprintf(file, "\n");

    const double sample_hz = 50.0;
    const std::size_t steps = static_cast<std::size_t>(duration_s * sample_hz + 0.5);
    for (std::size_t i = 0; i <= steps; ++i) {
        const double t = static_cast<double>(i) / sample_hz;
        // 归一化到 [0,1]，用半个正弦做一次「去 → 回」的平滑往返。
        const double u = (duration_s > 0.0) ? t / duration_s : 1.0;
        const double shape = std::sin(3.14159265358979323846 * u);
        std::fprintf(file, "%.6f", t);
        for (std::size_t k = 0; k < names.size(); ++k) {
            const double amplitude_rad = travel_deg * 3.14159265358979323846 / 180.0;
            const double phase = 0.12 * static_cast<double>(k);
            std::fprintf(file, ",%.9f", amplitude_rad * shape * std::cos(phase));
        }
        std::fprintf(file, "\n");
    }
    std::fclose(file);
}

} // namespace

int main(int argc, char** argv) {
    std::string params_path;
    std::string work_dir = "dry_run";
    if (argc > 1)
        params_path = argv[1];
    if (argc > 2)
        work_dir = argv[2];

    std::printf("=== legs_single 离线自检（不打开 CAN，不发任何帧）===\n");

    // 未显式给路径时按 legs_single::paramsFileCandidates() 自动搜索；
    // 全部未命中则报告完整的尝试清单，便于判断当前 cwd 该用什么路径。
    if (params_path.empty()) {
        params_path = legs_single::locateParamsFile();
        if (params_path.empty()) {
            std::printf("找不到参数文档 legs_joint_params.json\n");
            std::printf("已依次尝试：%s\n", legs_single::describeParamsSearch().c_str());
            std::printf("请从项目根运行，或用第一个参数显式指定路径。\n");
            return 1;
        }
    }
    std::printf("参数文档: %s\n", params_path.c_str());

    LegsConfig config;
    try {
        config = loadLegsConfig(params_path);
    } catch (const std::exception& e) {
        std::printf("参数加载失败：%s\n", e.what());
        return 1;
    }

    std::printf("腿数=%zu 关节数=%zu\n", config.legs.size(), config.allJoints().size());
    for (const LegParams& leg : config.legs) {
        std::printf("  腿 %s  CAN=%s  关节:", leg.name.c_str(), leg.can_interface.c_str());
        for (const JointParams& joint : leg.joints)
            std::printf(" %s", joint.name.c_str());
        std::printf("\n");
    }

    // 每条腿各自展开一份参数摘要，便于肉眼核对方向符号与力矩护栏。
    for (const JointParams* joint : config.allJoints()) {
        std::printf("  %s\n", describeJoint(*joint).c_str());
    }

    const std::vector<std::string> conflicts = config.encoderSharingConflicts();
    if (!conflicts.empty()) {
        std::printf("\n编码器共用提示（%zu 条，同一时刻只应插一个编码器）:\n", conflicts.size());
        for (const std::string& line : conflicts)
            std::printf("  %s\n", line.c_str());
    }

    // ── 轨迹 ──
    const std::vector<std::string> names = allJointNames(config);
    const std::string trajectory_path = work_dir + "/sample_trajectory.csv";
    writeSampleTrajectory(trajectory_path, names, 5.0, 2.0);
    std::printf("\n样本轨迹已生成: %s\n", trajectory_path.c_str());

    // 单腿 4 关节轨迹：从 16 关节文件里挑第 1 条腿的列，验证列名校验逻辑。
    std::vector<std::string> leg_joint_names;
    for (const JointParams& joint : config.legs.front().joints)
        leg_joint_names.push_back(joint.name);

    std::string error;
    CsvTrajectorySource single(work_dir + "/leg_a_trajectory.csv", leg_joint_names);
    {
        // 从 16 关节文件裁剪出 A 腿的 4 列。
        CsvTrajectorySource full(trajectory_path, names);
        if (!full.load(&error)) {
            std::printf("轨迹加载失败：%s\n", error.c_str());
            return 1;
        }
        std::filesystem::create_directories(work_dir);
        std::FILE* file = std::fopen((work_dir + "/leg_a_trajectory.csv").c_str(), "w");
        std::fprintf(file, "time_s");
        for (const std::string& name : leg_joint_names)
            std::fprintf(file, ",%s", name.c_str());
        std::fprintf(file, "\n");
        const double hz = full.sampleHz();
        const std::size_t rows = static_cast<std::size_t>(full.duration() * hz + 0.5);
        for (std::size_t i = 0; i <= rows; ++i) {
            const double t = static_cast<double>(i) / hz;
            const TrajectorySample sample = full.sample(t);
            std::fprintf(file, "%.6f", t);
            // 16 关节文件的前 4 列正好是 A 腿的 A1..A4。
            for (std::size_t k = 0; k < leg_joint_names.size(); ++k)
                std::fprintf(file, ",%.9f", sample[k].position_rad);
            std::fprintf(file, "\n");
        }
        std::fclose(file);
    }

    if (!single.load(&error)) {
        std::printf("单腿轨迹加载失败：%s\n", error.c_str());
        return 1;
    }
    std::printf("单腿轨迹 %s: 点数=%zu 时长=%.3f s 采样=%.1f Hz\n",
                single.path().c_str(), single.rowCount(), single.duration(), single.sampleHz());

    // 模拟 200Hz 控制环按 4 倍过采样读取 50Hz 轨迹，验证插值连续性。
    std::printf("\n200Hz 采样前 6 拍（应看到位置连续、速度恒等于该段平均速度）：\n");
    for (int i = 0; i < 6; ++i) {
        const double t = 0.005 * i;
        const TrajectorySample sample = single.sample(t);
        std::printf("  t=%.3f", t);
        for (const JointTarget& target : sample)
            std::printf(" [%.6f,%.6f]", target.position_rad, target.velocity_rad_s);
        std::printf("\n");
    }

    // 端点保持
    const TrajectorySample beyond = single.sample(single.duration() + 1.0);
    const TrajectorySample at_end = single.sample(single.duration());
    bool hold_ok = true;
    for (std::size_t k = 0; k < beyond.size(); ++k)
        hold_ok = hold_ok && std::abs(beyond[k].position_rad - at_end[k].position_rad) < 1e-12;
    std::printf("\n超出末点后的端点保持: %s\n", hold_ok ? "通过" : "失败");

    // ── 日志线程 ──
    const std::string log_path = work_dir + "/logs/joints_10hz.csv";
    JointLogger logger(log_path, leg_joint_names, 10.0);
    if (!logger.open(&error)) {
        std::printf("日志打开失败：%s\n", error.c_str());
        return 1;
    }
    logger.start();

    // 以 200Hz 推 1.5 秒快照，日志线程按 10Hz 落盘 —— 验证「控制环不阻塞、
    // 日志只记最新一拍」的行为。这里没有真实反馈，实际值用轨迹值占位。
    const auto start = std::chrono::steady_clock::now();
    const auto period = std::chrono::microseconds(5000);
    std::vector<JointLogRow> rows(leg_joint_names.size());
    for (int frame = 0; frame < 300; ++frame) {
        const double t = 0.005 * frame;
        const TrajectorySample sample = single.sample(t);
        for (std::size_t k = 0; k < rows.size(); ++k) {
            rows[k].target_position_rad = sample[k].position_rad;
            rows[k].actual_position_rad = sample[k].position_rad;
            rows[k].actual_motor_position_rad = sample[k].position_rad;
            rows[k].actual_velocity_rad_s = sample[k].velocity_rad_s;
            rows[k].safe_motor_torque_nm = 0.0;
        }
        logger.update(t, rows);
        std::this_thread::sleep_until(start + period * (frame + 1));
    }
    const double elapsed =
        std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
    logger.stop();

    std::printf("日志: %s（%.2f s 内写入 %llu 行，理论值 ≈ %.0f）\n", log_path.c_str(), elapsed,
                logger.writtenRows(), elapsed * 10.0);
    std::printf("=== 自检结束：未打开 CAN、未发送任何帧 ===\n");
    return 0;
}