/**
 * @file leg_tools_joint.cpp
 * @brief leg_tools 的「单关节调试」子菜单。
 *
 * 实现方式与 p_joint_mit_control.cpp / y_joint_mit_control.cpp 完全一致：
 *   用 MotorController 的 Config 构造自持 CAN → 生成关节端轨迹 →
 *   runMitTrajectory() 内部完成 open/查错/读位置/0x71=0/0x1C=0/200 Hz 发帧/停机。
 *
 * 差异：
 *   - MIT 参数（kp/kd、限位、型号、传动比、符号、CAN 接口）全部从
 *     legs_joint_params.json 里对应关节读取，不再硬编码；
 *   - 轨迹由用户输入「起点 / 终点 / 时长」，按五次多项式生成；
 *   - 生成后先在内存里跑 checkCommand 量程校验，并把 7 列轨迹另存一份 CSV。
 *
 * 符号约定：runMitTrajectory 只做 ×/÷ motor_output_per_joint，不做符号翻转；
 * 因此 joint_to_motor_sign == -1 的关节必须在本文件生成轨迹时先乘符号，
 * 否则电机转向与关节正方向相反。
 */

#include "leg_tools_common.h"
#include "leg_tools_menus.h"

#include <cmath>
#include <cstdio>
#include <fstream>
#include <iomanip>
#include <memory>
#include <string>
#include <vector>

#include "taihu/motor_controller.h"
#include "joint_params.h"
#include "experiment_io.h"
#include "taihu/log_paths.h"
#include "taihu/socket_can.h"

namespace leg_tools {
namespace {

constexpr double kPi = 3.14159265358979323846;
/// 生成的轨迹采样频率，与既有 p_joint_trajectory.csv / y_joint_trajectory.csv 一致。
constexpr double kTrajectorySampleHz = 500.0;
/// 五次多项式的峰值速度 / 平均速度。
constexpr double kQuinticPeakFactor = 1.875;

double degToRad(double deg) { return deg * kPi / 180.0; }
double radToDeg(double rad) { return rad * 180.0 / kPi; }

/// 依次尝试几个常见位置参数文档，返回第一个存在的；都找不到返回空串。
std::string locateParamsFile() {
    return legs_single::locateParamsFile();
}

/// 打印 16 个关节的菜单。
void printJointTable(const legs_single::LegsConfig& config) {
    std::printf("\n");
    std::printf("---------------------------------------------------------------------------\n");
    std::printf("  序号  关节  类型  电机ID  型号   传动比  符号   关节限位(deg)     kp/kd\n");
    std::printf("---------------------------------------------------------------------------\n");
    const auto joints = config.allJoints();
    for (std::size_t i = 0; i < joints.size(); ++i) {
        const legs_single::JointParams& j = *joints[i];
        std::printf("  %2zu    %-4s  %-3s   %-4u   %-5s  %5.2f  %+5.1f  [%+7.1f,%+7.1f]  %.0f/%.1f\n",
                    i + 1, j.name.c_str(), j.joint_type.c_str(), j.motor_id,
                    j.motor_model.c_str(), j.motor_output_per_joint, j.joint_to_motor_sign,
                    j.joint_position_min_deg, j.joint_position_max_deg, j.kp_joint, j.kd_joint);
    }
    std::printf("---------------------------------------------------------------------------\n");
}

/// 用五次多项式生成关节端轨迹，并按 joint_to_motor_sign 换到电机端。
///
/// @param start_joint_rad 关节端起点（弧度）
/// @param end_joint_rad   关节端终点（弧度）
/// @param duration_s      总时长（秒）
/// @param params          该关节参数
/// @param rows            输出的轨迹（已乘符号、已是电机端指令单位）
std::vector<taihu::experiment::Row> buildQuinticTrajectory(double start_joint_rad,
                                                           double end_joint_rad,
                                                           double duration_s,
                                                           const legs_single::JointParams& params) {
    const double delta = end_joint_rad - start_joint_rad;
    const std::size_t samples =
        static_cast<std::size_t>(std::llround(duration_s * kTrajectorySampleHz)) + 1;

    std::vector<taihu::experiment::Row> rows;
    rows.reserve(samples);

    for (std::size_t i = 0; i < samples; ++i) {
        const double t = static_cast<double>(i) / kTrajectorySampleHz;
        const double u = (duration_s > 0.0) ? std::min(t / duration_s, 1.0) : 1.0;

        taihu::experiment::Row row;
        row.t = t;
        // 关节端位置与速度：起点/终点速度与加速度均为 0。
        row.pos = start_joint_rad + delta * quintic(u);
        row.vel = delta * quinticRate(u) / duration_s;
        row.torque = 0.0;  // 纯位置跟踪，不做力矩前馈
        // MIT 增益取该关节的外环 PD 参数（legs_joint_params.json 里的 kp_joint/kd_joint）。
        row.kp = params.kp_joint;
        row.kd = params.kd_joint;
        row.current = 0.0;

        // runMitTrajectory 不做符号翻转，这里先换到电机正方向。
        if (params.joint_to_motor_sign < 0.0) {
            row.pos = -row.pos;
            row.vel = -row.vel;
            row.torque = -row.torque;
        }
        rows.push_back(row);
    }
    return rows;
}

/// 把轨迹按 7 列格式写一份 CSV，便于事后复现与比对。
bool writeTrajectoryCsv(const std::string& path, const std::vector<taihu::experiment::Row>& rows) {
    std::ofstream out(path);
    if (!out) return false;
    out << "time_s,target_pos_rad,target_vel_rad_s,target_torque_nm,kp,kd,target_current_a\n";
    out << std::fixed << std::setprecision(9);
    for (const auto& row : rows) {
        out << row.t << ',' << row.pos << ',' << row.vel << ',' << row.torque << ',' << row.kp << ','
            << row.kd << ',' << row.current << '\n';
    }
    return true;
}

/// 尝试读一次电机当前关节角（借用临时 CAN，读完立即关闭）。
/// @return true 表示读到并写入 out_joint_rad。
bool probeCurrentJointAngle(const legs_single::JointParams& params, double* out_joint_rad) {
    taihu::SocketCanInterface can;
    if (!can.open(params.can_interface.c_str(), 0)) {
        std::printf("[提示] 无法打开 %s（未 up？），跳过当前位置读取，请手动输入起点\n",
                    params.can_interface.c_str());
        return false;
    }

    taihu::MotorController probe(can, params.motor_id, params.motor_id);
    probe.setGearRatio(81.0);

    uint32_t error_bits = 0;
    if (probe.readErrorState(error_bits) && error_bits != 0) {
        std::printf("[警告] 电机回报错误状态 0x%X，建议先用「总线工具 → 通信诊断」排查\n", error_bits);
    }
    probe.clearError();

    double motor_pos = 0.0;
    const bool ok = probe.readPosition(motor_pos);
    can.close();
    if (!ok) {
        std::printf("[提示] 读取电机位置失败，请手动输入起点\n");
        return false;
    }

    double joint = motor_pos / params.motor_output_per_joint;
    if (params.joint_to_motor_sign < 0.0) joint = -joint;
    *out_joint_rad = joint;
    return true;
}

/// 交互收集一段五次多项式轨迹并执行。
int runSingleJoint(const legs_single::JointParams& params) {
    std::printf("\n========================================\n");
    std::printf("  单关节 MIT 五次多项式轨迹 —— %s（%s 关节）\n", params.name.c_str(),
                params.joint_type.c_str());
    std::printf("========================================\n");
    std::printf("  CAN 接口    : %s\n", params.can_interface.c_str());
    std::printf("  电机        : ID=%u  型号=%s\n", params.motor_id, params.motor_model.c_str());
    std::printf("  减速比/传动 : 电机输出端/关节端 = %.3f，符号 %+.1f\n",
                params.motor_output_per_joint, params.joint_to_motor_sign);
    std::printf("  MIT 增益    : kp=%.1f  kd=%.2f（取自 legs_joint_params.json）\n", params.kp_joint,
                params.kd_joint);
    std::printf("  关节限位    : [%.1f, %.1f] deg\n", params.joint_position_min_deg,
                params.joint_position_max_deg);
    std::printf("  力矩钳位    : 电机端 %.2f Nm\n", params.max_command_motor_torque_nm);
    std::printf("----------------------------------------\n");

    // 1. 读当前位置作为默认起点
    double current_joint_rad = 0.0;
    const bool have_current = probeCurrentJointAngle(params, &current_joint_rad);
    const double default_start_deg =
        have_current ? radToDeg(current_joint_rad) : params.joint_position_min_deg;

    // 2. 起点 / 终点 / 时长
    const double start_deg =
        inputDouble("请输入起点角度（deg，直接回车用默认值）：", default_start_deg);
    const double end_deg = inputDouble("请输入终点角度（deg）：", default_start_deg);
    const double duration_s = inputDouble("请输入完成时间（s，必须 > 0）：", 0.0);

    // 3. 限位与时长校验
    if (!(duration_s > 0.0)) {
        std::printf("[错误] 完成时间必须为正数，已取消\n");
        return 1;
    }
    if (start_deg < params.joint_position_min_deg || start_deg > params.joint_position_max_deg) {
        std::printf("[错误] 起点 %.2f deg 超出关节限位 [%.1f, %.1f] deg，已取消\n", start_deg,
                    params.joint_position_min_deg, params.joint_position_max_deg);
        return 1;
    }
    if (end_deg < params.joint_position_min_deg || end_deg > params.joint_position_max_deg) {
        std::printf("[错误] 终点 %.2f deg 超出关节限位 [%.1f, %.1f] deg，已取消\n", end_deg,
                    params.joint_position_min_deg, params.joint_position_max_deg);
        return 1;
    }

    const double start_rad = degToRad(start_deg);
    const double end_rad = degToRad(end_deg);
    const double delta_rad = end_rad - start_rad;

    // 4. 运动量预判（五次多项式峰值速度 = 1.875 × 平均速度）
    const double peak_joint_vel = std::fabs(delta_rad) * kQuinticPeakFactor / duration_s;
    const double peak_motor_vel = peak_joint_vel * params.motor_output_per_joint;
    std::printf("----------------------------------------\n");
    std::printf("  需转动      : %+.2f deg\n", end_deg - start_deg);
    std::printf("  关节峰值速度: %.3f rad/s（%.1f deg/s）\n", peak_joint_vel,
                radToDeg(peak_joint_vel));
    std::printf("  电机峰值速度: %.3f rad/s（MIT 上限 18 rad/s）\n", peak_motor_vel);
    if (peak_motor_vel > 18.0) {
        std::printf("[错误] 电机峰值速度 %.2f rad/s 超出 MIT 协议上限 18 rad/s，请延长时间或减小角度\n",
                    peak_motor_vel);
        return 1;
    }

    // 5. 生成轨迹
    std::vector<taihu::experiment::Row> rows =
        buildQuinticTrajectory(start_rad, end_rad, duration_s, params);

    const std::string trajectory_file =
        taihu::log_paths::mitTrajectoryFile(params.name + "_leg_tools_trajectory");
    if (writeTrajectoryCsv(trajectory_file, rows)) {
        std::printf("  轨迹已保存  : %s（%zu 点 / %.0f Hz）\n", trajectory_file.c_str(), rows.size(),
                    kTrajectorySampleHz);
    } else {
        std::printf("[警告] 轨迹文件写入失败：%s（不影响本次执行）\n", trajectory_file.c_str());
    }

    // 6. 组装 MIT 配置：以 Y/P 预设为底，再用该关节的真实参数覆盖
    taihu::MotorController::Config config = (params.joint_type == "P")
                                                ? taihu::MotorController::Config::pJoint()
                                                : taihu::MotorController::Config::yJoint();
    config.can_interface = params.can_interface;
    config.can_id = params.motor_id;
    config.motor_model = params.motor_model;
    config.motor_output_per_joint = params.motor_output_per_joint;
    config.command_scale = 1.0;
    config.feedback_source = taihu::MotorController::FeedbackSource::Motor;

    if (config.can_id == 0) {
        std::printf("[错误] 该关节的 motor_id 为 0，参数文档可能有误，已取消\n");
        return 1;
    }
    if (!(params.motor_output_per_joint > 0.0)) {
        std::printf("[错误] motor_output_per_joint 必须为正数，已取消\n");
        return 1;
    }
    if (params.kp_joint < 0.0 || params.kp_joint > 1000.0) {
        std::printf("[错误] kp_joint=%.2f 超出 MIT 协议 [0, 1000]，已取消\n", params.kp_joint);
        return 1;
    }
    if (params.kd_joint < 0.0 || params.kd_joint > 30.0) {
        std::printf("[错误] kd_joint=%.2f 超出 MIT 协议 [0, 30]，已取消\n", params.kd_joint);
        return 1;
    }

    const std::string log_file =
        taihu::log_paths::mitMeasurementFile(params.name + "_leg_tools_mit_log");

    // 7. dry-run 校验（不打开 CAN、不发帧）
    {
        taihu::MotorController dry(config);
        std::string error;
        if (!dry.runMitTrajectory(rows, std::string(), false, &error)) {
            std::printf("[错误] 轨迹参数校验失败：%s\n", error.c_str());
            return 1;
        }
    }
    std::printf("  日志文件    : %s\n", log_file.c_str());
    std::printf("----------------------------------------\n");
    std::printf("[提示] 轨迹参数校验通过（未打开 CAN、未发送任何帧）\n");
    char warning[256];
    std::snprintf(warning, sizeof warning,
                  "[警告] 继续将真实驱动电机运动 %.2f deg，请确认关节运动范围内无人、无障碍！",
                  end_deg - start_deg);
    if (!confirmYes(warning)) {
        std::printf("[信息] 已取消，未打开 CAN、未发送任何帧\n");
        return 0;
    }

    // 8. 真正执行
    taihu::MotorController controller(config);
    std::string error;
    const bool ok = controller.runMitTrajectory(rows, log_file, true, &error);
    if (!ok) {
        std::printf("[错误] 单关节控制失败：%s\n", error.c_str());
        return 1;
    }
    std::printf("[信息] 单关节控制完成，日志已写入 %s\n", log_file.c_str());
    return 0;
}

}  // namespace

int runJointMenu() {
    // 1. 定位参数文档
    const std::string params_path = locateParamsFile();
    if (params_path.empty()) {
        std::printf("[错误] 找不到参数文档 legs_joint_params.json\n");
        std::printf("        已依次尝试：%s\n", legs_single::describeParamsSearch().c_str());
        return 1;
    }
    std::printf("[信息] 参数文档：%s\n", params_path.c_str());

    legs_single::LegsConfig config;
    try {
        config = legs_single::loadLegsConfig(params_path);
        config.validate();
    } catch (const std::exception& exception) {
        std::printf("[错误] 参数文档加载失败：%s\n", exception.what());
        return 1;
    }

    // 2. 选关节
    printJointTable(config);
    const int index = inputInt("请选择要调试的关节序号（1~16，0 返回上一级）：", 0, 0, 16);
    if (index == 0) return 0;

    const auto joints = config.allJoints();
    if (static_cast<std::size_t>(index) > joints.size()) {
        std::printf("[错误] 序号 %d 超出范围\n", index);
        return 1;
    }
    const legs_single::JointParams& params = *joints[static_cast<std::size_t>(index) - 1];

    try {
        params.validate();
    } catch (const std::exception& exception) {
        std::printf("[错误] 关节 %s 参数自检失败：%s\n", params.name.c_str(), exception.what());
        return 1;
    }

    return runSingleJoint(params);
}

}  // namespace leg_tools