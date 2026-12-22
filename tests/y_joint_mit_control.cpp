#include <filesystem>
#include <iostream>
#include <string>

#include "Motorctl_CAN/motor_controller.h"
#include "taihu/experiment_io.h"
#include "taihu/log_paths.h"

namespace {
namespace settings {
// 固定轨迹名：Data_logger/trajectories/y_joint_trajectory.csv（每次覆盖）
const std::string trajectory = "y_joint_trajectory";
// 固定日志：Data_logger/measurements/y_joint_mit_log.csv（每次覆盖）
const std::string log_name = "y_joint_mit_log";
const std::string can_interface = "can0";
constexpr unsigned motor_id = 1;
constexpr double command_scale = 1.0;
}

void usage() {
    std::cout << "Y关节 MIT 控制封装\n"
              << "默认只做轨迹和参数检查；加 --execute 才访问 CAN。\n"
              << "轨迹固定读 " << taihu::log_paths::mitTrajectoryFile(settings::trajectory) << "\n"
              << "日志固定写 " << taihu::log_paths::mitMeasurementFile(settings::log_name)
              << "，每次运行覆盖上一份\n"
              << "  --can can0 --id N  覆盖 CAN 配置\n"
              << "  --scale S          指令缩放系数，默认 1\n"
              << "  --execute          现场确认后执行并输入 RUN\n";
}
}

int main(int argc, char** argv) {
    taihu::MotorController::Config config = taihu::MotorController::Config::yJoint();
    config.can_interface = settings::can_interface;
    config.can_id = settings::motor_id;
    config.command_scale = settings::command_scale;
    bool execute = false;

    try {
        for (int i = 1; i < argc; ++i) {
            const std::string arg = argv[i];
            auto next = [&]() -> std::string {
                if (++i >= argc) throw std::runtime_error("缺少参数值：" + arg);
                return argv[i];
            };
            if (arg == "--help" || arg == "-h") { usage(); return 0; }
            if (arg == "--execute") execute = true;
            else if (arg == "--can") config.can_interface = next();
            else if (arg == "--id") config.can_id = static_cast<unsigned>(std::stoul(next()));
            else if (arg == "--scale") config.command_scale = std::stod(next());
            else throw std::runtime_error("未知参数：" + arg);
        }
        const std::string trajectory =
            taihu::log_paths::mitTrajectoryFile(settings::trajectory);
        taihu::MotorController controller(config);
        const auto rows = controller.loadTrajectory(trajectory);
        std::cout << "Y关节 MIT：电机型号 3040，电机减速比 101，CAN="
                  << config.can_interface << " ID=" << config.can_id << "\n"
                  << "反馈源：电机自身 MIT 反馈；关节端编码器暂未启用\n"
                  << "轨迹：" << trajectory << "，" << rows.back().t
                  << " s，指令系数=" << config.command_scale << "\n";
        if (!execute) {
            std::cout << "dry-run：未打开 CAN、未发送指令\n";
            return 0;
        }
        std::cout << "即将解抱闸运动：CAN=" << config.can_interface
                  << " ID=" << config.can_id
                  << "；确认机械安全后输入 RUN：" << std::flush;
        std::string confirm;
        std::getline(std::cin, confirm);
        if (confirm != "RUN") {
            std::cout << "已取消，未打开 CAN\n";
            return 2;
        }
        const std::string log_path =
            taihu::experiment::overwrite(
                taihu::log_paths::mitMeasurementFile(settings::log_name)).string();
        std::string error;
        const bool ok = controller.runMitTrajectory(rows, log_path, true, &error);
        if (!ok) {
            std::cerr << "Y关节 MIT 控制失败：" << error << "\n";
            return 1;
        }
        std::cout << "Y关节 MIT 控制完成，日志：" << log_path << "\n";
        return 0;
    } catch (const std::exception& exception) {
        std::cerr << exception.what() << '\n';
        return 1;
    }
}

