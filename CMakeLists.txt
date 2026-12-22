cmake_minimum_required(VERSION 3.16)
project(TaiHu_motor_control LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# =====================================================================
# 目录约定
#   Motorctl_CAN/    电机控制类（MotorController / MIT 协议 / 轨迹打包）
#   MPTctl_BUS2CAN/  MPT 磁编码器控制类
#   tests/           所有带 main() 的控制与测试程序
#   Draw/            绘图脚本（图片输出到 Draw/pic/）
#   Data_logger/     运行数据（所有日志固定文件名、每次运行覆盖，archive/ 存历史）
#   tools/           辅助脚本
#   include/taihu/   基础设施头文件（CAN 抽象、日志、实验 IO 等）
#   src/             基础设施实现
# =====================================================================

# =====================================================================
# 核心库：CAN 驱动 + 电机控制 + 编码器 + 工具函数 + 日志
# =====================================================================
add_library(taihu_core STATIC
    src/socket_can.cpp                 # SocketCAN 驱动（鲲弘 KH-UCANFDX6-Mini，can0~can5）
    src/taihu_tools.cpp                # 工具函数封装（诊断/标零/旋转等）
    src/motor_logger.cpp               # 实时日志记录
    src/torque_sensor.cpp              # 坤维扭矩传感器（HIT-V2.0，可与电机共总线）
    Motorctl_CAN/motor_controller.cpp  # 电机控制类：位置/速度/电流/MIT-PT 全模式
    Motorctl_CAN/mit_protocol.cpp      # CRA 3040/5060 八字节 MIT/PT 协议
    Motorctl_CAN/trajectory_pack.cpp   # 轨迹打包：16 关节轨迹 → 16-ID CAN 帧（纯计算，无 IO）
    MPTctl_BUS2CAN/mpt_encoder.cpp     # 金钢 MPT 磁编码器（RS485，独立于 CAN 总线）
)
target_include_directories(taihu_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}          # 支持 "Motorctl_CAN/xxx.h"、"MPTctl_BUS2CAN/xxx.h"
)

# std::thread / std::mutex 需要 pthread。glibc 2.34 之前 libpthread 未并入 libc，
# 必须显式链接（RK3588 板端是 glibc 2.31，漏掉会出现 undefined reference to pthread_create）。
set(THREADS_PREFER_PTHREAD_FLAG ON)
find_package(Threads REQUIRED)
target_link_libraries(taihu_core PUBLIC Threads::Threads)

# =====================================================================
# 可执行目标（自动链接核心库）。二进制名与命令行用法保持不变。
# =====================================================================
function(taihu_add_executable name)
    add_executable(${name} ${ARGN})
    target_link_libraries(${name} PRIVATE taihu_core)
endfunction()

# —— 整机 / 多关节控制 ——
taihu_add_executable(taihu_singleleg_step_xCAN tests/taihu_singleleg_step_xCAN.cpp)
taihu_add_executable(taihu_single_motorctl_xCAN tests/taihu_single_motorctl_xCAN.cpp)
taihu_add_executable(taihu_keyboardctl tests/taihu_keyboardctl.cpp)
taihu_add_executable(walk_control_V1 tests/walk_control_V1.cpp)

# —— 电机维护与查询工具 ——
taihu_add_executable(taihu_motor_tools tests/taihu_motor_tools.cpp)
taihu_add_executable(taihu_motor_query tests/taihu_motor_query.cpp)
taihu_add_executable(taihu_motor_set_limits tests/taihu_motor_set_limits.cpp)

# —— 单电机 MIT/PT 八字节工具链（控制、轨迹生成） ——
taihu_add_executable(mit_motor_control tests/mit_motor_control.cpp)
taihu_add_executable(generate_mit_trajectory tests/generate_mit_trajectory.cpp)

# —— 关节端闭环：P 关节（电机 + 独立磁编码器） ——
# P1/P2 为两个独立关节，共用同一套控制逻辑，仅电机 CAN ID、轨迹/日志文件名、
# 关节端许可位置区间、前馈常数不同，故各自编译成独立可执行文件。
taihu_add_executable(p_joint_mit_test_P1 tests/p_joint_mit_test_P1.cpp)
taihu_add_executable(p_joint_mit_test_P2 tests/p_joint_mit_test_P2.cpp)
taihu_add_executable(y_joint_mit_control tests/y_joint_mit_control.cpp)
taihu_add_executable(p_joint_mit_control tests/p_joint_mit_control.cpp)

# —— P2 关节「纯电机端反馈」闭环测试（编码器不参与控制环，仅作对照） ——
# 与 p_joint_mit_test_P2 的唯一实质差别：控制环反馈由电机端 MIT 反馈
# 经 1:2 折算得到（位置/速度 ÷2、力矩 ×2，符号 joint_to_motor_sign），
# 编码器照常读取并写日志，但不再参与力矩计算，也不因它异常而停机。
taihu_add_executable(p2_motor_feedback_test tests/Ptests-1123/p2_motor_feedback_test.cpp)

# —— 关节端闭环：Y 关节（直驱，反馈只用电机内部 MIT 帧，不接外部编码器） ——
# 与 P 关节流程完全一致，仅反馈来源不同：直驱 motor_output_per_joint = 1.0，
# 电机减速箱输出端转角就是关节端转角，因此不需要 MPT 编码器、不需要标零。
taihu_add_executable(y_joint_mit_test_Y1 tests/y_joint_mit_test_Y1.cpp)
taihu_add_executable(y_joint_mit_test_Y2 tests/y_joint_mit_test_Y2.cpp)

# —— 传感器独立查看工具（与主控制程序共总线、互不干扰） ——
taihu_add_executable(taihu_torque_sensor tests/taihu_torque_sensor.cpp)
taihu_add_executable(taihu_mpt_encoder tests/taihu_mpt_encoder.cpp)
taihu_add_executable(taihu_encoder_can_bridge tests/taihu_encoder_can_bridge.cpp)

# —— 编码器 RTT 基准（只读：仅发 BUS 操作 00，不写 Flash、不发 CAN） ——
taihu_add_executable(encoder_rtt_bench tests/encoder_rtt_bench.cpp)
taihu_add_executable(mpt2mit_read_test tests/mpt2mit_read_test.cpp)

# —— 鲲弘 CAN 通道控制工具（纯 C，不依赖核心库） ——
# 用于手动打开/关闭指定 CAN 通道并配置波特率（需要 sudo 运行）
add_executable(kcanctl tests/kcanctl.c)
