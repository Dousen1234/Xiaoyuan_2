cmake_minimum_required(VERSION 3.16)
project(legs_single LANGUAGES CXX)

# ============================================================================
# 单腿臂四关节 MIT 闭环封装
#
# 与上级 legsAhands_ctl 工程并列、互不隶属：直接引用仓库里已有的底层源码，
# 不参与上级 CMakeLists.txt 的目标，也不会被上级 add_subdirectory 拉进来。
#
#   本目录                        : 本工程（参数层 / 总线层 / 关节闭环 / 日志 / 轨迹）
#   ../../../src/socket_can.cpp    : taihu::SocketCanInterface
#   ../../../Motorctl_CAN/         : MIT 协议打包 + 5 字节请求-应答
#   ../../../MPTctl_BUS2CAN/       : P 关节外挂编码器
# ============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

set(TAIHU_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/../../..)

# 封装本体做成静态库，主程序只要链接它。
add_library(legs_single STATIC
  json_lite.cpp
  joint_params.cpp
  can_bus.cpp
  joint_controller.cpp
  leg_controller.cpp
  joint_logger.cpp
  trajectory_source.cpp
  ${TAIHU_ROOT}/src/socket_can.cpp
  ${TAIHU_ROOT}/Motorctl_CAN/mit_protocol.cpp
  ${TAIHU_ROOT}/Motorctl_CAN/motor_controller.cpp
  ${TAIHU_ROOT}/MPTctl_BUS2CAN/mpt_encoder.cpp
)

# ★ 顶层根目录必须有：motor_controller.h 用的是 "Motorctl_CAN/..." 与 "taihu/..." 前缀。
# 本目录也要在列表里，主程序才能直接 #include "leg_controller.h"。
target_include_directories(legs_single PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}
  ${TAIHU_ROOT}
  ${TAIHU_ROOT}/include
)

find_package(Threads REQUIRED)
target_link_libraries(legs_single PUBLIC Threads::Threads)

# 参数文档跟着可执行文件放，运行时按相对路径找得到。
configure_file(legs_joint_params.json ${CMAKE_CURRENT_BINARY_DIR}/legs_joint_params.json COPYONLY)

# 离线自检：只走「参数 → 轨迹 → 日志」三层，不链接 CAN 层，绝不发帧。
add_executable(legs_single_dry_run dry_run_check.cpp)
target_link_libraries(legs_single_dry_run PRIVATE legs_single)

# 主测试程序：50Hz 轨迹回放 → 200Hz MIT 闭环 → 50Hz 状态回报 + 10Hz CSV 日志。
# 需要实机 CAN 与编码器串口，`--dry-run` 可在无硬件时先验证参数与轨迹链路。
add_executable(legs_single_main legs_single_main.cpp)
target_link_libraries(legs_single_main PRIVATE legs_single)

# ============================================================================
# 手爪侧：直接复用 HANDSS/Hands_ctl_NEW 的现有实现，一行都不改
#
#   手爪各文件内部全部用相对路径 include（"../tools/time_util.h" 之类），
#   所以这里只要把 HANDS_ROOT 加进 include 路径，一个目录就够。
#   ★ tools/cli_common.h 是 header-only inline，绝不能加进源文件列表。
# ============================================================================
set(HANDS_ROOT ${TAIHU_ROOT}/HANDS/Hands_ctl_NEW)

add_library(legs_claw_bridge STATIC
  ${HANDS_ROOT}/hands2can/claw_codec.cpp
  ${HANDS_ROOT}/hands2can/socket_can.cpp
  ${HANDS_ROOT}/hands_motorctl_module/claw_config.cpp
  ${HANDS_ROOT}/hands_motorctl_module/claw_controller.cpp
  ${HANDS_ROOT}/Data_logger/claw_logger.cpp
  ${HANDS_ROOT}/tools/time_util.cpp
)

target_include_directories(legs_claw_bridge PUBLIC ${HANDS_ROOT})
target_link_libraries(legs_claw_bridge PUBLIC Threads::Threads)

# 腿臂 + 手爪协同控制主程序：腿臂四关节（MIT 闭环）与三指手爪共用同一条 can0。
# 段时长写在代码里（--seg-seconds 可覆盖），`--dry-run` 只打印六段计划。
add_executable(legs_single_claw_main legs_single_claw_main.cpp)
target_link_libraries(legs_single_claw_main PRIVATE legs_single legs_claw_bridge)