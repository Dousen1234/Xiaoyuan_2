cmake_minimum_required(VERSION 3.16)
project(legsAhands_ctl LANGUAGES CXX)

# ============================================================================
# 腿臂 + 手爪 联合调试（第一阶段：1 个电机 + 1 个手爪挂在同一条 CAN 总线上）
#
# 本工程是【完全独立】的子工程：直接引用上级目录里已有的源码文件，
# 不参与上级 CMakeLists.txt 的 18 个目标，也不会被上级 add_subdirectory 拉进来。
#
#   本目录                     : 本工程
#   ../src/socket_can.cpp      : taihu::SocketCanInterface（电机侧 socket）
#   ../Motorctl_CAN/           : MIT 协议打包 + 5 字节请求-应答
#   ../HANDS/Hands_ctl_NEW/    : 手爪协议 / 控制器 / 日志
# ============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

set(TAIHU_ROOT ${CMAKE_CURRENT_SOURCE_DIR}/..)
set(HANDS_ROOT ${TAIHU_ROOT}/HANDS/Hands_ctl_NEW)

add_executable(leg_claw_cycle
  leg_claw_cycle.cpp
  ${TAIHU_ROOT}/src/socket_can.cpp
  ${TAIHU_ROOT}/Motorctl_CAN/mit_protocol.cpp
  ${TAIHU_ROOT}/Motorctl_CAN/motor_controller.cpp
  ${HANDS_ROOT}/hands2can/claw_codec.cpp
  ${HANDS_ROOT}/hands2can/socket_can.cpp
  ${HANDS_ROOT}/hands_motorctl_module/claw_config.cpp
  ${HANDS_ROOT}/hands_motorctl_module/claw_controller.cpp
  ${HANDS_ROOT}/Data_logger/claw_logger.cpp
  ${HANDS_ROOT}/tools/time_util.cpp
)

# ★ 顶层根目录必须有：motor_controller.h 用的是 "Motorctl_CAN/..." 与 "taihu/..." 前缀
target_include_directories(leg_claw_cycle PRIVATE
  ${TAIHU_ROOT}
  ${TAIHU_ROOT}/include
  ${HANDS_ROOT}
)

find_package(Threads REQUIRED)
target_link_libraries(leg_claw_cycle PRIVATE Threads::Threads)

install(TARGETS leg_claw_cycle RUNTIME DESTINATION bin)