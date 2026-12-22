# =============================================================================
#  Hands_ctl_NEW —— 手爪控制库与测试程序
#
#  分层：
#    hands2can               纯协议编解码 + CAN 传输层（无状态、可离线单测）
#    hands_motorctl_module   电机控制主类 ClawController + 纯逻辑 position_ctrl_logic
#    Data_logger             CSV 记录器
#    tools                   时间/中断等公共工具
#    tests                   各功能测试程序与离线自测
# =============================================================================
cmake_minimum_required(VERSION 3.16)
project(hands_ctl_new LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "构建类型" FORCE)
endif()

add_compile_options(-Wall -Wextra -Wpedantic)

# ---------------------------------------------------------------- 核心库
add_library(hands_core STATIC
  hands2can/claw_codec.cpp
  hands2can/socket_can.cpp
  hands_motorctl_module/claw_config.cpp
  hands_motorctl_module/claw_controller.cpp
  Data_logger/claw_logger.cpp
  tools/time_util.cpp
)

target_include_directories(hands_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR})

find_package(Threads REQUIRED)
target_link_libraries(hands_core PUBLIC Threads::Threads)

# ---------------------------------------------------------------- 测试程序
#  统一用这个函数加可执行文件，保证都链到 hands_core。
function(hands_add_executable name)
  add_executable(${name} ${ARGN})
  target_link_libraries(${name} PRIVATE hands_core)
endfunction()

# 离线自测（不需要任何硬件）
hands_add_executable(selftest_codec    tests/selftest_codec.cpp)
hands_add_executable(selftest_logic    tests/selftest_logic.cpp)
hands_add_executable(selftest_position tests/selftest_position.cpp)
hands_add_executable(selftest_sim      tests/selftest_sim.cpp)

# 需要真实硬件的测试（默认构建，但绝不自动执行）
hands_add_executable(test_positionctrl tests/test_positionctrl.cpp)
hands_add_executable(test_rotate       tests/test_rotate.cpp)
hands_add_executable(test_jog          tests/test_jog.cpp)
hands_add_executable(test_seek_open    tests/test_seek_open.cpp)
hands_add_executable(test_grip         tests/test_grip.cpp)
hands_add_executable(test_monitor      tests/test_monitor.cpp)
hands_add_executable(test_params       tests/test_params.cpp)

# 交互式菜单工具（数字键选择 5 项功能）
hands_add_executable(claw_menu         tools/claw_menu.cpp)

# 交付演示程序（开机自检 + 交互式开合 + 参数打印 + CSV 日志）
hands_add_executable(claw_demo         tests/hands_pay/claw_demo.cpp)
