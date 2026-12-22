cmake_minimum_required(VERSION 3.16)

project(Walking_System LANGUAGES C CXX)

# =============================================================================
#  Walking_System —— 单一 CMake 树
#
#  产物统一输出到：
#      build/bin/   可执行文件
#      build/lib/   静态库
#
#  静态库（6 个）
#      libleg.a      钛虎 CRA 关节模组 + 单腿四关节协同   （src/leg）
#      libmpt.a      金钢 MPT 磁编码器（RS485）           （src/mpt）
#      libhand.a     手爪                                （src/hand）
#      libtorque.a   坤维 HIT 扭矩传感器                  （src/torque）
#      libsystem.a   3588 上位机协议 + xlsx 读取（zlib）   （src/system）
#      libkunhong.a  鲲弘 USB2CAN —— 内核驱动，见文件末尾说明
#
#  编译期约束：源码里的裸名与目录前缀 include 全靠 WS_INCLUDE_DIRS 里那组根
#  逐级拼接命中。对外只有 include/taihu/ 一层；内部头（config / experiment_io /
#  taihu_tools / motor_logger / status_query / joint_logger / json_lite /
#  trajectory_source）随源码留在 src/leg/，用裸名引用。
# =============================================================================

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "构建类型" FORCE)
endif()

set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib")
set(CMAKE_RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin")

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall -Wextra")
set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -Wall -Wextra")

find_package(ZLIB REQUIRED)

# -----------------------------------------------------------------------------
#  include 根
#
#  对外 API 只暴露 include/taihu/（17 个头），内部头一律随源码留在 src/<库>/ 内，
#  由下面这些根兜住裸名引用。src/hand 的四个子目录单独成根，是为了让
#  "hands2can/xxx.h"、"Data_logger/xxx.h" 这类目录前缀写法能解析。
# -----------------------------------------------------------------------------
set(WS_INCLUDE_DIRS
    "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/leg"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/mpt"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/torque"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/system"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hand"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hand/Data_logger"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hand/hands2can"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hand/hands_motorctl_module"
    "${CMAKE_CURRENT_SOURCE_DIR}/src/hand/tools"
)

# 所有目标共用同一套 include 根
add_library(ws_includes INTERFACE)
target_include_directories(ws_includes INTERFACE ${WS_INCLUDE_DIRS})

# =============================================================================
#  静态库
# =============================================================================

# -------- libmpt.a ：MPT 磁编码器（最底层，无内部依赖）------------------------
add_library(taihu_mpt STATIC
    src/mpt/mpt_encoder.cpp
)
set_target_properties(taihu_mpt PROPERTIES OUTPUT_NAME mpt)
target_link_libraries(taihu_mpt PUBLIC ws_includes)

# -------- libleg.a ：钛虎电机 + 单腿四关节协同 --------------------------------
#  注意：joint_controller 依赖 mpt_encoder（关节端磁编码器），故 PUBLIC 依赖 taihu_mpt
add_library(taihu_leg STATIC
    src/leg/can_bus.cpp
    src/leg/socket_can.cpp
    src/leg/mit_protocol.cpp
    src/leg/trajectory_pack.cpp
    src/leg/trajectory_source.cpp
    src/leg/motor_controller.cpp
    src/leg/motor_logger.cpp
    src/leg/joint_controller.cpp
    src/leg/joint_logger.cpp
    src/leg/joint_params.cpp
    src/leg/json_lite.cpp
    src/leg/leg_controller.cpp
    src/leg/shared_rs485_port.cpp
    src/leg/taihu_tools.cpp
)
set_target_properties(taihu_leg PROPERTIES OUTPUT_NAME leg)
target_link_libraries(taihu_leg PUBLIC ws_includes taihu_mpt)

# -------- libhand.a ：手爪 ----------------------------------------------------
add_library(taihu_hand STATIC
    src/hand/hands2can/claw_codec.cpp
    src/hand/hands2can/socket_can.cpp
    src/hand/hands_motorctl_module/claw_config.cpp
    src/hand/hands_motorctl_module/claw_controller.cpp
    src/hand/Data_logger/claw_logger.cpp
    src/hand/tools/time_util.cpp
)
set_target_properties(taihu_hand PROPERTIES OUTPUT_NAME hand)
target_link_libraries(taihu_hand PUBLIC ws_includes)

# -------- libbringup.a ：单腿开机自检 ----------------------------------------------------
#  同时用到腿臂（LegController）与手爪（ClawController），所以单独成库，
#  避免把 taihu_hand 强塞给 taihu_leg 而污染「腿不依赖手爪」的分层。
add_library(taihu_bringup STATIC
    src/leg/leg_bringup.cpp
    src/leg/single_leg.cpp
    src/leg/data_logger.cpp
)
set_target_properties(taihu_bringup PROPERTIES OUTPUT_NAME bringup)
target_link_libraries(taihu_bringup PUBLIC ws_includes taihu_leg taihu_hand)

# -------- libtorque.a ：扭矩传感器 -------------------------------------------
add_library(taihu_torque STATIC
    src/torque/torque_sensor.cpp
)
set_target_properties(taihu_torque PROPERTIES OUTPUT_NAME torque)
target_link_libraries(taihu_torque PUBLIC ws_includes)

# -------- libsystem.a ：3588 上下位机协议 + xlsx 读取 -------------------------
add_library(taihu_system STATIC
    src/system/xlsx_reader.cpp
)
set_target_properties(taihu_system PROPERTIES OUTPUT_NAME system)
target_link_libraries(taihu_system PUBLIC ws_includes ZLIB::ZLIB)

# 便捷聚合目标：需要「全部核心库」的可执行直接链它就够
add_library(ws_core INTERFACE)
target_link_libraries(ws_core INTERFACE
    taihu_leg
    taihu_hand
    taihu_bringup
    taihu_torque
    taihu_system
)

# =============================================================================
#  可执行目标
# =============================================================================
function(ws_add_exe target)
  add_executable(${target} ${ARGN})
  target_link_libraries(${target} PRIVATE ws_core)
endfunction()

# -----------------------------------------------------------------------------
#  组 A —— /tools/leg 独立可执行（16 个）
#  说明：taihu_motor_tools / taihu_keyboardctl / taihu_single_motorctl_xCAN
#        三个蓝本已按封装要求并入 leg_tools 的 6 个源文件，不再单独出产。
# -----------------------------------------------------------------------------
ws_add_exe(leg_tools
    tools/leg/leg_tools.cpp
    tools/leg/leg_tools_keyboard.cpp
    tools/leg/leg_tools_bus.cpp
    tools/leg/leg_tools_trajectory.cpp
    tools/leg/leg_tools_joint.cpp
    tools/leg/leg_tools_common.cpp
)

ws_add_exe(taihu_singleleg_step_xCAN   tools/leg/taihu_singleleg_step_xCAN.cpp)
ws_add_exe(taihu_motor_query           tools/leg/taihu_motor_query.cpp)
ws_add_exe(taihu_motor_set_limits      tools/leg/taihu_motor_set_limits.cpp)
ws_add_exe(mit_motor_control           tools/leg/mit_motor_control.cpp)
ws_add_exe(generate_mit_trajectory     tools/leg/generate_mit_trajectory.cpp)
ws_add_exe(p_joint_mit_test_P1         tools/leg/p_joint_mit_test_P1.cpp)
ws_add_exe(p_joint_mit_test_P2         tools/leg/p_joint_mit_test_P2.cpp)
ws_add_exe(y_joint_mit_test_Y1         tools/leg/y_joint_mit_test_Y1.cpp)
ws_add_exe(y_joint_mit_test_Y2         tools/leg/y_joint_mit_test_Y2.cpp)
ws_add_exe(p2_motor_feedback_test      tools/leg/p2_motor_feedback_test.cpp)
ws_add_exe(p_joint_mit_control         tools/leg/p_joint_mit_control.cpp)
ws_add_exe(y_joint_mit_control         tools/leg/y_joint_mit_control.cpp)

# -----------------------------------------------------------------------------
#  组 B —— 原 legs_single 4 个
# -----------------------------------------------------------------------------
ws_add_exe(legs_single_dry_run         tools/leg/dry_run_check.cpp)
ws_add_exe(legs_single_main            tools/leg/legs_single_main.cpp)
ws_add_exe(legs_single_claw_main       tools/leg/legs_single_claw_main.cpp)
ws_add_exe(leg_claw_cycle              tools/leg/leg_claw_cycle.cpp)
ws_add_exe(legs_two_claw_readxlsx      tests/legs_two_claw_readxlsx.cpp)

# -----------------------------------------------------------------------------
#  组 C —— 原 3588_control 3 个（x3588_ui 按 Q10 不出产）
# -----------------------------------------------------------------------------
ws_add_exe(walk_control_V1             tools/system/walk_control_V1.cpp)
ws_add_exe(upper_control               tools/system/upper_control.cpp)
ws_add_exe(lower_control               tools/system/lower_control.cpp)
ws_add_exe(leg_goto_zero               tools/system/leg_goto_zero.cpp)

# -----------------------------------------------------------------------------
#  组 D —— /tools/mpt ：mpt_tools 交互集合 + 4 个单跑入口
#  mpt_tools 与 4 个模块同编一套源；单独入口需要 -DWS_MPT_STANDALONE 提供 main
# -----------------------------------------------------------------------------
add_executable(mpt_tools
    tools/mpt/mpt_tools.cpp
    tools/mpt/taihu_mpt_encoder.cpp
    tools/mpt/mpt2mit_read_test.cpp
    tools/mpt/encoder_rtt_bench.cpp
    tools/mpt/taihu_encoder_can_bridge.cpp
)
target_link_libraries(mpt_tools PRIVATE ws_core)

# 4 个单跑入口（与原顶层 CMake 的可执行名保持一致，便于直接调用）
# 每个入口 = 转发 main 的包装文件 + 该模块自身实现
foreach(pair
    "taihu_mpt_encoder:main_taihu_mpt_encoder.cpp:taihu_mpt_encoder.cpp"
    "mpt2mit_read_test:main_mpt2mit_read_test.cpp:mpt2mit_read_test.cpp"
    "encoder_rtt_bench:main_encoder_rtt_bench.cpp:encoder_rtt_bench.cpp"
    "taihu_encoder_can_bridge:main_taihu_encoder_can_bridge.cpp:taihu_encoder_can_bridge.cpp")
  string(REPLACE ":" ";" pair "${pair}")
  list(GET pair 0 _exe)
  list(GET pair 1 _wrap)
  list(GET pair 2 _impl)
  add_executable(${_exe}
      "tools/mpt/${_wrap}"
      "tools/mpt/${_impl}"
  )
  target_link_libraries(${_exe} PRIVATE ws_core)
endforeach()

# 带载读取链探针（自带 main 的单跑诊断工具；只读 BUS op=00，
# 复现主程序 drain→请求→6ms 接收路径 + 共享锁，检测陈旧帧/角度倒退）
ws_add_exe(encoder_load_probe tools/mpt/encoder_load_probe.cpp)

# -----------------------------------------------------------------------------
#  组 E —— /tools/hand ：手爪工具与自测
# -----------------------------------------------------------------------------
add_executable(claw_test
    tools/hand/claw_test.cpp
    tests/hand/test_grip.cpp
    tests/hand/test_jog.cpp
    tests/hand/test_monitor.cpp
    tests/hand/test_params.cpp
    tests/hand/test_positionctrl.cpp
    tests/hand/test_rotate.cpp
    tests/hand/test_seek_open.cpp
)
target_link_libraries(claw_test PRIVATE ws_core)

add_executable(claw_selftest
    tools/hand/claw_selftest.cpp
    tests/hand/selftest_codec.cpp
    tests/hand/selftest_logic.cpp
    tests/hand/selftest_position.cpp
    tests/hand/selftest_sim.cpp
)
target_link_libraries(claw_selftest PRIVATE ws_core)

ws_add_exe(claw_menu   tools/hand/claw_menu.cpp)
ws_add_exe(claw_demo   tools/hand/claw_demo.cpp)
ws_add_exe(claw_timing tests/hand/claw_timing.cpp)

# -----------------------------------------------------------------------------
#  组 F —— /tools/single_leg ：单腿自检 / 回零
# -----------------------------------------------------------------------------
ws_add_exe(single_leg_tools  tools/single_leg/single_leg_tools.cpp)

# -----------------------------------------------------------------------------
#  组 G —— /tools/torque
# -----------------------------------------------------------------------------
ws_add_exe(taihu_torque_sensor  tools/torque/taihu_torque_sensor.cpp)
ws_add_exe(torque_sensor_test   tests/torque_sensor_test.cpp)

# -----------------------------------------------------------------------------
#  组 H —— 鲲弘通道控制（纯 C，不链任何核心库）
# -----------------------------------------------------------------------------
add_executable(kcanctl tools/kunhong/kcanctl.c)
target_link_libraries(kcanctl PRIVATE ws_includes)

# =============================================================================
#  libkunhong.a / kcan.ko 说明
#  src/kunhong/driver/ 是 Linux 内核模块源码（kcan_main.c、kcanfd_*.c 等），
#  使用内核 Kbuild 体系编译，不能由本 CMake 树产出 .a。请用鲲弘自带脚本：
#      sudo bash src/kunhong/build.sh
#  产出 kcan.ko 并由 dkms.conf / kcan.conf 负责开机加载。
#  用户态入口 kcanctl（上文组 H）已在 build/bin 中。
# =============================================================================
if(BUILD_KUNHONG_FW_TOOL)
  add_executable(kcan_fw_tool src/kunhong/tools/fw_tool/kcan_fw_tool.c)
endif()