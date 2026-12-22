cmake_minimum_required(VERSION 3.16)
project(Walking_System_test1206 CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

set(CMAKE_RUNTIME_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
set(CMAKE_ARCHIVE_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/lib)

include_directories(include src/drivers)

# ── 驱动层（拷贝改写自 Walking_System，namespace ws / hands2can）──
add_library(ws_drivers STATIC
  src/drivers/socket_can.cpp
  src/drivers/mit_protocol.cpp
  src/drivers/mpt_encoder.cpp
  src/drivers/json_lite.cpp
  src/drivers/can_bus.cpp
  src/drivers/claw_codec.cpp
)

# ── URDF 刚体动力学（Pinocchio ABI 库，--dyn-model urdf）──
# cmeel 前缀（third_party/pyenv 内 pinocchio 4.1）：Boost 1.90 与系统
# urdfdom 的 1.83 不可全局混布 → 独立 SHARED，运行时 dlopen RTLD_LOCAL。
set(CMEEL_PREFIX ${CMAKE_SOURCE_DIR}/third_party/pyenv/lib/python3.12/site-packages/cmeel.prefix)
set(WS_RIGID_LIBS "")
if(EXISTS ${CMEEL_PREFIX}/lib/libpinocchio_default.so)
  add_library(ws_rigid SHARED src/core/rigid_model_abi.cpp)
  target_compile_options(ws_rigid PRIVATE -O2)
  target_compile_definitions(ws_rigid PRIVATE
    BOOST_MPL_LIMIT_LIST_SIZE=30 BOOST_MPL_LIMIT_VECTOR_SIZE=30
    BOOST_MPL_CFG_NO_PREPROCESSED_HEADERS
    BOOST_FUSION_INVOKE_MAX_ARITY=12
    PINOCCHIO_ENABLE_TEMPLATE_INSTANTIATION
    PINOCCHIO_WITH_URDFDOM
    PINOCCHIO_URDFDOM_HEADERS_MAJOR_VERSION=3
    PINOCCHIO_URDFDOM_HEADERS_MINOR_VERSION=0
    PINOCCHIO_URDFDOM_HEADERS_PATCH_VERSION=0)
  target_include_directories(ws_rigid PRIVATE
    ${CMEEL_PREFIX}/include ${CMEEL_PREFIX}/include/eigen3
    /opt/ros/jazzy/include/urdfdom_headers)
  target_link_directories(ws_rigid PRIVATE ${CMEEL_PREFIX}/lib)
  target_link_libraries(ws_rigid PRIVATE
    pinocchio_default pinocchio_parsers boost_filesystem urdfdom_model)
  set_target_properties(ws_rigid PROPERTIES
    BUILD_RPATH ${CMEEL_PREFIX}/lib INSTALL_RPATH ${CMEEL_PREFIX}/lib
    LIBRARY_OUTPUT_DIRECTORY ${CMAKE_BINARY_DIR}/bin)
  set(WS_RIGID_LIBS ws_rigid)
  message(STATUS "URDF rigid model enabled (Pinocchio cmeel)")
else()
  message(STATUS "URDF rigid model disabled (cmeel.prefix not found)")
endif()

# ── 核心三模块 ──
add_library(ws_core STATIC
  src/core/kinematics.cpp
  src/core/config.cpp
  src/core/gait_solver.cpp
  src/core/dyn_solver.cpp
  src/core/rigid_model.cpp
  src/core/mit_ctl.cpp
)
target_link_libraries(ws_core PUBLIC ws_drivers ${CMAKE_DL_LIBS})
target_compile_definitions(ws_core PRIVATE RIGID_LIB_DIR="${CMAKE_BINARY_DIR}/bin")
# ws_rigid 仅运行时 dlopen，不参与链接；但构建顺序需保证产物存在
if(WS_RIGID_LIBS)
  add_dependencies(ws_core ws_rigid)
endif()

# ── 后端 ──
add_library(ws_sim STATIC src/sim/sim_backend.cpp)
target_include_directories(ws_sim PRIVATE src/sim)
target_link_libraries(ws_sim PUBLIC ws_core)

add_library(ws_real STATIC src/real/real_backend.cpp)
target_include_directories(ws_real PRIVATE src/real)
target_link_libraries(ws_real PUBLIC ws_core)

# ── MuJoCo 后端（third_party/mujoco 固定 3.3.5；--backend mujoco）──
set(MJ_DIR ${CMAKE_SOURCE_DIR}/third_party/mujoco)
if(EXISTS ${MJ_DIR}/libmujoco.so)
  add_library(mujoco SHARED IMPORTED)
  set_target_properties(mujoco PROPERTIES
    IMPORTED_LOCATION ${MJ_DIR}/libmujoco.so
    INTERFACE_INCLUDE_DIRECTORIES ${MJ_DIR}/include)
  find_package(glfw3 QUIET)
  set(MJ_SOURCES src/mujoco/mujoco_backend.cpp)
  if(glfw3_FOUND)
    list(APPEND MJ_SOURCES src/mujoco/mj_viewer.cpp)
  endif()
  add_library(ws_mujoco STATIC ${MJ_SOURCES})
  target_include_directories(ws_mujoco PRIVATE src ${MJ_DIR}/include)
  target_link_libraries(ws_mujoco PUBLIC ws_core mujoco)
  if(glfw3_FOUND)
    target_link_libraries(ws_mujoco PUBLIC glfw)
    target_compile_definitions(ws_mujoco PUBLIC WS_WITH_VIEWER)
  endif()
  set(WS_MUJOCO_LIBS ws_mujoco)
  set(WS_MUJOCO_DEFS WS_WITH_MUJOCO)
  message(STATUS "MuJoCo backend enabled (viewer=${glfw3_FOUND})")
else()
  set(WS_MUJOCO_LIBS "")
  set(WS_MUJOCO_DEFS "")
  message(STATUS "MuJoCo backend disabled (third_party/mujoco/libmujoco.so not found)")
endif()

find_package(Threads REQUIRED)

# ── 主程序 ──
add_executable(ws_walk src/app/main.cpp src/app/calib_runner.cpp)
# ws_core 引用后端工厂、后端又引用 ws_core：静态库循环依赖，用组包裹
target_link_libraries(ws_walk PRIVATE
  -Wl,--start-group ws_sim ws_real ${WS_MUJOCO_LIBS} ws_core ws_drivers -Wl,--end-group
  Threads::Threads)
if(WS_MUJOCO_DEFS)
  target_compile_definitions(ws_walk PRIVATE ${WS_MUJOCO_DEFS})
  target_include_directories(ws_walk PRIVATE src)
  set_target_properties(ws_walk PROPERTIES
    BUILD_RPATH ${MJ_DIR} INSTALL_RPATH ${MJ_DIR})
endif()

# ── 测试 ──
enable_testing()
add_executable(ws_tests tests/test_main.cpp)
target_link_libraries(ws_tests PRIVATE
  -Wl,--start-group ws_sim ws_real ${WS_MUJOCO_LIBS} ws_core ws_drivers -Wl,--end-group
  Threads::Threads)
if(WS_MUJOCO_DEFS)
  set_target_properties(ws_tests PROPERTIES
    BUILD_RPATH ${MJ_DIR} INSTALL_RPATH ${MJ_DIR})
endif()
add_test(NAME ws_tests COMMAND ws_tests)
# ── 手爪固件 RAM 参数在线读写（临时测试用，支持通道 0 全局参数）──
# 只读引用原项目已编译的 libhand.a 与头文件，不改原项目任何文件。
set(WS_ORIG_DIR "/home/sheng/workspaces/Walking_System" CACHE PATH
    "原项目根（只读引用 libhand.a 与手爪头文件）")
if(EXISTS "${WS_ORIG_DIR}/build/lib/libhand.a")
  add_executable(claw_param_set tools/hand/claw_param_set.cpp)
  target_include_directories(claw_param_set PRIVATE
    "${WS_ORIG_DIR}/src/hand/hands_motorctl_module"
    "${WS_ORIG_DIR}/src/hand/hands2can"
    "${WS_ORIG_DIR}/src/hand/Data_logger"
    "${WS_ORIG_DIR}/src/hand/tools")
  target_link_libraries(claw_param_set PRIVATE
    "${WS_ORIG_DIR}/build/lib/libhand.a" Threads::Threads)
else()
  message(STATUS "claw_param_set disabled (原项目 libhand.a 未编译: ${WS_ORIG_DIR})")
endif()
