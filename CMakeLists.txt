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

# ── 核心三模块 ──
add_library(ws_core STATIC
  src/core/kinematics.cpp
  src/core/config.cpp
  src/core/gait_solver.cpp
  src/core/dyn_solver.cpp
  src/core/mit_ctl.cpp
)
target_link_libraries(ws_core PUBLIC ws_drivers)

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