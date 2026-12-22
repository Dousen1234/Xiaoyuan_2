cmake_minimum_required(VERSION 3.16)
project(ws_bench LANGUAGES CXX)

# 可视化调试工作台的实时桥。刻意不改动 Walking_System 的 CMakeLists / 源码（铁律），
# 只链接它已构建好的 libleg.a / libmpt.a。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

set(WS_ROOT "/home/sheng/workspaces/Walking_System" CACHE PATH "Walking_System 根目录")

add_executable(ws_bridge ws_bridge.cpp)
target_include_directories(ws_bridge PRIVATE
    "${WS_ROOT}/include"
    "${WS_ROOT}/src"
    "${WS_ROOT}/src/leg"
    "${WS_ROOT}/src/mpt"
)
target_link_libraries(ws_bridge PRIVATE
    "${WS_ROOT}/build/lib/libleg.a"
    "${WS_ROOT}/build/lib/libmpt.a"
    pthread
)
