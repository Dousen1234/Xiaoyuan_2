cmake_minimum_required(VERSION 3.16)
project(ws_ident LANGUAGES CXX)

# 只编译通用辨识运行器，链接 Walking_System 已构建的 libleg.a / libmpt.a。
# 刻意不改动 Walking_System 的 CMakeLists.txt 与源码（铁律）。
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()

set(WS_ROOT "/home/sheng/workspaces/Walking_System" CACHE PATH "Walking_System 根目录")

set(WS_INCLUDES
    "${WS_ROOT}/include"
    "${WS_ROOT}/src"
    "${WS_ROOT}/src/leg"
    "${WS_ROOT}/src/mpt"
)

add_executable(ident_runner ident_runner.cpp)
target_include_directories(ident_runner PRIVATE ${WS_INCLUDES})
target_link_libraries(ident_runner PRIVATE
    "${WS_ROOT}/build/lib/libleg.a"
    "${WS_ROOT}/build/lib/libmpt.a"
    pthread
)
