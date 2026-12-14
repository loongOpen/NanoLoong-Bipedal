cmake_minimum_required(VERSION 3.10)
SET(PROJECT_NAME navigation_task_tinker_usbcan)
PROJECT(${PROJECT_NAME})
find_package(Threads)
set( CMAKE_BUILD_TYPE "Release" )
set( CMAKE_CXX_FLAGS "-std=c++11 -O3  -pthread" )

# ── 仿真模式开关 (默认 OFF) ──
option(SIM "Enable simulation mode" OFF)
if(SIM)
    set(EXECUTABLE_OUTPUT_PATH ${PROJECT_BINARY_DIR})
    add_compile_definitions(SIM)
    message("=== 仿真模式 (SIM=ON) ===")
elseif(CMAKE_HOST_WIN32)
    # Windows 主机交叉编译 (run_cmake_clang.ps1): 产物输出到构建目录自身 (build-clang/)
    # Linux 主机 (WSL / toolchain.cmake) 仍输出到 ../build/ 部署目录
    set(EXECUTABLE_OUTPUT_PATH ${PROJECT_BINARY_DIR})
else()
    set(EXECUTABLE_OUTPUT_PATH ${PROJECT_BINARY_DIR}/../build)
endif()

include_directories( 
     "./build"
     "./inc"
     "/usr/local/include"
     
)

AUX_SOURCE_DIRECTORY(src DIR_SRCS)

ADD_EXECUTABLE(${PROJECT_NAME} ${DIR_SRCS})

add_subdirectory(yaml-cpp lib/ EXCLUDE_FROM_ALL)
target_link_libraries(${PROJECT_NAME} yaml-cpp)
#target_link_libraries(${PROJECT_NAME} wiringPi)





