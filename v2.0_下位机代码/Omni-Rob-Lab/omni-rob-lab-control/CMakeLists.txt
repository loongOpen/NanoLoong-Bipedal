cmake_minimum_required(VERSION 3.10)
SET(PROJECT_NAME control_task_arm_usbcan)
PROJECT(${PROJECT_NAME})

set( CMAKE_BUILD_TYPE "Release" )
add_compile_options(-fPIC)
add_compile_definitions(__USE_SINGLE_PRECISION__)

# 判断是否为交叉编译 (arm64) — 必须提前定义，供后续 Eigen / 库路径判断使用
if(NOT DEFINED CMAKE_TOOLCHAIN_FILE)
    set(IS_CROSS_COMPILE FALSE)
    message("=== 本机原生编译 (x86_64) ===")
else()
    set(IS_CROSS_COMPILE TRUE)
    message("=== Linux arm64 交叉编译 ===")
endif()

# Eigen: 优先使用项目自带的完整版本 (loong_utility/eigen3)，其次系统版本
if(EXISTS "${CMAKE_SOURCE_DIR}/loong_utility/eigen3")
    set(EIGEN3_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/loong_utility/eigen3")
    message("=== 使用项目自带 Eigen: loong_utility/eigen3 ===")
elseif(EXISTS "/usr/include/eigen3")
    set(EIGEN3_INCLUDE_DIR "/usr/include/eigen3")
    message("=== 使用系统 Eigen: /usr/include/eigen3 ===")
else()
    set(EIGEN3_INCLUDE_DIR "${CMAKE_SOURCE_DIR}/eigen")
    message("=== 使用项目自带 Eigen (不完整): eigen ===")
endif()
INCLUDE_DIRECTORIES(${EIGEN3_INCLUDE_DIR})
set( CMAKE_BUILD_TYPE "Release" )
# quill (Log::logClass) 需要 C++17
set( CMAKE_CXX_FLAGS "-std=c++17 -O3 -pthread" )
if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -pthread")
else()
    set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -rdynamic")
endif()
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_BINARY_DIR})
set(LIBRARY_OUTPUT_PATH ${PROJECT_BINARY_DIR})
set(CMAKE_COLOR_MAKEFILE ON)

#>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>from openloong start>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>>
set(dirUtil "${CMAKE_CURRENT_SOURCE_DIR}/loong_utility")
set(allInc ${dirUtil} ${dirUtil}/eigen3 ${dirUtil}/quill)
# 第三方.h
set(incPreFix ${CMAKE_SOURCE_DIR}/loong_ctrl/third_party/include)
file(GLOB children RELATIVE ${incPreFix} ${incPreFix}/*)
foreach(child ${children})
        if(IS_DIRECTORY ${incPreFix}/${child})
                list(APPEND allInc ${incPreFix}/${child})
        endif()
endforeach()
# 项目.h
set(srcPreFix ${CMAKE_SOURCE_DIR}/loong_ctrl/src)
file(GLOB children RELATIVE ${srcPreFix} ${srcPreFix}/*)
foreach(child ${children})
        if(IS_DIRECTORY ${srcPreFix}/${child})
                list(APPEND allInc ${srcPreFix}/${child})
        endif()
endforeach()

include_directories(${allInc})

# ================================
# 仿真模式开关 (默认 OFF，源码中用 #ifdef SIM 控制)
option(SIM "Enable MuJoCo simulation mode" OFF)

if(IS_CROSS_COMPILE)
    # arm64 硬件部署模式
    link_directories("${CMAKE_CURRENT_SOURCE_DIR}/loong_ctrl/third_party/lib_lin_arm64")
    link_directories("${CMAKE_CURRENT_SOURCE_DIR}/loong_ctrl/third_party/lib_lin_arm64/cuda")
    link_directories("${CMAKE_CURRENT_SOURCE_DIR}/loong_ctrl/third_party/lib_lin_arm64/onnxruntime")
    set(lite lite_arm64)
else()
    # 本机编译：使用 x86_64 库
    set(LIB_X64_DIR "${CMAKE_CURRENT_SOURCE_DIR}/loong_ctrl/third_party/lib_lin_x64")
    if(EXISTS "${LIB_X64_DIR}")
        link_directories("${LIB_X64_DIR}")
        link_directories("${LIB_X64_DIR}/onnxruntime")
        message("=== 使用 x86_64 第三方库: ${LIB_X64_DIR} ===")
    else()
        message(WARNING "未找到 lib_lin_x64 目录，请先执行: bash setup_x64_libs.sh")
    endif()
    set(lite lite_x64)
endif()
# ================================
# 设置 RPATH 为相对于可执行文件的 ./lib_files 目录
set(CMAKE_INSTALL_RPATH "$ORIGIN;$ORIGIN/lib_files")
set(CMAKE_BUILD_WITH_INSTALL_RPATH TRUE)
set(CMAKE_SKIP_BUILD_RPATH FALSE)
# 确保 CMake 使用指定的 RPATH
set(CMAKE_INSTALL_RPATH_USE_LINK_PATH TRUE)

file(GLOB utilFiles ${dirUtil}/*.cpp)
add_library(util STATIC ${utilFiles})
target_link_libraries(util quill pthread)
# -----------
if(SIM)
    # 仿真模式: 使用真实 onnx.cpp，排除其他 RL 文件
    set(srcFiles "./loong_ctrl/src/rl/onnx.cpp")
    set(onnxLibs onnxruntime)
    message("=== 仿真模式: 使用真实 ONNX 推理 ===")
else()
    # 硬件模式: 编译所有 RL 源文件，排除 stub
    file(GLOB_RECURSE srcFiles "./loong_ctrl/src/*.cpp")
    list(FILTER srcFiles EXCLUDE REGEX "lite_stub\\.cpp$")
    set(onnxLibs onnxruntime)
endif()

set(all_lite_sources ${srcFiles})
add_library(${lite} SHARED ${all_lite_sources})

set(coreLibs util)
target_link_libraries(${lite} ${coreLibs} ${onnxLibs} pthread)


include_directories(
     "./inc"
     "./math_inc"
     "./vmc_inc"
     "./qpOASES/include"
     "./rbdl_src/urdf"
     "./rbdl_src/rbdl"
     "./rbdl_src/model"
     "./rbdl_src/common_utils"
     "/usr/local/include"
)

link_directories("/usr/local/lib")
include_directories("/usr/local/include")

if(IS_CROSS_COMPILE)
    include_directories("/home/pi/Downloads/cross-gcc/aarch64-linux-gnu/include")
    include_directories("/home/pi/Downloads/boost_cross/include")
endif()

find_package(Boost COMPONENTS system QUIET)
if(Boost_FOUND)
    include_directories(${Boost_INCLUDE_DIRS})
endif()

AUX_SOURCE_DIRECTORY(src DIR_SRCS)
AUX_SOURCE_DIRECTORY(math_src DIR_SRCS1)
AUX_SOURCE_DIRECTORY(vmc_src DIR_SRCS2)
# 注意: 用 CONFIGURE_DEPENDS 让 CMake 能感知 gait_src 下新增/删除的 .cpp
# 否则旧 build 目录（增量编译）会继续用陈旧的源文件列表，
# 导致新增策略文件未参与编译 → undefined reference to `Gait_RL_Update_x'
file(GLOB DIR_SRCS3 CONFIGURE_DEPENDS "gait_src/*.cpp")
AUX_SOURCE_DIRECTORY(Param DIR_SRCS4)
AUX_SOURCE_DIRECTORY(rbdl_src/urdf  DIR_SRCS6)
AUX_SOURCE_DIRECTORY(rbdl_src/rbdl  DIR_SRCS7)
AUX_SOURCE_DIRECTORY(rbdl_src/model DIR_SRCS8)
AUX_SOURCE_DIRECTORY(rbdl_src/common_utils DIR_SRCS9)

# 为 rl_lingloong_onnx.cpp 设置 RL SDK 观测维度编译定义
set_source_files_properties(gait_src/rl_lingloong_onnx.cpp PROPERTIES COMPILE_DEFINITIONS "RL_SDK_OBS_DIM=71")

ADD_EXECUTABLE(${PROJECT_NAME} ${DIR_SRCS} ${DIR_SRCS1} ${DIR_SRCS2} ${DIR_SRCS3} ${DIR_SRCS4} ${DIR_SRCS6} ${DIR_SRCS7} ${DIR_SRCS8} ${DIR_SRCS9})
target_link_libraries(${PROJECT_NAME} ${lite})

set(CMAKE_COLOR_MAKEFILE ON)
set(CMAKE_CXX_STANDARD 17)

add_subdirectory(qpOASES lib/qpOASES EXCLUDE_FROM_ALL)
target_link_libraries(${PROJECT_NAME} qpOASES)

add_subdirectory(yaml-cpp lib/yaml-cpp EXCLUDE_FROM_ALL)
target_link_libraries(${PROJECT_NAME} yaml-cpp)

set(CMAKE_INSTALL_PREFIX ../../build_arm)
install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION .)
install(TARGETS ${lite} LIBRARY DESTINATION ./lib_files)

if(IS_CROSS_COMPILE)
    #安装 libonnxruntime.so.1.21.0 到 build/lib_files
    install(FILES ${CMAKE_CURRENT_SOURCE_DIR}/loong_ctrl/third_party/lib_lin_arm64/onnxruntime/libonnxruntime.so.1.21.0
            DESTINATION ./lib_files)

    # 创建符号链接
    install(CODE "
        execute_process(COMMAND ${CMAKE_COMMAND} -E create_symlink
            libonnxruntime.so.1.21.0 libonnxruntime.so.1
            WORKING_DIRECTORY ${CMAKE_INSTALL_PREFIX}/lib_files)
        execute_process(COMMAND ${CMAKE_COMMAND} -E create_symlink
            libonnxruntime.so.1 libonnxruntime.so
            WORKING_DIRECTORY ${CMAKE_INSTALL_PREFIX}/lib_files)
    ")
elseif(NOT SIM)
    # 本机编译（非仿真）：复制 onnxruntime
    set(ONNXRT_X64 "${CMAKE_CURRENT_SOURCE_DIR}/loong_ctrl/third_party/lib_lin_x64/onnxruntime")
    if(EXISTS "${ONNXRT_X64}")
        file(GLOB ONNXRT_FILES "${ONNXRT_X64}/libonnxruntime.so*")
        foreach(F ${ONNXRT_FILES})
            install(FILES ${F} DESTINATION ./lib_files)
        endforeach()
    endif()
endif()

# ── MuJoCo 仿真模式 ──────────────────────────────────────────
if(SIM)
    target_compile_definitions(${PROJECT_NAME} PRIVATE SIM)

    # MuJoCo C 头文件和库 (从 pip 安装的 mujoco 包中获取)
    set(MUJOCO_PY_DIR "$ENV{HOME}/.local/lib/python3.8/site-packages/mujoco")
    if(NOT EXISTS "${MUJOCO_PY_DIR}")
        # 尝试通过 python3 动态查找
        execute_process(
            COMMAND python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))"
            OUTPUT_VARIABLE MUJOCO_PY_DIR
            OUTPUT_STRIP_TRAILING_WHITESPACE
            ERROR_QUIET)
    endif()

    if(MUJOCO_PY_DIR AND EXISTS "${MUJOCO_PY_DIR}")
        include_directories("${MUJOCO_PY_DIR}/include")
        link_directories("${MUJOCO_PY_DIR}")
        message(STATUS "MuJoCo path: ${MUJOCO_PY_DIR}")
    else()
        message(FATAL_ERROR "MuJoCo not found. Install: pip3 install mujoco")
    endif()

    # 添加仿真源文件 (如果存在)
    if(EXISTS "${CMAKE_SOURCE_DIR}/sim_test/mujoco_sim_thread.cpp")
        target_sources(${PROJECT_NAME} PRIVATE
            sim_test/mujoco_sim_thread.cpp
            sim_test/robot_config.cpp
        )
        target_include_directories(${PROJECT_NAME} PRIVATE sim_test)
    endif()

    # 链接 MuJoCo 共享库
    find_library(MUJOCO_LIB mujoco HINTS "${MUJOCO_PY_DIR}")
    if(MUJOCO_LIB)
        target_link_libraries(${PROJECT_NAME} ${MUJOCO_LIB})
        message(STATUS "MuJoCo found: ${MUJOCO_LIB}")
    else()
        message(FATAL_ERROR "MuJoCo library not found. Install: pip3 install mujoco")
    endif()

    # 链接 GLFW (MuJoCo 可视化需要)
    find_package(glfw3 QUIET)
    if(glfw3_FOUND)
        target_link_libraries(${PROJECT_NAME} glfw)
        message(STATUS "GLFW found via cmake config")
    else()
        find_library(GLFW_LIB glfw HINTS "${MUJOCO_PY_DIR}")
        if(GLFW_LIB)
            target_link_libraries(${PROJECT_NAME} ${GLFW_LIB})
            message(STATUS "GLFW found: ${GLFW_LIB}")
        else()
            find_library(GLFW_LIB glfw3)
            if(GLFW_LIB)
                target_link_libraries(${PROJECT_NAME} ${GLFW_LIB})
                message(STATUS "GLFW3 found: ${GLFW_LIB}")
            else()
                message(WARNING "GLFW not found, viewer disabled at runtime")
            endif()
        endif()
    endif()
endif()
