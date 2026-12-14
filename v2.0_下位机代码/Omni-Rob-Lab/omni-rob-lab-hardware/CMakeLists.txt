cmake_minimum_required(VERSION 3.10)
SET(PROJECT_NAME hardware_task_tinker_usbcan_o)
PROJECT(${PROJECT_NAME})

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_BUILD_TYPE "Release")
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3 -pthread")
set(EXECUTABLE_OUTPUT_PATH ${PROJECT_BINARY_DIR})

find_package(Boost COMPONENTS system)

include_directories(
     "/usr/local/include"
     "./build"
     "./inc"
     "./motors/Hand"
     "./motors/Servo"
     "./motors/Gripper/Gripper_sdk/inc"
     "./third_parts/serial/include"
)

# 主程序源文件
AUX_SOURCE_DIRECTORY(src            DIR_SRCS)
AUX_SOURCE_DIRECTORY(drivers        DIR_DRV)
AUX_SOURCE_DIRECTORY(motors         DIR_MOTOR)
AUX_SOURCE_DIRECTORY(motors/BLDC    DIR_BLDC)
AUX_SOURCE_DIRECTORY(motors/Gripper DIR_GRIPPER)
AUX_SOURCE_DIRECTORY(motors/Hand    DIR_HAND)
AUX_SOURCE_DIRECTORY(motors/Servo   DIR_SERVO)
AUX_SOURCE_DIRECTORY(sensors        DIR_SENSOR)
AUX_SOURCE_DIRECTORY(remote         DIR_REMOTE)

ADD_EXECUTABLE(${PROJECT_NAME}
    ${DIR_SRCS} ${DIR_DRV}
    ${DIR_MOTOR} ${DIR_BLDC} ${DIR_GRIPPER} ${DIR_HAND} ${DIR_SERVO}
    ${DIR_SENSOR} ${DIR_REMOTE}
)

# 灵巧手 O6：启用 Linux SocketCAN 实现
target_compile_definitions(${PROJECT_NAME} PRIVATE LINKERHAND_HAS_LINUX_CAN=1)

# 仿真模式开关 (默认 OFF，源码中用 #ifdef SIM 控制)
option(SIM "Enable MuJoCo simulation mode" OFF)

# 仿真机器人选择 (仅 SIM=ON 时有效)
# 可选值: RLBOYV3, RLBOYV2, Lingloong, TinkerV32, TinkerV4, TinkerV4W, Mini, MiniFull (可扩展)
set(SIM_ROBOT "RLBOYV3" CACHE STRING "Robot model for simulation (RLBOYV3, RLBOYV2, Lingloong, TinkerV32, TinkerV4, TinkerV4W, Mini, MiniFull, ...)")

if(SIM)
    target_compile_definitions(${PROJECT_NAME} PRIVATE SIM)

    # MuJoCo C 头文件和库 (从 pip 安装的 mujoco 包中获取)
    # 自动检测 Python 版本
    execute_process(
        COMMAND python3 -c "import sys; print(f'{sys.version_info.major}.{sys.version_info.minor}')"
        OUTPUT_VARIABLE PYTHON_VERSION
        OUTPUT_STRIP_TRAILING_WHITESPACE
    )
    set(MUJOCO_PY_DIR "$ENV{HOME}/.local/lib/python${PYTHON_VERSION}/site-packages/mujoco")
    
    # 如果路径不存在，尝试搜索其他 Python 版本
    if(NOT EXISTS "${MUJOCO_PY_DIR}")
        file(GLOB PYTHON_DIRS "$ENV{HOME}/.local/lib/python*/site-packages/mujoco")
        foreach(DIR ${PYTHON_DIRS})
            if(EXISTS "${DIR}/libmujoco.so" OR EXISTS "${DIR}/libmujoco.so.3")
                set(MUJOCO_PY_DIR "${DIR}")
                break()
            endif()
        endforeach()
    endif()
    
    message(STATUS "MuJoCo path: ${MUJOCO_PY_DIR}")
    include_directories("${MUJOCO_PY_DIR}/include")
    link_directories("${MUJOCO_PY_DIR}")

    # 仿真源文件: 通用代码 + 机器人配置
    set(SIM_DIR "sim_test/${SIM_ROBOT}")
    set(SIM_COMMON_DIR "sim_test/common")
    # 机器人名拼错时给出明确报错, 而不是让编译卡在 "robot_config.h not found"
    if(NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/${SIM_DIR}/robot_config.h")
        message(FATAL_ERROR
            "Simulation robot '${SIM_ROBOT}' not found: ${SIM_DIR}/robot_config.h missing.\n"
            "可选值: RLBOYV3 | RLBOYV2 | Lingloong | TinkerV32 | TinkerV4 | TinkerV4W | Mini | MiniFull")
    endif()
    message(STATUS "Simulation robot: ${SIM_ROBOT} (common + ${SIM_DIR})")

    # 添加仿真源文件 (通用代码在 common/, 机器人配置在 ${SIM_DIR}/)
    target_sources(${PROJECT_NAME} PRIVATE
        ${SIM_COMMON_DIR}/mujoco_sim_thread.cpp
        ${SIM_COMMON_DIR}/sim_feedback.cpp
        ${SIM_COMMON_DIR}/sim_control.cpp
    )
    # include 路径: 机器人目录优先 (robot_config.h), 然后 common/ 目录
    target_include_directories(${PROJECT_NAME} PRIVATE ${SIM_DIR} ${SIM_COMMON_DIR})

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
            # 尝试系统库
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

# serial / yaml-cpp 静态链入；仅 gripper_sdk 为动态库
set(BUILD_SHARED_LIBS OFF)
add_subdirectory(third_parts/serial output EXCLUDE_FROM_ALL)
target_link_libraries(${PROJECT_NAME} serial)

add_subdirectory(third_parts/yaml-cpp lib/ EXCLUDE_FROM_ALL)
target_link_libraries(${PROJECT_NAME} yaml-cpp)

set(BUILD_SHARED_LIBS ON)
add_subdirectory(motors/Gripper/Gripper_sdk EXCLUDE_FROM_ALL)
set(BUILD_SHARED_LIBS OFF)
target_link_libraries(${PROJECT_NAME} gripper_sdk)

# 部署：与可执行文件同目录加载 libgripper_sdk.so
set_target_properties(${PROJECT_NAME} PROPERTIES
    BUILD_RPATH "$ORIGIN"
    INSTALL_RPATH "$ORIGIN")

install(TARGETS ${PROJECT_NAME} RUNTIME DESTINATION .)
