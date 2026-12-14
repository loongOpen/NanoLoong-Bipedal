set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# set(CMAKE_C_COMPILER "/usr/bin/aarch64-linux-gnu-gcc-9" CACHE PATH "C compiler")
# set(CMAKE_CXX_COMPILER "/usr/bin/aarch64-linux-gnu-g++-9" CACHE PATH "C compiler")
set(CMAKE_C_COMPILER "/usr/bin/aarch64-linux-gnu-gcc-9")
set(CMAKE_CXX_COMPILER "/usr/bin/aarch64-linux-gnu-g++-9")

# 设置查找规则：交叉编译时只在目标系统路径查找库和头文件，不搜索宿主机 x86 路径
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)