# toolchain-arm64-linux.cmake — Linux 本机交叉编译 ARM64
#
# 用法:
#   cmake -DCMAKE_TOOLCHAIN_FILE=../toolchain-arm64-linux.cmake ..
#
# 前提: sudo apt install gcc-aarch64-linux-gnu g++-aarch64-linux-gnu

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

set(CMAKE_C_COMPILER aarch64-linux-gnu-gcc)
set(CMAKE_CXX_COMPILER aarch64-linux-gnu-g++)

# 查找规则: 交叉编译时只在目标系统路径查找
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# pthread 已合并到 libc
set(CMAKE_HAVE_LIBC_PTHREAD 1 CACHE INTERNAL "Have pthread in libc")
set(THREADS_HAVE_PTHREAD_ARG 0 CACHE INTERNAL "")
set(CMAKE_USE_PTHREADS_INIT 1 CACHE INTERNAL "")
