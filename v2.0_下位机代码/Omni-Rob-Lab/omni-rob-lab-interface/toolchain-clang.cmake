# Clang 交叉编译 toolchain (aarch64-linux-gnu)
# 用于在 Windows + MSYS2 环境下交叉编译 ARM64 Linux 程序
# (参考 hardware_task_usbcan_o 项目已验证的方案)
#
# 用法:
#   powershell -ExecutionPolicy Bypass -File setup_sysroot.ps1    # 首次:准备 sysroot
#   powershell -ExecutionPolicy Bypass -File run_cmake_clang.ps1  # 编译
#
# 或手动:
#   cmake -G Ninja -DCMAKE_TOOLCHAIN_FILE=toolchain-clang.cmake -B build-clang -S .

set(CMAKE_SYSTEM_NAME Linux)
set(CMAKE_SYSTEM_PROCESSOR aarch64)

# MSYS2 Clang 编译器路径
set(CMAKE_C_COMPILER "C:/msys64/mingw64/bin/clang.exe")
set(CMAKE_CXX_COMPILER "C:/msys64/mingw64/bin/clang++.exe")

# 交叉编译目标三元组（Clang 用此确定 ABI 和系统调用约定）
set(CMAKE_C_COMPILER_TARGET aarch64-linux-gnu)
set(CMAKE_CXX_COMPILER_TARGET aarch64-linux-gnu)

# sysroot 路径（包含 ARM64 系统库和头文件，由 setup_sysroot.ps1 生成）
# 与 Windows 交叉编译的构建目录/产物统一放在 build-clang/ 下
set(SYSROOT_DIR "${CMAKE_CURRENT_LIST_DIR}/build-clang/sysroot")
set(CMAKE_SYSROOT ${SYSROOT_DIR})
set(CMAKE_FIND_ROOT_PATH ${SYSROOT_DIR})

# 查找规则：交叉编译时只在目标系统路径查找库和头文件
set(CMAKE_FIND_ROOT_PATH_MODE_PROGRAM NEVER)
set(CMAKE_FIND_ROOT_PATH_MODE_LIBRARY ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_INCLUDE ONLY)
set(CMAKE_FIND_ROOT_PATH_MODE_PACKAGE ONLY)

# 链接器：使用 lld（支持跨平台链接 ARM64 ELF）
set(GCC_LIB_PATH "${SYSROOT_DIR}/usr/lib/gcc/aarch64-linux-gnu/9")
# -lstackchk: 提供 __stack_chk_guard / __pointer_chk_guard_local (ld-linux 运行时提供)
# --whole-archive: 强制提取 stub (否则 lld 在无未定义符号时不提取)
# --allow-shlib-undefined: 允许动态库引用 ld-linux 内部符号
set(CMAKE_EXE_LINKER_FLAGS_INIT "--target=aarch64-linux-gnu -fuse-ld=lld -L${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu -L${SYSROOT_DIR}/lib/aarch64-linux-gnu -L${GCC_LIB_PATH} -static-libgcc -lc_nonshared -Wl,--whole-archive -lstackchk -Wl,--no-whole-archive -Wl,--allow-shlib-undefined")
set(CMAKE_SHARED_LINKER_FLAGS_INIT "--target=aarch64-linux-gnu -fuse-ld=lld -L${SYSROOT_DIR}/usr/lib/aarch64-linux-gnu -L${SYSROOT_DIR}/lib/aarch64-linux-gnu -L${GCC_LIB_PATH} -static-libgcc -lc_nonshared -Wl,--whole-archive -lstackchk -Wl,--no-whole-archive -Wl,--allow-shlib-undefined")

# glibc 2.31 中 pthread 已合并到 libc，无需单独链接
set(CMAKE_HAVE_LIBC_PTHREAD 1 CACHE INTERNAL "Have pthread in libc")
set(CMAKE_THREAD_LIBS_INIT "" CACHE INTERNAL "Threads library")
set(THREADS_HAVE_PTHREAD_ARG 0 CACHE INTERNAL "")
set(CMAKE_USE_PTHREADS_INIT 1 CACHE INTERNAL "")
