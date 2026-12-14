# aarch64 交叉编译镜像 (Ubuntu 20.04 focal)
# 构建: docker build -t control-task-arm64:focal-gcc9 -f Dockerfile .
# 使用: bash build_docker.sh
#
# 目标机是 Ubuntu 20.04 (glibc 2.31)。宿主机 Ubuntu 22.04 上的交叉编译器
# sysroot 是 glibc 2.35 / GLIBCXX_3.4.29，直接编译出的程序在目标机会报
# "GLIBC_2.32/2.34 not found"，所以必须在 focal 环境里用真正的 gcc-9 编译。

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive

# focal 已转 EOL，archive 源偶发抖动，apt-get update 重试三次
RUN for i in 1 2 3; do apt-get update && break || sleep 5; done; \
    apt-get install -y --no-install-recommends \
        gcc-9-aarch64-linux-gnu \
        g++-9-aarch64-linux-gnu \
        binutils-aarch64-linux-gnu \
        cmake \
        make \
        pkg-config \
        libboost-dev \
    && rm -rf /var/lib/apt/lists/*

# rbdl_src/urdf/*.h 需要 <boost/shared_ptr.hpp> 这类纯头文件依赖，
# 所以只装 amd64 的 libboost-dev（头文件与架构无关），不装 arm64 boost 库。

# toolchain.cmake 里写死了 /usr/bin/aarch64-linux-gnu-gcc-9（绝对路径）；
# 这里再补一组不带版本号的别名，兼容其它 toolchain 写法
RUN ln -sf /usr/bin/aarch64-linux-gnu-gcc-9 /usr/bin/aarch64-linux-gnu-gcc && \
    ln -sf /usr/bin/aarch64-linux-gnu-g++-9 /usr/bin/aarch64-linux-gnu-g++

WORKDIR /workspace
