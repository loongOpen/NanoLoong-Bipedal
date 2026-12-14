# aarch64 交叉编译镜像 (Ubuntu 20.04)
# 构建: docker build -t aarch64-builder-2004 -f Dockerfile .
# 使用: bash build_docker.sh

FROM ubuntu:20.04

ENV DEBIAN_FRONTEND=noninteractive

# 配置多架构 apt 源：amd64 用 archive/security，arm64 用 ports
RUN dpkg --add-architecture arm64 && \
    rm -f /etc/apt/sources.list && \
    echo "deb [arch=amd64] http://archive.ubuntu.com/ubuntu/ focal main restricted universe multiverse" > /etc/apt/sources.list && \
    echo "deb [arch=amd64] http://archive.ubuntu.com/ubuntu/ focal-updates main restricted universe multiverse" >> /etc/apt/sources.list && \
    echo "deb [arch=amd64] http://security.ubuntu.com/ubuntu/ focal-security main restricted universe multiverse" >> /etc/apt/sources.list && \
    echo "deb [arch=arm64] http://ports.ubuntu.com/ubuntu-ports/ focal main restricted universe multiverse" >> /etc/apt/sources.list && \
    echo "deb [arch=arm64] http://ports.ubuntu.com/ubuntu-ports/ focal-updates main restricted universe multiverse" >> /etc/apt/sources.list && \
    echo "deb [arch=arm64] http://ports.ubuntu.com/ubuntu-ports/ focal-security main restricted universe multiverse" >> /etc/apt/sources.list && \
    apt-get update && \
    apt-get install -y --no-install-recommends \
        gcc-9-aarch64-linux-gnu \
        g++-9-aarch64-linux-gnu \
        binutils-aarch64-linux-gnu \
        cmake \
        make \
        pkg-config \
        libboost-system-dev:arm64 \
        libudev-dev:arm64 \
    && rm -rf /var/lib/apt/lists/*

# 仓库里的 toolchain-arm64-linux.cmake 使用不带版本号的编译器名（宿主机 22.04 写法），
# focal 镜像只装了带版本号的 -9，这里补软链接让两种写法都能用
RUN ln -sf /usr/bin/aarch64-linux-gnu-gcc-9 /usr/bin/aarch64-linux-gnu-gcc && \
    ln -sf /usr/bin/aarch64-linux-gnu-g++-9 /usr/bin/aarch64-linux-gnu-g++

WORKDIR /workspace
