#!/bin/bash
# build.sh — omni-rob-lab-interface 编译脚本
#
# 用法:
#   bash build.sh              # 默认 arm64 交叉编译（硬件部署）
#   bash build.sh --sim        # 仿真模式（本机原生编译）
#   bash build.sh --native     # 本机原生编译（非仿真）
#   bash build.sh --clean      # 清除重建
#   bash build.sh --sim --clean  # 清除重建（仿真模式）

set -e

# ── 颜色 ──────────────────────────────────────────────────────
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# ── 参数解析 ──────────────────────────────────────────────────
SIM=OFF
CLEAN=0
NATIVE=0
for arg in "$@"; do
    case "$arg" in
        --sim)    SIM=ON; NATIVE=1 ;;
        --clean)  CLEAN=1 ;;
        --native) NATIVE=1 ;;
        *)        echo "未知参数: $arg"; exit 1 ;;
    esac
done

# ── 路径 ──────────────────────────────────────────────────────
WS="$(cd "$(dirname "$0")" && pwd)"
if [ "$SIM" = "ON" ]; then
    BD="$WS/build_sim"
    LABEL="SIM (仿真模式)"
elif [ "$NATIVE" -eq 1 ]; then
    BD="$WS/build_native"
    LABEL="NATIVE (本机 x86_64)"
else
    BD="$WS/build_arm"
    LABEL="HW (arm64 交叉编译)"
fi

# ── 清除重建 ──────────────────────────────────────────────────
if [ "$CLEAN" -eq 1 ] && [ -d "$BD" ]; then
    echo -e "${YELLOW}清除构建目录: $BD${NC}"
    rm -rf "$BD"
fi

mkdir -p "$BD"

# ── CMake Configure ───────────────────────────────────────────
echo -e "${CYAN}=== CMake Configure [$LABEL] ===${NC}"

if [ "$NATIVE" -eq 1 ]; then
    # 本机原生编译：不使用交叉编译工具链
    CMAKE_ARGS=(
        -S "$WS" -B "$BD"
        -DCMAKE_BUILD_TYPE=Release
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    )
else
    # arm64 交叉编译
    TOOLCHAIN="$WS/toolchain.cmake"
    if [ ! -f "$TOOLCHAIN" ]; then
        # 尝试使用 control 项目的 toolchain
        CTRL_TOOLCHAIN="$WS/../omni-rob-lab-control/toolchain.cmake"
        if [ -f "$CTRL_TOOLCHAIN" ]; then
            TOOLCHAIN="$CTRL_TOOLCHAIN"
        else
            echo -e "${RED}错误: 未找到 toolchain.cmake${NC}"
            echo "  请在项目根目录创建 toolchain.cmake，或执行 bash build.sh --native"
            exit 1
        fi
    fi
    CMAKE_ARGS=(
        -S "$WS" -B "$BD"
        -DCMAKE_TOOLCHAIN_FILE="$TOOLCHAIN"
        -DCMAKE_BUILD_TYPE=Release
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    )
fi

if [ "$SIM" = "ON" ]; then
    CMAKE_ARGS+=(-DSIM=ON)
fi

cmake "${CMAKE_ARGS[@]}"

if [ $? -ne 0 ]; then
    echo -e "${RED}CMake 配置失败！${NC}"
    exit 1
fi

# ── Build ─────────────────────────────────────────────────────
NPROC=$(nproc)
echo ""
echo -e "${CYAN}=== 编译 (-j$NPROC) ===${NC}"
cmake --build "$BD" -j"$NPROC"

if [ $? -eq 0 ]; then
    echo ""
    echo -e "${GREEN}✓ 编译成功！${NC}"
    echo -e "${YELLOW}产物:${NC}"
    find "$BD" -maxdepth 2 \( -name "navigation_task_*" -o -name "*.so" \) -type f | \
        sed "s|$BD|  .|" | sort
    if [ -f "$BD/navigation_task_tinker_usbcan" ]; then
        echo -e "  可执行文件: $BD/navigation_task_tinker_usbcan"
    fi
else
    echo -e "${RED}✗ 编译存在错误${NC}"
    exit 1
fi

# ── 仿真模式提示 ──────────────────────────────────────────────
if [ "$SIM" = "ON" ]; then
    echo ""
    echo -e "${GREEN}════════════════════════════════════════${NC}"
    echo -e "${GREEN}  仿真模式编译完成！${NC}"
    echo -e "${GREEN}  运行仿真: bash run_sim.sh${NC}"
    echo -e "${GREEN}════════════════════════════════════════${NC}"
fi
