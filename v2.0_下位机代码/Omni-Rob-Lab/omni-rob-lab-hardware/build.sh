#!/bin/bash
# build.sh — Linux 编译脚本
#
# 用法:
#   bash build.sh                          # ARM64 硬件模式 (交叉编译, 部署到 Odroid)
#   bash build.sh --sim                    # x86_64 仿真模式 (默认 RLBOYV3)
#   bash build.sh --sim=RLBOYV3            # 仿真 RLBOYV3 机器人
#   bash build.sh --sim=Lingloong          # 仿真 Lingloong 机器人
#   bash build.sh --sim=TinkerV32          # 仿真 TinkerV32 机器人
#   bash build.sh --sim=TinkerV4           # 仿真 TinkerV4 机器人 (Tinker-SDU 双足)
#   bash build.sh --sim=TinkerV4W          # 仿真 TinkerV4W 机器人 (Tinker-SDU 轮足)
#   bash build.sh --sim=Mini               # 仿真 Mini 机器人 (RLBoy mini v1 双足)
#   bash build.sh --sim=MiniFull           # 仿真 MiniFull 机器人 (Mini 20DOF 全自由度版: 腿+腰+颈+双臂)
#   bash build.sh --clean                  # 清除重建

set -e

# ── 颜色 ──────────────────────────────────────────────────────
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# ── 参数解析 ──────────────────────────────────────────────────
SIM=OFF
SIM_ROBOT="RLBOYV3"  # 默认仿真机器人
CLEAN=0
for arg in "$@"; do
    case "$arg" in
        --sim)       SIM=ON  ;;
        --sim=*)     SIM=ON; SIM_ROBOT="${arg#*=}" ;;
        --clean)     CLEAN=1 ;;
        *)           echo "未知参数: $arg"; exit 1 ;;
    esac
done

# ── 路径 ──────────────────────────────────────────────────────
WS="$(cd "$(dirname "$0")" && pwd)"

# 构建目录命名
# --sim → x86_64 仿真 (build_sim/)
# 默认 → ARM64 硬件 (build_arm/)
if [ "$SIM" = "ON" ]; then
    BD="$WS/build_sim"
    LABEL="x86_64 SIM"
    ARM=OFF
else
    BD="$WS/build_arm"
    LABEL="ARM64 HW"
    ARM=ON
fi

# ── 清除重建 ──────────────────────────────────────────────────
if [ "$CLEAN" -eq 1 ] && [ -d "$BD" ]; then
    echo -e "${YELLOW}清除构建目录: $BD${NC}"
    rm -rf "$BD"
fi

mkdir -p "$BD"

# ── MuJoCo 依赖检查（仿真模式）──────────────────────────────
if [ "$SIM" = "ON" ]; then
    # 自动检测 Python 版本并查找 MuJoCo
    PYTHON_VERSION=$(python3 -c 'import sys; print(f"{sys.version_info.major}.{sys.version_info.minor}")')
    MUJOCO_DIR="$HOME/.local/lib/python${PYTHON_VERSION}/site-packages/mujoco"
    
    # 如果默认路径找不到，尝试搜索所有 Python 版本
    if [ ! -d "$MUJOCO_DIR" ]; then
        MUJOCO_DIR=$(find "$HOME/.local/lib" -type d -name "mujoco" -path "*/site-packages/mujoco" 2>/dev/null | head -1)
    fi
    
    if [ -z "$MUJOCO_DIR" ] || [ ! -d "$MUJOCO_DIR" ]; then
        echo -e "${RED}错误: MuJoCo 库未找到${NC}"
        echo "  请先安装: pip3 install mujoco -i https://pypi.tuna.tsinghua.edu.cn/simple"
        exit 1
    fi
    
    MUJOCO_SO="$MUJOCO_DIR/libmujoco.so"
    MUJOCO_REAL=$(ls "$MUJOCO_DIR"/libmujoco.so.* 2>/dev/null | head -1)

    if [ ! -f "$MUJOCO_REAL" ]; then
        echo -e "${RED}错误: MuJoCo 动态库文件缺失${NC}"
        echo "  目录: $MUJOCO_DIR"
        exit 1
    fi

    # 自动创建软链接
    if [ ! -f "$MUJOCO_SO" ]; then
        echo -e "${YELLOW}创建软链接: libmujoco.so -> $(basename "$MUJOCO_REAL")${NC}"
        ln -sf "$(basename "$MUJOCO_REAL")" "$MUJOCO_SO"
    fi
    
    echo -e "${GREEN}✓ MuJoCo 已找到: $MUJOCO_DIR${NC}"
fi

# ── CMake Configure ───────────────────────────────────────────
echo -e "${CYAN}=== CMake Configure [$LABEL] ===${NC}"

# 构建 CMake 参数
CMAKE_ARGS="-S $WS -B $BD -DSIM=$SIM -DSIM_ROBOT=$SIM_ROBOT -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON"

# ARM 交叉编译时添加 toolchain
if [ "$ARM" = "ON" ]; then
    CMAKE_ARGS="$CMAKE_ARGS -DCMAKE_TOOLCHAIN_FILE=$WS/toolchain-arm64-linux.cmake"
fi

cmake $CMAKE_ARGS

if [ $? -ne 0 ]; then
    echo -e "${RED}CMake 配置失败！${NC}"
    exit 1
fi

# ── Build ─────────────────────────────────────────────────────
NPROC=$(nproc)
echo ""
echo -e "${CYAN}=== 编译 (j$NPROC) ===${NC}"
cmake --build "$BD" -j"$NPROC"

if [ $? -eq 0 ]; then
    echo ""
    echo -e "${GREEN}编译成功！${NC}"
    echo -e "${YELLOW}产物:${NC}"
    find "$BD" -name "hardware_task_tinker_usbcan_o" -o -name "*.so" | \
        sed "s|$BD|  .|" | sort
else
    echo -e "${RED}编译存在错误${NC}"
    exit 1
fi
