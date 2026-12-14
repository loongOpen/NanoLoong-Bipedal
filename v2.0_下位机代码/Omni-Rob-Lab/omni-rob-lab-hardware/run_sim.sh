#!/bin/bash
# run_sim.sh — 启动 MuJoCo 仿真
#
# 用法:
#   bash run_sim.sh                          # 默认 RLBOYV3, 打开可视化
#   bash run_sim.sh --robot=Lingloong        # 指定机器人
#   bash run_sim.sh --robot=TinkerV32        # 指定机器人 (12DOF 双足)
#   bash run_sim.sh --robot=TinkerV4         # 指定机器人 (10DOF 双足 Tinker-SDU)
#   bash run_sim.sh --robot=TinkerV4W        # 指定机器人 (10DOF 轮足, 轮子用 set_t 驱动)
#   bash run_sim.sh --robot=Mini             # 指定机器人 (10DOF 双足 RLBoy mini v1)
#   bash run_sim.sh --robot=MiniFull         # 指定机器人 (20DOF 全自由度版: 腿+腰+颈+双臂)
#   bash run_sim.sh --robot=RLBOYV3 --no-viewer  # 无头模式
#   bash run_sim.sh --no-build               # 跳过编译直接运行
#
# 前提: 已执行 bash build.sh --sim=<机器人>

set -e

# ── 颜色 ──────────────────────────────────────────────────────
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# ── 参数解析 ──────────────────────────────────────────────────
VIEWER=1
DO_BUILD=1
ROBOT="RLBOYV3"  # 默认机器人
for arg in "$@"; do
    case "$arg" in
        --robot=*)   ROBOT="${arg#*=}" ;;
        --no-viewer) VIEWER=0          ;;
        --no-build)  DO_BUILD=0        ;;
        *)           echo "未知参数: $arg"; exit 1 ;;
    esac
done

# ── 路径 ──────────────────────────────────────────────────────
WS="$(cd "$(dirname "$0")" && pwd)"
BIN="$WS/build_sim/hardware_task_tinker_usbcan_o"
MUJOCO_DIR="$HOME/.local/lib/python3.8/site-packages/mujoco"
GRIPPER_SO="$WS/build_sim/motors/Gripper/Gripper_sdk"

# 机器人配置目录
ROBOT_DIR="$WS/sim_test/$ROBOT"

# ── 检查机器人目录 ──────────────────────────────────────────────
if [ ! -d "$ROBOT_DIR" ]; then
    echo -e "${RED}错误: 机器人目录不存在: $ROBOT_DIR${NC}"
    echo "  可用机器人:"
    ls -1 "$WS/sim_test" | grep -vE "^(common|Param)$" | sed 's/^/    /'
    exit 1
fi

# ── 检查是否需要重新编译 (机器人切换检测) ──────────────────────
# 真相来源: CMakeCache.txt 中实际配置的 SIM_ROBOT
# (不再依赖独立标记文件, 避免 IDE 自动配置/直接调用 build.sh 导致标记失同步,
#  进而出现"二进制是 A 机器人, 却按 B 机器人加载模型"的错配)
BUILD_DIR="$WS/build_sim"
CACHED_ROBOT=""
if [ -f "$BUILD_DIR/CMakeCache.txt" ]; then
    CACHED_ROBOT=$(grep -E "^SIM_ROBOT:STRING=" "$BUILD_DIR/CMakeCache.txt" \
        | head -1 | cut -d= -f2-)
fi

# 校验状态: 0=一致 (增量编译即可), 1=需全量重编译
NEED_REBUILD=0
if [ -z "$CACHED_ROBOT" ]; then
    NEED_REBUILD=1
elif [ "$ROBOT" != "$CACHED_ROBOT" ]; then
    NEED_REBUILD=1
elif [ ! -f "$BIN" ]; then
    NEED_REBUILD=1
fi

if [ "$DO_BUILD" -eq 1 ]; then
    if [ "$NEED_REBUILD" -eq 1 ]; then
        if [ -z "$CACHED_ROBOT" ]; then
            echo -e "${YELLOW}未检测到已配置的构建目录，开始全量编译 [$ROBOT]${NC}"
        else
            echo -e "${YELLOW}检测到机器人切换: $CACHED_ROBOT -> $ROBOT${NC}"
        fi
        echo -e "${CYAN}=== 全量重新编译 [$ROBOT] ===${NC}"
        bash "$WS/build.sh" --sim=$ROBOT --clean
    else
        echo -e "${CYAN}=== 增量编译 [$ROBOT] ===${NC}"
        cmake --build "$BUILD_DIR" -j$(nproc) 2>&1 | tail -3
    fi
    echo ""
elif [ "$NEED_REBUILD" -eq 1 ]; then
    # --no-build 但配置不匹配: 不编译, 但必须告警, 否则会加载错误模型
    echo -e "${RED}警告: 当前二进制配置的机器人是 [$CACHED_ROBOT], 而本次请求 [$ROBOT]${NC}"
    echo -e "${RED}      跳过编译直接运行会导致模型与关节名错配!${NC}"
    echo -e "${YELLOW}      请去掉 --no-build 重新运行, 或先执行: bash build.sh --sim=$ROBOT --clean${NC}"
    echo ""
fi

# ── 拷贝仿真配置文件 ──────────────────────────────────────────
mkdir -p "$BUILD_DIR"

# 拷贝 param_sim.yaml
if [ -f "$ROBOT_DIR/param_sim.yaml" ]; then
    cp -f "$ROBOT_DIR/param_sim.yaml" "$BUILD_DIR/"
    echo -e "${CYAN}已拷贝: param_sim.yaml${NC}"
fi

# 拷贝 Param/ 目录下的配置文件
if [ -d "$ROBOT_DIR/Param" ]; then
    mkdir -p "$BUILD_DIR/Param"
    for f in "$ROBOT_DIR/Param"/*.yaml; do
        if [ -f "$f" ]; then
            cp -f "$f" "$BUILD_DIR/Param/"
            echo -e "${CYAN}已拷贝: Param/$(basename "$f")${NC}"
        fi
    done
fi

# ── 设置运行时库路径 ──────────────────────────────────────────
export LD_LIBRARY_PATH="$MUJOCO_DIR:$GRIPPER_SO:${LD_LIBRARY_PATH:-}"

# ── 更新 viewer 配置 ──────────────────────────────────────────
PARAM_SIM="$BUILD_DIR/param_sim.yaml"
if [ -f "$PARAM_SIM" ]; then
    if [ "$VIEWER" -eq 1 ]; then
        sed -i 's/viewer: 0/viewer: 1/' "$PARAM_SIM"
        echo -e "${YELLOW}仿真模式: 有头 (viewer)${NC}"
    else
        sed -i 's/viewer: 1/viewer: 0/' "$PARAM_SIM"
        echo -e "${YELLOW}仿真模式: 无头 (headless)${NC}"
    fi
fi

# ── 启动 ──────────────────────────────────────────────────────
echo -e "${GREEN}启动仿真...${NC}"
echo -e "  机器人: $ROBOT"
echo -e "  程序: $BIN"
echo -e "  LD_LIBRARY_PATH: $LD_LIBRARY_PATH"
echo ""

cd "$WS"
exec "$BIN"
