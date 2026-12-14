#!/bin/bash
# run_sim.sh — 启动仿真模式 interface 程序
#
# 用法:
#   bash run_sim.sh          # 直接运行
#   bash run_sim.sh --build  # 先增量编译再运行
#
# 前提: 已执行 bash build.sh --sim

set -e

# ── 颜色 ──────────────────────────────────────────────────────
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# ── 参数解析 ──────────────────────────────────────────────────
DO_BUILD=0
for arg in "$@"; do
    case "$arg" in
        --build) DO_BUILD=1 ;;
        *)       echo "未知参数: $arg"; exit 1 ;;
    esac
done

# ── 路径 ──────────────────────────────────────────────────────
WS="$(cd "$(dirname "$0")" && pwd)"
BIN="$WS/build_sim/navigation_task_tinker_usbcan"

# ── 检查二进制 ────────────────────────────────────────────────
if [ ! -f "$BIN" ]; then
    echo -e "${RED}错误: 程序未找到${NC}"
    echo "  请先执行: bash build.sh --sim"
    exit 1
fi

# ── 可选增量编译 ──────────────────────────────────────────────
if [ "$DO_BUILD" -eq 1 ]; then
    echo -e "${CYAN}=== 增量编译 ===${NC}"
    cmake --build "$WS/build_sim" -j$(nproc) 2>&1 | tail -3
    echo ""
fi

# ── 同步仿真资源 ──────────────────────────────────────────
# 从 control 项目同步 Param 等资源
CTRL_WS="$WS/../omni-rob-lab-control"
if [ -d "$CTRL_WS" ]; then
    echo -e "${CYAN}=== 同步仿真资源 ===${NC}"
    # Param → build_sim/Param/
    if [ -d "$CTRL_WS/Param" ]; then
        mkdir -p "$WS/build_sim/Param"
        cp -v "$CTRL_WS/Param/"*.yaml "$WS/build_sim/Param/" 2>/dev/null || true
    fi
    echo ""
fi

# ── 设置运行时库路径 ──────────────────────────────────────────
export LD_LIBRARY_PATH="$WS/build_sim/lib:${LD_LIBRARY_PATH:-}"

# ── 启动 ──────────────────────────────────────────────────────
echo -e "${GREEN}启动 interface 程序 (仿真模式)...${NC}"
echo -e "  程序: $BIN"
echo ""

cd "$WS/build_sim"
exec "$BIN"
