#!/bin/bash
# run_sim.sh — 启动仿真模式控制程序
#
# 用法:
#   bash run_sim.sh Mini                     # 编译并运行 Mini(位置参数, 与 build.sh 的提示一致)
#   bash run_sim.sh --robot=Mini             # 等价写法
#   bash run_sim.sh --robot Mini             # 等价写法(空格分隔)
#   bash run_sim.sh Mini --no-build          # 跳过编译直接运行
#   bash run_sim.sh Mini --clean             # 清除 build_sim_Mini 后重新配置+全量编译再运行
#   bash run_sim.sh                          # 默认使用 RLBOYV3
#
# 前提: 已执行 bash build.sh --sim --robot=XXX（build.sh 会把 base_struct.h
#       的机型宏同步到该机型；本脚本只做一致性检查，不主动改宏）

set -e

# ── 颜色 ──────────────────────────────────────────────────────
RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

# ── 参数解析 ──────────────────────────────────────────────────
ROBOT_NAME="RLBOYV3"  # 默认机器人
DO_BUILD=1
CLEAN=0

while [ $# -gt 0 ]; do
    case "$1" in
        --robot=*)   ROBOT_NAME="${1#--robot=}"; shift ;;
        --robot)     shift; ROBOT_NAME="${1:-}"; shift ;;
        --no-build)  DO_BUILD=0; shift ;;
        --build)     DO_BUILD=1; shift ;;
        --clean)     CLEAN=1; shift ;;
        -h|--help)   awk 'NR>=4 && /^#/ {sub(/^# ?/,""); print; next} NR>4 {exit}' "$0"; exit 0 ;;
        -*)          echo "未知参数: $1"; exit 1 ;;
        *)           ROBOT_NAME="$1"; shift ;;   # 位置参数 = 机型名(兼容 build.sh 的提示)
    esac
done

if [ -z "$ROBOT_NAME" ]; then
    echo -e "${RED}错误: 未指定机型${NC}"
    echo "  用法: bash run_sim.sh <机型> [--no-build]"
    echo "  可用的机器人:"
    ls -1 "$(cd "$(dirname "$0")" && pwd)/sim_test/" 2>/dev/null | while read d; do
        [ -d "$(cd "$(dirname "$0")" && pwd)/sim_test/$d" ] && echo "  - $d"
    done
    exit 1
fi

# ── 路径 ──────────────────────────────────────────────────────
WS="$(cd "$(dirname "$0")" && pwd)"
BUILD_DIR="$WS/build_sim_${ROBOT_NAME}"
BIN="$BUILD_DIR/control_task_arm_usbcan"
SIM_RES="$WS/sim_test/$ROBOT_NAME"

# ── 检查机器人资源目录 ──────────────────────────────────────────
if [ ! -d "$SIM_RES" ]; then
    echo -e "${RED}错误: 机器人资源目录不存在${NC}"
    echo "  期望路径: $SIM_RES"
    echo ""
    echo "可用的机器人:"
    ls -1 "$WS/sim_test/" 2>/dev/null | while read d; do
        [ -d "$WS/sim_test/$d" ] && echo "  - $d"
    done
    exit 1
fi

# ── 机型宏一致性检查 ──────────────────────────────────
# rl_*.cpp 整体被 #if ROBOT_XXX 包裹，若当前置 1 的宏与目录名不匹配，
# 说明二进制是给另一个机型编的，跑起来行为会是那个机型。
BS_HDR="$WS/vmc_inc/base_struct.h"
if [ -f "$BS_HDR" ]; then
    CUR_MACRO="$(grep -E '^#define[[:space:]]+ROBOT_[A-Z0-9_]+[[:space:]]+1([[:space:]]|$)' "$BS_HDR" \
        | awk '{print $2}' | tr '\n' ' ' | sed 's/[[:space:]]*$//')"
    case "$ROBOT_NAME" in
        LingLoong|LingLoong_zdd) ACCEPT="ROBOT_LINGLOONG ROBOT_LINGLOONG_ONNX_MJLAB" ;;
        RLBOYV2)                 ACCEPT="ROBOT_RLBOYV2_ONNX_MJLAB" ;;
        RLBOYV3)                 ACCEPT="ROBOT_RLBOYV3_ONNX_MJLAB" ;;
        TinkerV3)                ACCEPT="ROBOT_TINKERV3_ONNX_MJLAB ROBOT_TINKERV3_ALLOBS_ONNX_MJLAB ROBOT_TINKERV3_ONNX" ;;
        TinkerV4)                ACCEPT="ROBOT_TINKERV4_ONNX_MJLAB" ;;
        TinkerV4W)               ACCEPT="ROBOT_TINKERV4W_ONNX_MJLAB" ;;
        Mini)                    ACCEPT="ROBOT_MINI_ONNX_MJLAB" ;;
        *)                       ACCEPT="" ;;
    esac
    if [ -n "$ACCEPT" ]; then
        mac_ok=0
        for m in $ACCEPT; do
            [ "$m" = "$CUR_MACRO" ] && mac_ok=1
        done
        if [ "$mac_ok" -eq 0 ]; then
            echo -e "${YELLOW}警告: 机型宏与目录不一致${NC}"
            echo "  当前置 1: ${CUR_MACRO:-无}"
            echo "  [$ROBOT_NAME] 期望: $ACCEPT"
            echo "  请先执行: bash build.sh --sim --robot=$ROBOT_NAME"
            echo ""
        fi
    fi
fi

# ── 检查二进制 ────────────────────────────────────────────────
if [ ! -f "$BIN" ]; then
    echo -e "${RED}错误: 程序未找到${NC}"
    echo "  期望路径: $BIN"
    echo "  请先执行: bash build.sh --sim --robot=$ROBOT_NAME"
    exit 1
fi

# ── 清除重建（--clean）────────────────────────────────────────
# 直接调 build.sh --clean 重头配置: 它会把机型宏同步成 $ROBOT_NAME、重新跑 cmake configure。
# 不在本脚本里手写 cmake 配置参数, 避免两份配置逻辑走偏
if [ "$CLEAN" -eq 1 ]; then
    echo -e "${YELLOW}=== 清除重建 [$ROBOT_NAME] ===${NC}"
    echo "  删除构建目录: $BUILD_DIR"
    if ! bash "$WS/build.sh" --sim --robot="$ROBOT_NAME" --clean; then
        echo -e "${RED}清除重建失败！${NC}"
        exit 1
    fi
    DO_BUILD=0   # build.sh 已经全量编译过, 不必再增量一次
    echo ""
fi

# ── 增量编译（默认执行） ────────────────────────────────────────
if [ "$DO_BUILD" -eq 1 ]; then
    if [ ! -f "$BUILD_DIR/CMakeCache.txt" ]; then
        echo -e "${RED}错误: 构建目录未配置${NC}"
        echo "  期望路径: $BUILD_DIR/CMakeCache.txt"
        echo "  请先执行: bash build.sh --sim --robot=$ROBOT_NAME"
        exit 1
    fi
    echo -e "${CYAN}=== 增量编译 [$ROBOT_NAME] ===${NC}"
    # 不要用 tail -5 截太狠: 源码有改动时才能看到 Building CXX / Linking 行
    cmake --build "$BUILD_DIR" -j"$(nproc)" 2>&1 | tail -30
    if [ ${PIPESTATUS[0]} -ne 0 ]; then
        echo -e "${RED}编译失败！${NC}"
        exit 1
    fi
    echo -e "  ✓ 二进制时间: ${GREEN}$(date -r "$BIN" '+%Y-%m-%d %H:%M:%S')${NC}"
    echo ""
fi

# ── 同步仿真资源 ──────────────────────────────────────────
if [ -d "$SIM_RES" ]; then
    echo -e "${CYAN}=== 同步仿真资源 [$ROBOT_NAME] ===${NC}"
    # Param → build_sim_xxx/Param/
    if [ -d "$SIM_RES/Param" ]; then
        mkdir -p "$BUILD_DIR/Param"
        cp -v "$SIM_RES/Param/"*.yaml "$BUILD_DIR/Param/" 2>/dev/null || true
    fi
    # Onnx → build_sim_xxx/Model_LAB/Trot_2/
    # 不同策略加载的模型文件名不同（policy.onnx / policy_all.onnx ...），
    # 统一同步目录下所有 .onnx，避免运行时 File doesn't exist
    # 用符号链接而不是拷贝：调参时直接替换 sim_test/<robot>/Onnx/*.onnx，
    # 进 RL 后按键热重载(A/B/X/Y)就能读到新模型，不必重启仿真（ln 失败时回退 cp）
    if [ -d "$SIM_RES/Onnx" ]; then
        mkdir -p "$BUILD_DIR/Model_LAB/Trot_2"
        for f in "$SIM_RES/Onnx/"*.onnx; do
            [ -e "$f" ] || continue
            src_onnx="$(cd "$(dirname "$f")" && pwd)/$(basename "$f")"
            dst_onnx="$BUILD_DIR/Model_LAB/Trot_2/$(basename "$f")"
            ln -sfv "$src_onnx" "$dst_onnx" 2>/dev/null || cp -fv "$f" "$dst_onnx" 2>/dev/null || true
        done
    fi
    # urdf → build_sim_xxx/urdf/
    if [ -d "$SIM_RES/urdf" ]; then
        mkdir -p "$BUILD_DIR/urdf"
        cp -v "$SIM_RES/urdf/"*.urdf "$BUILD_DIR/urdf/" 2>/dev/null || true
    fi
    echo ""
fi

# ── 设置运行时库路径 ──────────────────────────────────────────
export LD_LIBRARY_PATH="$BUILD_DIR:$WS/loong_ctrl/third_party/lib_lin_x64/onnxruntime:${LD_LIBRARY_PATH:-}"
# onnxruntime 1.21 需要较新的 libstdc++
export LD_PRELOAD="/home/pi/anaconda3/pkgs/libstdcxx-15.2.0-h934c35e_18/lib/libstdc++.so.6.0.34:${LD_PRELOAD:-}"

# ── 启动 ──────────────────────────────────────────────────────
echo -e "${GREEN}启动控制程序 (仿真模式) [$ROBOT_NAME]${NC}"
echo -e "  程序: $BIN"
echo -e "  资源: $SIM_RES"
echo ""

cd "$BUILD_DIR"
exec "$BIN"
