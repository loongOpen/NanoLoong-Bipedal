#!/bin/bash
# build.sh — 本地 Linux 编译脚本（支持 MuJoCo 仿真模式）
#
# 用法:
#   bash build.sh                          # 默认 arm64 交叉编译（硬件部署）
#   bash build.sh --sim                    # MuJoCo 仿真模式（默认 RLBOYV3）
#   bash build.sh --sim --robot=RLBOYV3    # 仿真模式 - RLBOYV3 机器人
#   bash build.sh --sim --robot=LingLoong  # 仿真模式 - LingLoong 机器人
#   bash build.sh --sim --robot=Mini       # 仿真模式 - Mini 机器人（显式指定机型 → 自动同步 base_struct.h 的机型宏）
#   bash build.sh --sim --robot=TinkerV3 --macro=allobs   # 指定 TinkerV3 的策略变体
#   bash build.sh --sim --auto-macro       # 不改 --robot= 也用默认机型去同步机型宏
#   bash build.sh --sim --keep-macro       # 强制不动 base_struct.h 的机型宏
#   bash build.sh --sim --robot=RLBOYV3 --clean  # 清除重建（仿真模式）
#   bash build.sh --clean                  # 清除重建（默认模式）
#   bash build.sh --native                 # 本机原生编译（非仿真，仅测试）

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
ROBOT_NAME="RLBOYV3"  # 默认机器人
MACRO_WANT=""        # --macro=xxx 指定策略变体关键字
KEEP_MACRO=0          # --keep-macro 强制不同步 base_struct.h
HAS_ROBOT=0           # 是否显式传了 --robot=
AUTO_MACRO=0          # --auto-macro 即使没传 --robot= 也同步机型宏

for arg in "$@"; do
    case "$arg" in
        --sim)        SIM=ON; NATIVE=1 ;;
        --clean)      CLEAN=1 ;;
        --native)     NATIVE=1 ;;
        --robot=*)    ROBOT_NAME="${arg#--robot=}"; HAS_ROBOT=1 ;;
        --macro=*)    MACRO_WANT="${arg#--macro=}" ;;
        --keep-macro) KEEP_MACRO=1 ;;
        --auto-macro) AUTO_MACRO=1 ;;
        *)            echo "未知参数: $arg"; exit 1 ;;
    esac
done

# ── 路径 ──────────────────────────────────────────────────────
WS="$(cd "$(dirname "$0")" && pwd)"
if [ "$SIM" = "ON" ]; then
    BD="$WS/build_sim_${ROBOT_NAME}"
    LABEL="SIM [$ROBOT_NAME] (MuJoCo 仿真)"
elif [ "$NATIVE" -eq 1 ]; then
    BD="$WS/build_native"
    LABEL="NATIVE (本机 x86_64)"
else
    BD="$WS/build_arm"
    LABEL="HW (arm64 交叉编译)"
fi

# ── 机型宏同步（仿真模式）────────────────────────
# gait_src/rl_*.cpp 整体被 #if ROBOT_XXX 包裹，且各自定义同名全局符号，
# 因此必须且只能有一个机型宏置 1。切机型忘了改宏 → 编出来的还是上一个机
# 型的策略。这里根据 sim_test/<机型> 目录名自动同步 base_struct.h。
BS_HDR="$WS/vmc_inc/base_struct.h"

active_robot_macro() {  # 输出当前置 1 的机型宏名（无则空）
    grep -E '^#define[[:space:]]+ROBOT_[A-Z0-9_]+[[:space:]]+1([[:space:]]|$)' "$BS_HDR" \
        | awk '{print $2}' | tr '\n' ' ' | sed 's/[[:space:]]*$//'
}

robot_macros_for() {  # sim_test 目录名 -> 可接受的机型宏（空格分隔）
    case "$1" in
        LingLoong|LingLoong_zdd) echo "ROBOT_LINGLOONG" ;;
        RLBOYV2)                 echo "ROBOT_RLBOYV2_ONNX_MJLAB" ;;
        RLBOYV3)                 echo "ROBOT_RLBOYV3_ONNX_MJLAB" ;;
        TinkerV3)                echo "ROBOT_TINKERV3_ONNX_MJLAB ROBOT_TINKERV3_ALLOBS_ONNX_MJLAB ROBOT_TINKERV3_ONNX" ;;
        TinkerV4)                echo "ROBOT_TINKERV4_ONNX_MJLAB" ;;
        TinkerV4W)               echo "ROBOT_TINKERV4W_ONNX_MJLAB" ;;
        Mini)                    echo "ROBOT_MINI_ONNX_MJLAB" ;;
        *)                       echo "" ;;
    esac
}

sync_robot_macro() {
    local accept cur target key
    accept="$(robot_macros_for "$ROBOT_NAME")"
    cur="$(active_robot_macro)"

    if [ -z "$accept" ]; then
        echo -e "${YELLOW}警告: 未知机型 [$ROBOT_NAME]，未自动同步机型宏（当前置 1: ${cur:-无}）${NC}"
        return 0
    fi

    if [ -n "$MACRO_WANT" ]; then
        key="$(echo "$MACRO_WANT" | tr 'a-z' 'A-Z')"
        target="$(for m in $accept; do case "$m" in *"$key"*) echo "$m";; esac; done | head -1)"
        if [ -z "$target" ]; then
            echo -e "${RED}错误: --macro=$MACRO_WANT 在 [$ROBOT_NAME] 下无法匹配${NC}"
            echo "  可选宏: $accept"
            exit 1
        fi
    else
        # 当前宏已在可接受集合内则保持（如 TinkerV3 的 3 个变体），否则用第一个
        for m in $accept; do
            [ "$m" = "$cur" ] && target="$m"
        done
        [ -z "$target" ] && target="$(echo $accept | awk '{print $1}')"
    fi

    if [ "$target" = "$cur" ]; then
        echo -e "${CYAN}机型宏: $target（已就绪）${NC}"
        return 0
    fi

    # 全部机型宏置 0，再把目标置 1（只动值，保留行尾注释与缩进）
    python3 - "$BS_HDR" "$target" <<'PY'
import re, sys
path, target = sys.argv[1], sys.argv[2]
pat = re.compile(r'^(#define\s+)(ROBOT_[A-Z0-9_]+)(\s+)([01])(?=\s|$)')
lines, hits = [], []
for line in open(path, encoding='utf-8'):
    m = pat.match(line)
    if m:
        val = '1' if m.group(2) == target else '0'
        if m.group(2) == target:
            hits.append(target)
        line = pat.sub(lambda mm: mm.group(1) + mm.group(2) + mm.group(3) + val, line, count=1)
    lines.append(line)
if not hits:
    sys.stderr.write('未找到宏 %s\n' % target)
    sys.exit(1)
open(path, 'w', encoding='utf-8').writelines(lines)
PY
    if [ $? -ne 0 ]; then
        echo -e "${RED}错误: 无法在 $BS_HDR 中设置 $target${NC}"
        exit 1
    fi
    echo -e "${YELLOW}机型宏已切换: ${cur:-无} -> ${target}${NC}"
}

# 机型宏只在“显式指定了机型”时才自动同步：
#   bash build.sh --sim --robot=Mini   → 同步到 Mini
#   bash build.sh --sim               → 不动 base_struct.h（用你当前手设的宏）
# 想强制同步：加 --auto-macro；想强制不动：加 --keep-macro。
if [ "$SIM" = "ON" ]; then
    if [ "$KEEP_MACRO" -eq 1 ]; then
        echo -e "${CYAN}机型宏: 按 --keep-macro 保持不动（当前置 1: $(active_robot_macro)）${NC}"
    elif [ "$HAS_ROBOT" -eq 1 ] || [ "$AUTO_MACRO" -eq 1 ]; then
        sync_robot_macro
    else
        echo -e "${CYAN}机型宏: 未指定 --robot=，保持 base_struct.h 不变（当前置 1: $(active_robot_macro)）${NC}"
    fi
fi

# ── 清除重建 ──────────────────────────────────────────────────
if [ "$CLEAN" -eq 1 ] && [ -d "$BD" ]; then
    echo -e "${YELLOW}清除构建目录: $BD${NC}"
    rm -rf "$BD"
fi

mkdir -p "$BD"

# ── MuJoCo 依赖检查（仿真模式）──────────────────────────────
if [ "$SIM" = "ON" ]; then
    # 检查机器人资源目录
    SIM_RES="$WS/sim_test/$ROBOT_NAME"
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
    echo -e "${CYAN}机器人资源: $SIM_RES${NC}"

    # 尝试多个可能的 MuJoCo 安装路径
    MUJOCO_DIR=""
    for candidate in \
        "$HOME/.local/lib/python3.8/site-packages/mujoco" \
        "$HOME/.local/lib/python3.10/site-packages/mujoco" \
        "$HOME/.local/lib/python3.11/site-packages/mujoco" \
        "$HOME/.local/lib/python3.12/site-packages/mujoco"; do
        if [ -d "$candidate" ]; then
            MUJOCO_DIR="$candidate"
            break
        fi
    done

    if [ -z "$MUJOCO_DIR" ]; then
        # 尝试通过 python3 查找
        MUJOCO_DIR=$(python3 -c "import mujoco, os; print(os.path.dirname(mujoco.__file__))" 2>/dev/null || true)
    fi

    if [ -z "$MUJOCO_DIR" ] || [ ! -d "$MUJOCO_DIR" ]; then
        echo -e "${RED}错误: MuJoCo 库未找到${NC}"
        echo "  请先安装: pip3 install mujoco -i https://pypi.tuna.tsinghua.edu.cn/simple"
        exit 1
    fi

    MUJOCO_SO="$MUJOCO_DIR/libmujoco.so"
    MUJOCO_REAL=$(ls "$MUJOCO_DIR"/libmujoco.so.* 2>/dev/null | head -1)

    if [ ! -f "$MUJOCO_REAL" ]; then
        echo -e "${RED}错误: MuJoCo 共享库未找到 (目录: $MUJOCO_DIR)${NC}"
        exit 1
    fi

    # 自动创建软链接
    if [ ! -f "$MUJOCO_SO" ]; then
        echo -e "${YELLOW}创建软链接: libmujoco.so -> $(basename "$MUJOCO_REAL")${NC}"
        ln -sf "$(basename "$MUJOCO_REAL")" "$MUJOCO_SO"
    fi

    echo -e "${CYAN}MuJoCo 路径: $MUJOCO_DIR${NC}"

    # ── 检查 quill 库（util 日志库需要）──────────────────────
    LIB_X64="$WS/loong_ctrl/third_party/lib_lin_x64"
    if [ ! -f "$LIB_X64/libquill.a" ]; then
        echo -e "${YELLOW}创建 quill stub 库...${NC}"
        mkdir -p "$LIB_X64"
        echo 'void __stub(){}' | g++ -x c++ -std=c++17 -c -fPIC - -o /tmp/_quill_stub.o 2>/dev/null
        ar rcs "$LIB_X64/libquill.a" /tmp/_quill_stub.o 2>/dev/null
        rm -f /tmp/_quill_stub.o
    fi
fi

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
    CMAKE_ARGS=(
        -S "$WS" -B "$BD"
        -DCMAKE_TOOLCHAIN_FILE="$WS/toolchain.cmake"
        -DCMAKE_BUILD_TYPE=Release
        -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
    )
fi

if [ "$SIM" = "ON" ]; then
    CMAKE_ARGS+=(-DSIM=ON)
    # onnxruntime 1.21 需要较新的 libstdc++
    export LD_LIBRARY_PATH="/home/pi/anaconda3/pkgs/libstdcxx-15.2.0-h934c35e_18/lib:${LD_LIBRARY_PATH:-}"
    export LDFLAGS="-L/home/pi/anaconda3/pkgs/libstdcxx-15.2.0-h934c35e_18/lib -Wl,-rpath,/home/pi/anaconda3/pkgs/libstdcxx-15.2.0-h934c35e_18/lib"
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
    # 列出生成的可执行文件和共享库
    find "$BD" -maxdepth 2 \( -name "control_task_*" -o -name "*.so" \) -type f | \
        sed "s|$BD|  .|" | sort
    # 如果有 install 产物也列出
    if [ -f "$BD/control_task_arm_usbcan" ]; then
        echo -e "  可执行文件: $BD/control_task_arm_usbcan"
    fi
else
    echo -e "${RED}✗ 编译存在错误${NC}"
    exit 1
fi

# ── 仿真模式提示 ──────────────────────────────────────────────
if [ "$SIM" = "ON" ]; then
    echo ""
    echo -e "${GREEN}════════════════════════════════════════${NC}"
    echo -e "${GREEN}  仿真模式编译完成！[$ROBOT_NAME]${NC}"
    echo -e "${GREEN}  运行仿真: bash run_sim.sh $ROBOT_NAME${NC}"
    echo -e "${GREEN}  无头模式: bash run_sim.sh $ROBOT_NAME --no-build${NC}"
    echo -e "${GREEN}════════════════════════════════════════${NC}"
fi
