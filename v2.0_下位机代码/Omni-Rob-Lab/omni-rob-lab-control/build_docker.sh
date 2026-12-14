#!/bin/bash
# build_docker.sh — 在 Ubuntu 20.04 (focal) 容器里做 arm64 交叉编译
#
# 为什么需要容器:
#   宿主机 Ubuntu 22.04 自带的 aarch64 交叉编译器 sysroot 是 glibc 2.35 +
#   libstdc++ (GLIBCXX_3.4.29)，编出来的程序拿到 Ubuntu 20.04 (glibc 2.31)
#   的 Odroid 上会报 "GLIBC_2.32/2.34 not found"、"GLIBCXX_3.4.29 not found"。
#   更坑的是宿主机里的 aarch64-linux-gnu-gcc-9 常常是软链接到 gcc-11 的假 gcc-9，
#   就算 toolchain.cmake 里写死了 -9 也照样用 22.04 的 sysroot。
#   容器里是真正的 focal gcc-9 9.4.0 + glibc 2.31 sysroot，产物可直接在目标机运行。
#
# 用法:
#   bash build_docker.sh                      # arm64 硬件版（等价 build.sh 默认模式）
#   bash build_docker.sh <其它参数>            # 其余参数原样透传给容器内的 build.sh
#   bash build_docker.sh --keep-cache         # 不清除旧 CMakeCache（增量，快）
#   bash build_docker.sh --build-image        # 强制重建镜像
#   bash build_docker.sh --image=NAME[:TAG]   # 换镜像，默认 control-task-arm64:focal-gcc9
#   bash build_docker.sh --shell              # 进容器调试
#
# 注意: --sim 是本机 x86_64 仿真（要 MuJoCo / GUI），请在宿主机直接执行
#       bash build.sh --sim --robot=TinkerV4，不要走容器。

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

WS="$(cd "$(dirname "$0")" && pwd)"
IMAGE="control-task-arm64:focal-gcc9"
DOCKERFILE="$WS/Dockerfile"
ARTIFACTS="build_arm/control_task_arm_usbcan build_arm/liblite_arm64.so"

CLEAN_FLAG="--clean"
BUILD_IMAGE=0
SHELL_ONLY=0
PASS_ARGS=()

for arg in "$@"; do
    case "$arg" in
        --image=*)    IMAGE="${arg#*=}" ;;
        --build-image) BUILD_IMAGE=1 ;;
        --shell)      SHELL_ONLY=1 ;;
        --keep-cache) CLEAN_FLAG="" ;;
        --sim|--sim=*|--robot=*)
            echo -e "${RED}错误: 仿真模式 (--sim / --robot=) 请在宿主机编译: bash build.sh $arg${NC}"
            echo "  容器内没有 MuJoCo / OpenGL 环境，只用于 arm64 交叉编译。"
            exit 1 ;;
        *)            PASS_ARGS+=("$arg") ;;
    esac
done

# ── docker 可用性检查 ────────────────────────────────────────
if ! command -v docker >/dev/null 2>&1; then
    echo -e "${RED}错误: 未找到 docker，请先安装: sudo apt install docker.io${NC}"
    exit 1
fi
if ! docker info >/dev/null 2>&1; then
    echo -e "${RED}错误: docker 守护进程不可用（当前用户可能在 docker 组外）${NC}"
    echo "  临时解决: sudo gpasswd -a \$USER docker 后重新登录，或用 sudo docker ..."
    exit 1
fi

# ── 硬件模式前置检查：arm64 预编译第三方库必须存在 ────────────
ARM_LIBS="$WS/loong_ctrl/third_party/lib_lin_arm64"
if [ ! -d "$ARM_LIBS/onnxruntime" ]; then
    echo -e "${RED}错误: 缺少 arm64 预编译库目录${NC}"
    echo "  期望路径: $ARM_LIBS/onnxruntime"
    echo "  交叉编译需要目标机的 libquill.a / libonnxruntime.so 等，请从部署包补齐后再编译。"
    exit 1
fi

# ── 镜像准备（缺失或工具链不完整则用本仓库 Dockerfile 重建）─────
image_ok() {   # 验证镜像里有 focal 版 gcc-9 交叉工具链 + cmake
    docker run --rm --entrypoint bash "$1" -c \
        'aarch64-linux-gnu-gcc-9 --version >/dev/null 2>&1 &&
         aarch64-linux-gnu-g++-9 --version >/dev/null 2>&1 &&
         cmake --version >/dev/null 2>&1' >/dev/null 2>&1
}

if [ "$BUILD_IMAGE" -eq 1 ] || ! image_ok "$IMAGE"; then
    if [ ! -f "$DOCKERFILE" ]; then
        echo -e "${RED}错误: 镜像 $IMAGE 不可用，且找不到 $DOCKERFILE${NC}"
        exit 1
    fi
    echo -e "${CYAN}=== 构建交叉编译镜像 $IMAGE (Ubuntu 20.04 + gcc-9) ===${NC}"
    docker build -t "$IMAGE" -f "$DOCKERFILE" "$WS"
fi

# ── 容器运行参数：挂载仓库、以宿主机 uid/gid 运行（产物属主不变）──
RUN_ARGS=(--rm -u "$(id -u):$(id -g)" -e HOME=/tmp -v "$WS:/workspace" -w /workspace)

if [ "$SHELL_ONLY" -eq 1 ]; then
    echo -e "${CYAN}进入容器调试 shell（镜像 $IMAGE，工作目录 /workspace）${NC}"
    exec docker run -it "${RUN_ARGS[@]}" "$IMAGE" bash
fi

echo -e "${CYAN}=== 容器内 arm64 交叉编译 [$IMAGE] ===${NC}"
echo -e "${CYAN}    bash build.sh ${CLEAN_FLAG:+$CLEAN_FLAG }${PASS_ARGS[*]}${NC}"

set +e
docker run -i "${RUN_ARGS[@]}" -e ARTIFACTS="$ARTIFACTS" "$IMAGE" \
    bash -s -- "$CLEAN_FLAG" "${PASS_ARGS[@]}" <<'INNER'
set -e
CLEAN="$1"; shift
bash build.sh ${CLEAN:+$CLEAN} "$@"

echo
echo "=== 产物 ABI 检查（目标机 Ubuntu 20.04: glibc 2.31 / GLIBCXX 3.4.28）==="
FAILED=0
for f in $ARTIFACTS; do
    [ -f "$f" ] || { echo "  !! 缺少产物: $f"; FAILED=1; continue; }
    G=$(aarch64-linux-gnu-objdump -T "$f" 2>/dev/null | grep -oE 'GLIBC_[0-9.]+' | sort -uV | tail -1)
    CXX=$(aarch64-linux-gnu-objdump -T "$f" 2>/dev/null | grep -oE 'GLIBCXX_[0-9.]+' | sort -uV | tail -1)
    printf '  %-52s %s %s\n' "$f" "${G:-GLIBC(none)}" "${CXX:-GLIBCXX(none)}"
    if [ -n "$G" ] && [ "$G" != "GLIBC_2.31" ] && \
       [ "$(printf '%s\n%s\n' "$G" GLIBC_2.31 | sort -V | tail -1)" = "$G" ]; then
        echo "    !! 需要 $G，Ubuntu 20.04 (glibc 2.31) 上无法运行"; FAILED=1
    fi
    if [ -n "$CXX" ] && [ "$CXX" != "GLIBCXX_3.4.28" ] && \
       [ "$(printf '%s\n%s\n' "$CXX" GLIBCXX_3.4.28 | sort -V | tail -1)" = "$CXX" ]; then
        echo "    !! 需要 $CXX，Ubuntu 20.04 的 libstdc++ 上无法运行"; FAILED=1
    fi
done
[ "$FAILED" -eq 0 ] && echo "  ✓ ABI 兼容 Ubuntu 20.04"
exit "$FAILED"
INNER
RC=$?
set -e

echo ""
if [ "$RC" -eq 0 ]; then
    echo -e "${GREEN}✓ 容器交叉编译完成，产物可直接部署到 Ubuntu 20.04 目标机${NC}"
    echo -e "${YELLOW}产物:${NC}"
    for f in $ARTIFACTS; do
        if [ -f "$WS/$f" ]; then echo "  $WS/$f"; fi
    done
    echo -e "  onnxruntime: $WS/loong_ctrl/third_party/lib_lin_arm64/onnxruntime/libonnxruntime.so.1.21.0"
    echo -e "${CYAN}部署: bash deploy.sh（注意 deploy.sh 里的 build-clang 路径需改成 build_arm）${NC}"
else
    echo -e "${RED}✗ 编译或 ABI 检查失败 (rc=$RC)${NC}"
fi
exit "$RC"
