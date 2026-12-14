#!/bin/bash
# setup_x64_libs.sh — 下载 x86_64 第三方库（仿真模式需要）
#
# 用法: bash setup_x64_libs.sh

set -e

RED='\033[0;31m'
GREEN='\033[0;32m'
YELLOW='\033[1;33m'
CYAN='\033[0;36m'
NC='\033[0m'

WS="$(cd "$(dirname "$0")" && pwd)"
LIB_DIR="$WS/loong_ctrl/third_party/lib_lin_x64"

echo -e "${CYAN}=== 下载 x86_64 第三方库 ===${NC}"
mkdir -p "$LIB_DIR/onnxruntime"
mkdir -p "$LIB_DIR/tvm"

# ── onnxruntime ───────────────────────────────────────────────
ONNXRT_VER="1.21.0"
ONNXRT_DIR="$LIB_DIR/onnxruntime"
if [ -f "$ONNXRT_DIR/libonnxruntime.so" ]; then
    echo -e "${GREEN}onnxruntime 已存在，跳过${NC}"
else
    echo -e "${YELLOW}下载 onnxruntime $ONNXRT_VER (x86_64)...${NC}"
    python3 -c "
import urllib.request, tarfile, os, sys
url = 'https://github.com/microsoft/onnxruntime/releases/download/v${ONNXRT_VER}/onnxruntime-linux-x64-${ONNXRT_VER}.tgz'
dst = '/tmp/onnxrt_x64.tgz'
print(f'  URL: {url}')
try:
    urllib.request.urlretrieve(url, dst)
    print('  解压中...')
    with tarfile.open(dst) as t:
        t.extractall('/tmp/onnxrt_x64_tmp')
    print('  完成')
except Exception as e:
    print(f'  下载失败: {e}')
    sys.exit(1)
"
    if [ -d /tmp/onnxrt_x64_tmp ]; then
        cp /tmp/onnxrt_x64_tmp/onnxruntime-linux-x64-${ONNXRT_VER}/lib/libonnxruntime.so* "$ONNXRT_DIR/"
        cp -r /tmp/onnxrt_x64_tmp/onnxruntime-linux-x64-${ONNXRT_VER}/include/* "$ONNXRT_DIR/" 2>/dev/null || true
        rm -rf /tmp/onnxrt_x64_tmp /tmp/onnxrt_x64.tgz
        echo -e "${GREEN}  onnxruntime 安装完成${NC}"
    fi
fi

# ── tvm_runtime ───────────────────────────────────────────────
TVM_DIR="$LIB_DIR/tvm"
if [ -f "$TVM_DIR/libtvm_runtime.so" ]; then
    echo -e "${GREEN}tvm_runtime 已存在，跳过${NC}"
else
    echo -e "${YELLOW}下载 tvm_runtime (x86_64)...${NC}"
    python3 -c "
import urllib.request, tarfile, os, sys
# Apache TVM v0.12.0 prebuilt for x86_64
url = 'https://github.com/apache/tvm/releases/download/v0.12.0/tvm_runtime-v0.12.0-linux-x86_64.tar.xz'
dst = '/tmp/tvm_x64.tar.xz'
print(f'  URL: {url}')
try:
    urllib.request.urlretrieve(url, dst)
    print('  解压中...')
    import subprocess
    subprocess.run(['tar', 'xf', dst, '-C', '/tmp/'], check=True)
    print('  完成')
except Exception as e:
    print(f'  下载失败: {e}')
    print('  请手动下载 tvm_runtime 并放入: $TVM_DIR/')
    sys.exit(1)
"
    if [ -d /tmp/tvm_runtime ]; then
        cp /tmp/tvm_runtime/lib/libtvm_runtime.so "$TVM_DIR/" 2>/dev/null || true
        cp -r /tmp/tvm_runtime/include/* "$TVM_DIR/" 2>/dev/null || true
        rm -rf /tmp/tvm_runtime /tmp/tvm_x64.tar.xz
        echo -e "${GREEN}  tvm_runtime 安装完成${NC}"
    fi
fi

# ── quill (需要预编译的 x86_64 静态库) ────────────────────────
# 注意: loong_utility/quill 是 quill v4 头文件（声明与实现分离），
# 所有 detail 实现都在 libquill.a 里，不能用空库占位，否则链接阶段会报
#   undefined reference to `quill::detail::...`
QUILL_DIR="$LIB_DIR"
QUILL_LIB="$QUILL_DIR/libquill.a"

# 有效 = 文件存在且真的含 quill 命名空间符号（空壳库只有 __quill_stub）
quill_lib_ok() {
    [ -f "$1" ] && nm "$1" 2>/dev/null | grep -q '_ZN5quill'
}

if quill_lib_ok "$QUILL_LIB"; then
    echo -e "${GREEN}quill 已存在且有效，跳过${NC}"
else
    QUILL_SRC="$WS/loong_utility/quill"
    # 1) 项目源码里若有 .cpp 实现，可自行编译
    if find "$QUILL_SRC" -maxdepth 3 -name "*.cpp" 2>/dev/null | head -1 | grep -q .; then
        echo -e "${YELLOW}从源码编译 quill (x86_64)...${NC}"
        QUILL_BUILD="/tmp/quill_build"
        rm -rf "$QUILL_BUILD" && mkdir -p "$QUILL_BUILD"
        (
            cd "$QUILL_BUILD"
            g++ -std=c++17 -O2 -fPIC -c \
                -I"$QUILL_SRC" \
                -I"$QUILL_SRC/bundled" \
                $(find "$QUILL_SRC" -name "*.cpp") \
                2>/dev/null
            ar rcs "$QUILL_LIB" *.o
        )
        rm -rf "$QUILL_BUILD"
        echo -e "${GREEN}  quill 编译完成${NC}"
    else
        # 2) 头文件无实现，必须找现成的 x86_64 预编译库（同源工程常见位置）
        echo -e "${YELLOW}quill 库缺失或为空壳，正在查找可用的 x86_64 版本...${NC}"
        QUILL_FOUND=""
        while IFS= read -r cand; do
            if quill_lib_ok "$cand"; then
                QUILL_FOUND="$cand"
                break
            fi
        done < <(find "$HOME" -maxdepth 7 -path "*lib_lin_x64/libquill.a" 2>/dev/null)

        if [ -n "$QUILL_FOUND" ]; then
            if [ -f "$QUILL_LIB" ]; then
                mv "$QUILL_LIB" "$QUILL_LIB.stub.bak"
            fi
            cp "$QUILL_FOUND" "$QUILL_LIB"
            echo -e "${GREEN}  已从 $QUILL_FOUND 复制${NC}"
        else
            echo -e "${RED}  ✗ 未找到可用的 libquill.a，未创建空库${NC}"
            echo -e "${RED}    loong_utility/quill 仅含头文件，必须有预编译的 x86_64 静态库${NC}"
            echo -e "${RED}    请从同源工程复制: <另一份工程>/loong_ctrl/third_party/lib_lin_x64/libquill.a${NC}"
            echo -e "${RED}                    → $QUILL_LIB${NC}"
            exit 1
        fi
    fi
fi

echo ""
echo -e "${GREEN}════════════════════════════════════════${NC}"
echo -e "${GREEN}  x86_64 库安装完成！${NC}"
echo -e "${GREEN}  现在可以执行: bash build.sh --sim${NC}"
echo -e "${GREEN}════════════════════════════════════════${NC}"
echo ""
echo -e "库目录: $LIB_DIR"
ls -la "$LIB_DIR"/*.a "$LIB_DIR"/*.so "$LIB_DIR"/onnxruntime/*.so* "$LIB_DIR"/tvm/*.so* 2>/dev/null || echo "(部分库可能缺失)"
