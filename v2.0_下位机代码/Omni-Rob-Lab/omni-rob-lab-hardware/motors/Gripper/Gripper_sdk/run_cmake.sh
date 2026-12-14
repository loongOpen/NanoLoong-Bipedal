#!/bin/bash
set -euo pipefail

SCRIPT_DIR=$(cd "$(dirname "$0")" && pwd)

echo "🐳 正在启动 Docker 容器进行交叉编译 (Release，无调试符号)..."

# 检查 Docker daemon 是否运行
if ! docker info >/dev/null 2>&1; then
  echo "❌ Docker daemon 未运行，请先启动 Docker Desktop"
  exit 1
fi

# 检查镜像是否存在
IMAGE_NAME="aarch64-builder-2004"
if ! docker image inspect "${IMAGE_NAME}" >/dev/null 2>&1; then
  echo "❌ 镜像 ${IMAGE_NAME} 不存在"
  echo "   请先构建镜像或拉取后再运行本脚本"
  exit 1
fi

# 自动检测 TTY：交互式终端用 -it，非交互式（CI/管道）用 -i 避免 "not a TTY" 报错
if [ -t 0 ]; then
  TTY_FLAGS="-it"
else
  TTY_FLAGS="-i"
fi

docker run ${TTY_FLAGS} --rm \
  --entrypoint sh \
  -v "${SCRIPT_DIR}":/workspace \
  "${IMAGE_NAME}" \
  -c '
    set -e

    # apt-get update
    # apt-get install -y libudev-dev


    cd /workspace
    mkdir -p build
    cd build

    # 显式使用 Release；覆盖 Release 的 flags，避免 toolchain 里意外带上 -g
    cmake \
      -DCMAKE_TOOLCHAIN_FILE=../toolchain.cmake \
      -DCMAKE_BUILD_TYPE=Release \
      -DCMAKE_C_FLAGS_RELEASE="-O3 -DNDEBUG" \
      -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG" \
      -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
      ..

    make -j$(nproc)

    # strip 动态库和示例可执行文件
    for f in libgripper_sdk.so* example_c_api example_cpp example_dual_cpp; do
      if [ -f "./$f" ]; then
        echo "🔧 stripping $f..."
        aarch64-linux-gnu-strip -s "./$f" || strip -s "./$f" || true
      fi
    done
  '

echo "✅ 构建结束。"

# # 这里按你之前的路径把可执行文件传上去（仍然是 build/hardware_task_tinker）
# BIN_PATH="${SCRIPT_DIR}/hardware_task2/build/hardware_task_tinker"
# REMOTE_USER="ubuntu"
# REMOTE_HOST="192.168.1.28"
# REMOTE_DIR="/home/ubuntu/robobutler"
# if [ -f "$BIN_PATH" ]; then
#   echo "📄 本地可执行文件信息："
#   file "$BIN_PATH" || true

#   echo "🛑 正在强制清理远端旧的 hardware_task_tinker 进程..."
#   sshpass -p "1" ssh -o StrictHostKeyChecking=no "${REMOTE_USER}@${REMOTE_HOST}" \
#     "set -e; \
#      echo 1 | sudo -S systemctl stop hardware_task_tinker >/dev/null 2>&1 || true; \
#      echo 1 | sudo -S pkill -9 -f '(^|/)(hardware_task_tinker|run_hardware_task_tinker.*\\.sh)$|/(hardware_task_tinker|run_hardware_task_tinker.*\\.sh)( |$)' >/dev/null 2>&1 || true; \
#      sleep 1; \
#      if pgrep -f '(^|/)(hardware_task_tinker|run_hardware_task_tinker.*\\.sh)$|/(hardware_task_tinker|run_hardware_task_tinker.*\\.sh)( |$)' >/dev/null 2>&1; then \
#        echo '⚠️ 远端仍有残留 hardware_task_tinker 相关进程'; \
#        pgrep -af '(^|/)(hardware_task_tinker|run_hardware_task_tinker.*\\.sh)$|/(hardware_task_tinker|run_hardware_task_tinker.*\\.sh)( |$)' || true; \
#      else \
#        echo '✅ 已清理远端旧的 hardware_task_tinker 进程'; \
#      fi" \
#     || echo "⚠️ 远端旧进程清理失败，继续尝试上传。"

#   echo "📤 正在上传到 ubuntu..."
#   if sshpass -p "1" scp "$BIN_PATH" "${REMOTE_USER}@${REMOTE_HOST}:${REMOTE_DIR}/"; then
#     echo "✅ 上传成功！"
#     echo "🚀 正在远端启动 hardware_task_tinker 服务..."
#     sshpass -p "1" ssh -o StrictHostKeyChecking=no "${REMOTE_USER}@${REMOTE_HOST}" \
#       "if echo 1 | sudo -S systemctl start hardware_task_tinker; then \
#          echo '✅ hardware_task_tinker 服务启动命令已执行'; \
#        else \
#          echo '❌ hardware_task_tinker 服务启动失败'; \
#        fi; \
#        echo '📋 hardware_task_tinker 当前状态:'; \
#        sudo systemctl status hardware_task_tinker --no-pager -l || true" \
#       || echo "⚠️ 远端服务启动命令执行失败。"
#   else
#     echo "❌ 上传失败，请检查网络或 scp 设置。"
#   fi
# else
#   echo "❌ 未找到 ${BIN_PATH}，请检查构建输出名或 CMake 目标名。"
# fi
