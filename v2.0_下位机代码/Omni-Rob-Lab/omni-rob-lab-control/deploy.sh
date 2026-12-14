#!/bin/bash
# 部署到 ARM64 目标机

# === 修改此处 ===
TARGET="odroid@192.168.8.202"
REMOTE_DIR="~/zdd_test_zhengxi"
# ================

echo "Deploying to $TARGET:$REMOTE_DIR ..."

# 确保远程目录存在
sshpass -p 1 ssh -o StrictHostKeyChecking=no "$TARGET" "mkdir -p $REMOTE_DIR" || { echo "SSH failed!"; exit 1; }

sshpass -p 1 scp -o StrictHostKeyChecking=no \
  build-clang/control_task_arm_usbcan \
  build-clang/liblite_arm64.so \
  loong_ctrl/third_party/lib_lin_arm64/onnxruntime/libonnxruntime.so.1.21.0 \
  "$TARGET:$REMOTE_DIR" || { echo "SCP failed!"; exit 1; }

echo "Done."
