#!/bin/bash
# 部署编译产物到 Odroid 目标机
# 用法: bash deploy.sh

DIR=/home/odroid/zdd_test_zhengxi
SSH="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null -o ConnectTimeout=10"

echo "=== 1/3 创建远程目录 ==="
sshpass -p 1 ssh $SSH odroid@192.168.8.202 "mkdir -p $DIR"
echo "  OK"

echo "=== 2/3 传输文件 ==="
sshpass -p 1 scp $SSH \
  build_arm/hardware_task_tinker_usbcan_o \
  build_arm/motors/Gripper/Gripper_sdk/libgripper_sdk.so.0.1.0 \
  odroid@192.168.8.202:$DIR/
echo "  OK"

echo "=== 3/3 设权限 + 验证 ==="
sshpass -p 1 ssh $SSH odroid@192.168.8.202 \
  "cd $DIR && mv libgripper_sdk.so.0.1.0 libgripper_sdk.so.0 && chmod +x hardware_task_tinker_usbcan_o && ls -lh"

echo ""
echo "部署完成!"
