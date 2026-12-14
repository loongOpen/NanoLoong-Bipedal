#!/bin/bash
# 在机器人上运行（需 sudo）：安装 tinker 三个 systemd 服务，并清空 rc.local 里的旧自启动。
# 用法：把本目录 scp 到机器人后，  sudo bash install.sh
set -e
HERE="$(cd "$(dirname "$0")" && pwd)"

echo "[1/4] 拷贝 service 文件到 /etc/systemd/system/ ..."
sudo cp "$HERE/tinker-hardware.service" /etc/systemd/system/
sudo cp "$HERE/tinker-nav.service"      /etc/systemd/system/
sudo cp "$HERE/tinker-control.service"  /etc/systemd/system/

echo "[2/4] 备份并清空 rc.local 里的旧机器人启动（保留 ssh key 检查）..."
if [ -f /etc/rc.local ]; then
  sudo cp /etc/rc.local /etc/rc.local.bak.$(date +%s)
fi
sudo tee /etc/rc.local >/dev/null <<'RC'
#!/bin/sh -e
test -f /etc/ssh/ssh_host_dsa_key || dpkg-reconfigure openssh-server
exit 0
RC
sudo chmod +x /etc/rc.local

echo "[3/4] 重载并 enable 三个服务 ..."
sudo systemctl daemon-reload
sudo systemctl enable tinker-hardware tinker-nav tinker-control

echo "[4/4] 完成。建议 reboot 后用以下命令验证："
echo "  systemctl status tinker-control"
echo "  pgrep -fc control_1   # 应为 1"
echo "  ps -o user -C control_1  # 应为 odroid"
