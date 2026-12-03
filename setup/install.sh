#!/usr/bin/env bash
# H1 系统级安装（需 sudo）。不修改内核；第 4 步改 config.txt 需单独确认。
set -euo pipefail
HERE="$(cd "$(dirname "$0")" && pwd)"

echo "[1] apt 依赖"
sudo apt-get update
sudo apt-get install -y python3-flask python3-pigpio cmake

echo "[2] pigpio 守护进程（trixie 无 pigpiod 包，源码编译）"
if [ ! -x /usr/local/bin/pigpiod ]; then
  SRC="$(mktemp -d)"
  git clone --depth 1 https://github.com/joan2937/pigpio.git "$SRC/pigpio"
  make -C "$SRC/pigpio" -j4
  sudo make -C "$SRC/pigpio" install
  sudo ldconfig
fi
sudo cp "$HERE/pigpiod.service" /etc/systemd/system/pigpiod.service
sudo systemctl daemon-reload
sudo systemctl enable --now pigpiod

echo "[3] LD19 udev 规则"
sudo cp "$HERE/99-ldlidar.rules" /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=tty

echo "[4] I2C1（改 /boot/firmware/config.txt，需重启）"
if [ "${ENABLE_I2C:-0}" = "1" ]; then
  sudo sed -i 's/^#dtparam=i2c_arm=on/dtparam=i2c_arm=on/' /boot/firmware/config.txt
  echo "已启用 i2c_arm，请重启后检查 /dev/i2c-1"
else
  echo "跳过（设 ENABLE_I2C=1 再运行才会改）"
fi
