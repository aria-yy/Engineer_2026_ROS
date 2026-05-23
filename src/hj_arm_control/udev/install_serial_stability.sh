#!/usr/bin/env bash
set -euo pipefail
SCRIPT_DIR=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
RULE_SRC="${SCRIPT_DIR}/99-hj-arm-usb-serial.rules"
RULE_DST="/etc/udev/rules.d/99-hj-arm-usb-serial.rules"

if [[ ! -f "$RULE_SRC" ]]; then
  echo "找不到规则文件: $RULE_SRC"
  exit 1
fi

if [[ "${1:-}" != "-y" ]]; then
  echo "即将安装 udev 规则（需 sudo），源: $RULE_SRC"
  echo "请先编辑 $RULE_SRC 中的 idVendor / idProduct，与 lsusb 一致。"
  read -r -p "已编辑并继续? [y/N] " ok
  if [[ "${ok:-}" != "y" && "${ok:-}" != "Y" ]]; then
    echo "已取消。（非交互安装可加参数: $0 -y）"
    exit 0
  fi
fi

sudo cp "$RULE_SRC" "$RULE_DST"
sudo udevadm control --reload-rules
sudo udevadm trigger
echo "已安装: $RULE_DST"
echo "请重新插拔 USB 串口设备一次，或重启电脑。"
echo "建议 launch 里 serial_port 使用: /dev/serial/by-id/... 稳定路径。"
