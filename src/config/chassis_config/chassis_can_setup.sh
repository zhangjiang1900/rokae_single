#!/bin/bash

SCRIPT_DIR="$(cd "$(dirname "$0")" && pwd)"
RULE_FILE="$SCRIPT_DIR/80-can.rules"

DEST_DIR="/etc/udev/rules.d/"

echo " 开始设置 CAN0 udev 规则..."

if [ -f "$RULE_FILE" ]; then
    sudo cp "$RULE_FILE" "$DEST_DIR"
else
    echo "❌ 找不到规则文件: $RULE_FILE"
    exit 1
fi

sudo udevadm control --reload-rules
sudo udevadm trigger

echo "已重新加载 udev 规则, 请插拔USB接口或重启主机"
