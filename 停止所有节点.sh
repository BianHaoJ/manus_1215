#!/bin/bash
# 停止所有X-Hand相关节点

echo "正在停止所有X-Hand相关进程..."

# 停止xhand_m1_controller节点
pkill -f xhand_m1_controller
pkill -f xhand_from_file
pkill -f test_xhand_gcan

# 等待进程结束
sleep 1

# 检查是否还有进程在运行
if pgrep -f "xhand|retargeting" > /dev/null; then
    echo "警告: 仍有相关进程在运行:"
    ps aux | grep -E "xhand|retargeting" | grep -v grep
    echo ""
    read -p "是否强制终止? (y/n) " -n 1 -r
    echo
    if [[ $REPLY =~ ^[Yy]$ ]]; then
        pkill -9 -f "xhand|retargeting"
        echo "已强制终止"
    fi
else
    echo "✓ 所有X-Hand相关进程已停止"
fi

