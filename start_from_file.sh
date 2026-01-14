#!/bin/bash
# 从文件读取控制启动脚本

cd /home/woo/manus_1215_md
export LD_LIBRARY_PATH=/home/woo/manus_1215_md/linux64:$LD_LIBRARY_PATH

# 默认参数
FILE=${1:-"ros2/glove_data/left_glove_20260108_113113.pkl"}
HAND=${2:-"left"}
SPEED=${3:-"1.0"}

# 检查文件是否存在
if [ ! -f "$FILE" ]; then
    echo "错误: 文件不存在: $FILE"
    echo ""
    echo "用法: $0 [文件路径] [left|right] [速度]"
    echo "示例: $0 ros2/glove_data/left_glove_20260108_113113.pkl left 1.0"
    echo ""
    echo "可用的数据文件:"
    ls -lh ros2/glove_data/*.pkl 2>/dev/null || echo "  未找到数据文件"
    exit 1
fi

echo "=========================================="
echo "X-Hand M1 从文件读取控制"
echo "=========================================="
echo "文件: $FILE"
echo "左右手: $HAND"
echo "播放速度: ${SPEED}x"
echo "=========================================="
echo ""

# 构建命令
CMD="python3 ros2/src/retargeting/retargeting/xhand_from_file.py"
CMD="$CMD --file $FILE"
CMD="$CMD --$HAND"
CMD="$CMD --use-gcan"
CMD="$CMD --gcan-device-index 0"
CMD="$CMD --gcan-can-index 0"
CMD="$CMD --speed $SPEED"

# 运行
echo "启动命令: $CMD"
echo ""
$CMD

