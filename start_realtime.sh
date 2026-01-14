#!/bin/bash
# 实时控制启动脚本

cd /home/woo/manus_1215_md/ros2
source /opt/ros/humble/setup.bash
source install/setup.bash
export LD_LIBRARY_PATH=/home/woo/manus_1215_md/linux64:$LD_LIBRARY_PATH

echo "=========================================="
echo "X-Hand M1 实时控制启动脚本"
echo "=========================================="
echo ""
echo "请在3个终端中分别运行以下命令："
echo ""
echo "【终端1 - 手套数据发布】"
echo "cd /home/woo/manus_1215_md/ros2"
echo "source /opt/ros/humble/setup.bash"
echo "source install/setup.bash"
echo "ros2 run manus_ros2 manus_data_publisher"
echo ""
echo "【终端2 - 数据转发】"
echo "cd /home/woo/manus_1215_md/ros2"
echo "source /opt/ros/humble/setup.bash"
echo "source install/setup.bash"
echo "ros2 run glove read_and_send_topic"
echo ""
echo "【终端3 - X-Hand控制（GCAN）】"
echo "cd /home/woo/manus_1215_md/ros2"
echo "source /opt/ros/humble/setup.bash"
echo "source install/setup.bash"
echo "export LD_LIBRARY_PATH=/home/woo/manus_1215_md/linux64:\$LD_LIBRARY_PATH"
echo "ros2 run retargeting xhand_m1_controller --ros-args \\"
echo "  -p use_gcan:=true \\"
echo "  -p is_left:=true \\"
echo "  -p gcan_device_index:=0 \\"
echo "  -p gcan_can_index:=0"
echo ""
echo "=========================================="

