#!/bin/bash

# ================= 环境配置 ====================
ROS_SETUP="/opt/ros/humble/setup.bash"
MICROROS_SETUP="$HOME/microros_ws/install/setup.bash"

# ================= 检查环境 ====================
for file in "$ROS_SETUP" "$MICROROS_SETUP"; do
    if [ ! -f "$file" ]; then
        echo "[ERROR] 找不到环境文件: $file"
        exit 1
    fi
done

# ================= 加载 ROS 环境 ====================
source "$ROS_SETUP"
source "$MICROROS_SETUP"

# ================= 启动 Agent ====================
echo "===== micro-ROS Agent ====="
echo "[INFO] Transport: UDP4"
echo "[INFO] Port: 8888"

ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888

echo ""
echo "===== micro-ROS Agent 已退出 ====="