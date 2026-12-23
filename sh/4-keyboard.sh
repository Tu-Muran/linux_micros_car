#!/bin/bash

# ================= 环境配置 ====================
ROS_SETUP="/opt/ros/humble/setup.bash"
MYBOT_SETUP="$HOME/Desktop/my_program/linux_control_esp32s3/my_bot/install/setup.bash"

# ================= 检查环境 ====================
for file in "$ROS_SETUP" "$MYBOT_SETUP"; do
    if [ ! -f "$file" ]; then
        echo "[ERROR] 找不到环境文件: $file"
        exit 1
    fi
done

# ================= 加载 ROS 环境 ====================
source "$ROS_SETUP"
source "$MYBOT_SETUP"

# ================= 启动键盘控制 ====================
echo "===== Teleop Twist Keyboard ====="
echo "[INFO] 正在启动键盘遥控节点..."
echo "[INFO] 使用键盘方向键控制机器人，按 Ctrl+C 退出"

ros2 run teleop_twist_keyboard teleop_twist_keyboard

echo ""
echo "===== Teleop 已退出 ====="
