#!/bin/bash

# ================= 环境配置 ====================
ROS_SETUP="/opt/ros/humble/setup.bash"
MICROROS_SETUP="$HOME/microros_ws/install/setup.bash"
LADA_SETUP="$HOME/Desktop/my_program/linux_control_esp32s3/lada/install/setup.bash"
MYBOT_SETUP="$HOME/Desktop/my_program/linux_control_esp32s3/my_bot/install/setup.bash"

# ================= 检查环境 ====================
for file in "$ROS_SETUP" "$MICROROS_SETUP" "$LADA_SETUP" "$MYBOT_SETUP"; do
    if [ ! -f "$file" ]; then
        echo "[ERROR] 找不到环境文件: $file"
        exit 1
    fi
done

SOCAT=$(command -v socat)
if [ -z "$SOCAT" ]; then
    echo "[ERROR] 未安装 socat"
    exit 1
fi

if ! command -v gnome-terminal >/dev/null 2>&1; then
    echo "[ERROR] 未找到 gnome-terminal"
    exit 1
fi

# ================= 输入一次 sudo 密码 ====================
echo "[INFO] 请输入 sudo 密码（输入时不回显）："
read -s SUDO_PW
echo ""

# 先做一次认证，顺便验证密码是否正确
echo "$SUDO_PW" | sudo -S -v || { echo "[ERROR] sudo 认证失败，请检查密码"; exit 1; }

# ================= 环境加载命令 ====================
ENV_CMD="source '$ROS_SETUP'; source '$MICROROS_SETUP'; source '$LADA_SETUP'; source '$MYBOT_SETUP';"

# ================= 创建终端窗口 ====================
gnome-terminal --window --title="Robot Control"
sleep 0.5

# ================= 添加标签页函数 ====================
add_tab() {
    local title="$1"
    local command="$2"

    gnome-terminal --tab --title="$title" -- bash -c "
        $ENV_CMD
        echo '===== $title ====='
        $command
        echo ''
        echo '===== 程序已退出 ====='
        exec bash
    "
}

# ================= 五个任务 ====================

# # 1. micro-ROS Agent
# add_tab "1-microROS-Agent" \
#      "ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888"

# 2. LiDAR TCP —— 关键改动：通过环境变量传入密码，用 sudo -S 读取
add_tab "2-LiDAR-TCP" \
    "env SUDO_PW='$SUDO_PW' bash -c 'echo \"\$SUDO_PW\" | sudo -S \"$SOCAT\" -d -d PTY,link=/dev/ttyLIDAR_WIFI,raw,echo=0,mode=666 TCP-LISTEN:8080,reuseaddr'"

# 3. LiDAR Driver
add_tab "3-LiDAR-Driver" \
    "until [ -e /dev/ttyLIDAR_WIFI ]; do sleep 0.5; done; cd '$HOME/Desktop/my_program/linux_control_esp32s3/lada' && ros2 launch lslidar_driver lsn10_launch.py"

# 4. Robot Bringup
add_tab "4-Robot-Bringup" \
    "ros2 launch mybot_bringup mybot_bringup.launch.py"

# 5. RViz2
add_tab "5-RViz2" \
    "rviz2"

# 6. SLAM Toolbox
add_tab "6-SLAM-Toolbox" \
    "ros2 launch slam_toolbox online_async_launch.py"

echo "[INFO] 五个任务已提交启动"