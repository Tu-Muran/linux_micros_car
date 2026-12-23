#!/bin/bash

# =====================================================
# 导航一键启动（不含 micro-ROS Agent，请先单独运行 1_micros_agent.sh）
#
# 会开 4 个标签页：
#   1. LiDAR-TCP      socat 串口桥（需要 sudo）
#   2. LiDAR-Driver   lslidar 驱动 -> /scan
#   3. Robot-Bringup  robot_state_publisher + odom->base_footprint TF
#   4. Navigation2    map_server + amcl + nav2 + RViz
#
# 注意：导航时不要再运行 3_create_map.sh（slam_toolbox 会和 amcl
#       抢 map->odom TF），也不要运行 4-keyboard.sh（抢 /cmd_vel）
# =====================================================

# ================= 路径（相对脚本位置，移动工程也不用改） ====================
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(dirname "$SCRIPT_DIR")"                  # 仓库根目录
LADA_WS="$REPO_DIR/linux_code/lada"
MYBOT_WS="$REPO_DIR/linux_code/my_bot"
NAV_MAP="$MYBOT_WS/src/mybot_navigation2/maps/mybot_map.yaml"

ROS_SETUP="/opt/ros/humble/setup.bash"
MICROROS_SETUP="$HOME/microros_ws/install/setup.bash"   # 仅可选加载
LADA_SETUP="$LADA_WS/install/setup.bash"
MYBOT_SETUP="$MYBOT_WS/install/setup.bash"

# ================= 检查环境 ====================
for file in "$ROS_SETUP" "$LADA_SETUP" "$MYBOT_SETUP"; do
    if [ ! -f "$file" ]; then
        echo "[ERROR] 找不到环境文件: $file"
        echo "        请先在对应工作区执行 colcon build 并 source install/setup.bash"
        exit 1
    fi
done

if [ ! -f "$NAV_MAP" ]; then
    echo "[ERROR] 找不到地图文件: $NAV_MAP"
    exit 1
fi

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
ENV_CMD="source '$ROS_SETUP'; [ -f '$MICROROS_SETUP' ] && source '$MICROROS_SETUP'; source '$LADA_SETUP'; source '$MYBOT_SETUP';"

# ================= 创建终端窗口 ====================
gnome-terminal --window --title="Navigation"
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

# ================= 四个任务 ====================

# 1. LiDAR TCP —— 通过环境变量传入密码，用 sudo -S 读取
add_tab "1-LiDAR-TCP" \
    "env SUDO_PW='$SUDO_PW' bash -c 'echo \"\$SUDO_PW\" | sudo -S \"$SOCAT\" -d -d PTY,link=/dev/ttyLIDAR_WIFI,raw,echo=0,mode=666 TCP-LISTEN:8080,reuseaddr'"

# 2. LiDAR Driver —— 等串口设备出现后再启动驱动
add_tab "2-LiDAR-Driver" \
    "until [ -e /dev/ttyLIDAR_WIFI ]; do sleep 0.5; done; cd '$LADA_WS' && ros2 launch lslidar_driver lsn10_launch.py"

# 3. Robot Bringup —— robot_state_publisher / joint_state_publisher / odom TF
add_tab "3-Robot-Bringup" \
    "ros2 launch mybot_bringup mybot_bringup.launch.py"

# 4. Navigation2 —— 等 bringup 起来后再启动，内含 map_server+amcl+nav2+RViz
add_tab "4-Navigation2" \
    "sleep 5; ros2 launch mybot_navigation2 navigation2.launch.py"

    # 5. RViz2


echo "[INFO] 四个任务已提交启动（micro-ROS Agent 请另外运行 sh/1_micros_agent.sh）"
