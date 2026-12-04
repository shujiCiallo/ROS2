#!/bin/bash
# 启动 Gazebo 仿真（无头）。支持多实例：每套用不同的 ROS_DOMAIN_ID + master 端口。
# 用法: start_gazebo_rl.sh [DOMAIN_ID] [GZ_MASTER_PORT]
#   DOMAIN_ID      默认 42
#   GZ_MASTER_PORT 默认 11345（第二套用 11346）
#   环境变量 GUI=true 可临时打开 gzclient
set -e

DOMAIN_ID=${1:-42}
GZ_PORT=${2:-11345}

source /opt/ros/humble/setup.bash
source /home/shuji/ros2_ws/install/setup.bash

export ROS_DOMAIN_ID="$DOMAIN_ID"
export GAZEBO_MASTER_URI="http://127.0.0.1:${GZ_PORT}"
export DISPLAY=${DISPLAY:-:0}

echo "Gazebo: ROS_DOMAIN_ID=$DOMAIN_ID  GAZEBO_MASTER_URI=$GAZEBO_MASTER_URI"
exec ros2 launch my_four_wheel_bot gazebo.launch.py gui:=${GUI:-false}
