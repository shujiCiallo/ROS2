#!/bin/bash
source /opt/ros/humble/setup.bash
source /home/shuji/ros2_ws/install/setup.bash
export DISPLAY=:0
cd /home/shuji/ros2_ws
exec python3 src/my_four_wheel_bot/scripts/train.py
