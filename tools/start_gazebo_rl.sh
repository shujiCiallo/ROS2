#!/bin/bash
# Launch Gazebo simulation for RL training (headless by default; set GUI=true for gzclient).
source /opt/ros/humble/setup.bash
source /home/shuji/ros2_ws/install/setup.bash
export DISPLAY=${DISPLAY:-:0}
exec ros2 launch my_four_wheel_bot gazebo.launch.py gui:=${GUI:-false}
