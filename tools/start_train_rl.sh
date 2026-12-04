#!/bin/bash
# 启动 PPO 训练。支持多实例：每套用不同 seed / domain / master 端口 / 输出目录。
# 用法: start_train_rl.sh [SEED] [DOMAIN_ID] [GZ_MASTER_PORT] [STEPS]
#   SEED           默认 42
#   DOMAIN_ID      默认 42（与对应 Gazebo 实例一致）
#   GZ_MASTER_PORT 默认 11345（与对应 Gazebo 实例一致）
#   STEPS          默认 300000
set -e

SEED=${1:-42}
DOMAIN_ID=${2:-42}
GZ_PORT=${3:-11345}
STEPS=${4:-300000}

source /opt/ros/humble/setup.bash
source /home/shuji/ros2_ws/install/setup.bash

export PYTHONHASHSEED="$SEED"
export CUBLAS_WORKSPACE_CONFIG=":4096:8"
export PYTHONUNBUFFERED=1
export ROS_DOMAIN_ID="$DOMAIN_ID"
export GAZEBO_MASTER_URI="http://127.0.0.1:${GZ_PORT}"

cd /home/shuji/ros2_ws/src/my_four_wheel_bot
mkdir -p logs runs
LOG="logs/train_seed_${SEED}_d${DOMAIN_ID}.log"

echo "Training: SEED=$SEED DOMAIN=$DOMAIN_ID MASTER=:$GZ_PORT STEPS=$STEPS at $(date)" | tee -a "$LOG"
# remap: RL 原始动作发到 /rl_action（安全层输入），安全层限幅后输出到真实控制器话题。
# 这样训练脚本零改动，基线可复现；去掉下面 --ros-args 一行即回到直连模式。
python3 scripts/train.py --seed "$SEED" --steps "$STEPS" \
    --ros-args -r /diff_drive_controller/cmd_vel_unstamped:=/rl_action \
    2>&1 | tee -a "$LOG"
