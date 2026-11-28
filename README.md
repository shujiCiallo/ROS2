# ros2 —— Gazebo + PPO 四轮避障机器人基线仓库

本仓库是 ROS 2 Humble + Gazebo Classic 11 环境下，用 PPO 训练四轮差速机器人避障的**工程基线**。
目标是把"能跑"的 Python 训练升级为可复现、可对比、可部署的工程基础，
作为后续 C++ 控制节点、域随机化、Isaac Lab 并行训练、Sim2Real 部署的对照基准。

## 快速导航

> GitHub 仓库首页只会渲染根目录的 `README.md`，其余文档都在 `docs/` 目录下。
> 点击下方链接即可查看渲染后的完整内容。

| 文档 | 内容 |
| --- | --- |
| [docs/BASELINE.md](docs/BASELINE.md) | 基线定义：环境 MDP、奖励设计、训练配置、实测结果、已知问题 |
| [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) | 可复现实验记录：E0 基线复现步骤、实测数据、迭代时间线、后续实验模板 |
| [docs/WORK_PLAN.md](docs/WORK_PLAN.md) | 技术路线图：基线可复现 → C++/ROS 2 → 域随机化 → Isaac Lab → Sim2Real 各阶段里程碑 |
| `records/tensorboard_scalars.json` | 从 event 文件导出的完整标量曲线（真实数据） |

## 目录结构

```
.
├── src/my_four_wheel_bot/       # ROS 2 包（Gazebo 仿真 + RL 环境 + 训练脚本）
│   ├── launch/                  # gazebo.launch.py（gui 可配置，支持无头）
│   ├── worlds/                  # rl_arena.world（12×12 障碍场地）
│   ├── urdf/                    # 机器人描述：底盘 / 传感器 / 控制器
│   ├── config/                  # diff_drive_controller 配置
│   └── scripts/
│       ├── gazebo_env.py        # Gymnasium 环境（41 维观测 / 2 维动作）
│       ├── train.py             # PPO 训练入口
│       └── bumper_brake.py      # bumper 安全制动节点
├── docs/                        # 基线文档 / 实验记录 / 工作清单（即上面三份）
├── records/                     # TensorBoard 标量导出
└── tools/                       # 辅助脚本（启动 / 曲线导出）
```

## 关键事实速览

- **观测**：36 维雷达 + `[x, y, yaw, vx, wz]` = 41 维；位姿来自 `/gazebo/model_states`（50Hz），避免里程计跨 episode 累加。
- **动作**：`[v, w]`，v∈[-0.5,0.5] m/s，w∈[-1.5,1.5] rad/s，10Hz 控制。
- **奖励**：前进(+5·max(v,0)) + 少量转弯(+0.5) − 碰撞(50) − 时间(1) − 贴墙惩罚。
- **终止**：bumper 碰撞 或 400 步截断。
- **结果**：ep_rew_mean 5.0 → 596（峰值 642），约 7.5 万步收敛；FPS 仅 3–7（单环境瓶颈）。
- **已知缺陷**：未固定随机种子；`value_loss` 有波动；模型权重(232457步)与日志(336905步)不同步。

## 复现（简要）

```bash
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
# 终端 1：起 Gazebo
ros2 launch my_four_wheel_bot gazebo.launch.py gui:=false
# 终端 2：训练
cd ~/ros2_ws && python3 src/my_four_wheel_bot/scripts/train.py
```

完整步骤、前提与注意事项见 [docs/EXPERIMENTS.md](docs/EXPERIMENTS.md) 的 E0。

## 后续路线

固化基线 → C++/ROS 2 工程化 → Gazebo 域随机化 → Isaac Lab 并行训练 → ONNX/LibTorch Sim2Real 部署。
详见 [docs/WORK_PLAN.md](docs/WORK_PLAN.md)。
