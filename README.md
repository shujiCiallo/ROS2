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
├── docs/                        # 基线文档 / 实验记录 / 路线图（即上面三份）
├── records/                     # TensorBoard 标量导出
└── tools/                       # 辅助脚本（启动 / 曲线导出）
```

## 关键事实速览

- **观测**：36 维雷达 + `[x, y, yaw, vx, wz]` = 41 维；位姿来自 `/gazebo/model_states`（50Hz），避免里程计跨 episode 累加。
- **动作**：`[v, w]`，v∈[-0.5,0.5] m/s，w∈[-1.5,1.5] rad/s，10Hz 控制。
- **奖励**：前进(+5·max(v,0)) + 少量转弯(+0.5) − 碰撞(50) − 时间(1) − 贴墙惩罚。
- **终止**：bumper 碰撞 或 400 步截断。
- **结果**：ep_rew_mean 5.0 → 596（峰值 642），约 7.5 万步收敛；FPS 仅 3–7（单环境瓶颈）。
- **基线说明**：冻结基线为无 seed 版本（`runs/s42`）；当前训练已支持 `--seed` 与 `--no-domain-rand`，`value_loss` 仍有波动。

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

## 最近修改（2026-12-04）

本轮把训练从"单一固定环境"升级为"默认域随机化 + 周期检查点 + 安全层闭环"，冻结基线保持不动。

| 项 | 改动 | 文件 |
| --- | --- | --- |
| 域随机化 | 默认开启，每 episode 重采样 5 类参数：雷达噪声 σ(0,0.03m)+偏差(±0.04m)、电机增益(0.8~1.2)、延迟(0~2 帧)、执行噪声 σ(0,0.02)、起步速度扰动(0~0.15m/s)；观测与奖励均按扰动后的实际执行值计算 | `scripts/gazebo_env.py` |
| 关闭开关 | `--no-domain-rand` 关闭随机化以复现旧基线；输出目录自动分流 `runs/dr_s<seed>`（开启）/ `runs/s<seed>`（关闭），不覆盖冻结基线 | `scripts/train.py` |
| 周期检查点 | `CheckpointCallback` 每 20480 步（10×n_steps）存到 `checkpoints/`，`--ckpt-freq` 可调；与主模型分离 | `scripts/train.py` |
| 安全层修复 | safe_controller 角速度字段 `linear.z`→`angular.z`、输出话题改 `/diff_drive_controller/cmd_vel_unstamped`、看门狗阈值 0.2s→0.5s（与底层 `cmd_vel_timeout` 对齐） | `src/safe_controller_cpp` |
| 话题分层 | 训练动作经 remap 发到 `/rl_action`，由 safe_controller 限幅/看门狗后输出到控制器，训练脚本零改动 | `tools/start_train_rl.sh` |
| 留出域评估 | 新脚本注入固定域参数（train/mild/hard 三档），统计 ep_rew、碰撞率、成功率，不改环境源码 | `tools/eval_holdout.py` |
| 脚本归位 | ROS 2 脚本统一移到 `~/ros2_ws/scripts/`，`nvim-editor` 移到 `~/.local/bin/` | — |

### 当前训练与对比计划

- 新训练：`--seed 42 --steps 300000`，默认域随机化，输出 `runs/dr_s42/`（含 `checkpoints/`）。
- 旧基线权重：`runs/s42/ppo_four_wheel_bot.zip`（无域随机化），作为对照组。
- **对比前提**：第一个检查点（20480 步）出现后才有域随机化策略权重可评估。
- 评估方式：独立 `ROS_DOMAIN_ID=43` + `GAZEBO_MASTER_URI=11346` 起第二个 Gazebo 作留出域环境，用 `eval_holdout.py --preset all` 在 mild/hard（超出训练范围的参数）上各跑 20 局，与旧基线同条件对比 ep_rew / 碰撞率 / 成功率。
- 用法见 `python3 tools/eval_holdout.py --help`。
