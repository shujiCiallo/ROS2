# 可复现实验记录

> 这份记录回答：这个基线是怎么跑出来的、别人（或未来的你）怎么复现、每一步改了什么。
> 数据来自真实产物，细节可追溯到 `~/ros2_ws/ppo_tensorboard/PPO_8/` 与模型权重。

---

## 实验 E0：基线 PPO（当前冻结版本）

### 目的

在 12×12 障碍场地训练一个能避障前进的四轮机器人，作为后续所有工程化改动的对比基准。

### 环境前提

| 项 | 版本/值 |
| --- | --- |
| OS | Ubuntu 22.04（VMware 虚拟机） |
| ROS 2 | Humble |
| Gazebo | Classic 11.10.2 |
| Python | 3.10 |
| stable-baselines3 | 已安装（支持 `MlpPolicy` / `check_env`） |
| TensorBoard | 2.21.0 |

### 复现步骤

```bash
# 终端 1：编译（若源码有改动）
cd ~/ros2_ws
colcon build --symlink-install
source install/setup.bash

# 终端 1：启动 Gazebo（无图形桌面用 gui:=false；有桌面可设 GUI=true）
~/scripts/start_gazebo_rl.sh
# 等价于：ros2 launch my_four_wheel_bot gazebo.launch.py gui:=false

# 终端 2：启动训练
~/scripts/start_train_rl.sh
# 等价于：
#   source /opt/ros/humble/setup.bash
#   source ~/ros2_ws/install/setup.bash
#   cd ~/ros2_ws
#   python3 src/my_four_wheel_bot/scripts/train.py

# 观察曲线（本机端口转发后浏览器打开 http://127.0.0.1:6006）
~/tb_server.sh start
```

### 训练配置快照

```python
PPO("MlpPolicy", env, learning_rate=3e-4, n_steps=2048,
    ent_coef=0.01, tensorboard_log="./ppo_tensorboard/")
total_timesteps = 300000
max_episode_steps = 400
step_duration = 0.1          # 10 Hz 控制
seed = None                  # ⚠ 未固定，基线已知缺陷
```

### 实测结果

| 指标 | 值 |
| --- | --- |
| 模型权重 | `ppo_four_wheel_bot.zip`，201001 bytes |
| 权重保存步数 | 232457 |
| TensorBoard 最后记录步数 | 336905（续训产生） |
| `ep_rew_mean` | 5.0 → 596.4（峰值 642.4） |
| 收敛到 ~500 的步数 | 约 75000 |
| `ep_len_mean` | 332 → 386（上限 400） |
| FPS | 3–7（单环境 Gazebo） |
| `entropy_loss` | -2.83 → -1.83 |
| `value_loss` | 25.9 → 34.0（峰值 280.7，有波动） |

完整标量曲线导出在 `records/tensorboard_scalars.json`（由 event 文件解析，非手填）。

### 关键事件时间线（模型迭代史）

| 阶段 | 事件 | 教训 |
| --- | --- | --- |
| 早期 | 修改奖励函数后续训旧模型，出现报错/异常 | 奖励函数改变后 value function 错配，应重新训练而不是续训 |
| PPO_1–7 | 多次调参实验 | 已归档到 `~/ppo_tensorboard_archive_20261125/`，当前基线只保留 PPO_8 |
| 地图 4×4 → 12×12 | 场地扩大，出生点重设，位姿归一化从 /2 改为 /6，`max_episode_steps` 延长到 400 | 地图变大后要同步检查奖励尺度与归一化 |
| "胆小鬼"问题 | 早期模型只会直走、遇障就停 | 加"少量转弯"奖励（v>0.05 且 0.1≤|w|≤0.8 时 +0.5）解决；这是奖励工程面试素材 |
| bumper 弹飞 | contact 传感器配置导致碰撞时整车被弹飞 | joint 改 `fixed` + `preserveFixedJoint`，调 mu/kp/kd/minDepth；见 BASELINE.md 第 3 节 |
| odom 跨 episode 累加 | reset 后观测带上一局位置 | 位姿源改为 `/gazebo/model_states` 50Hz |

### 复现注意事项

1. **先起 Gazebo 再起训练**：`GazeboEnv.__init__` 会等 `/gazebo/set_entity_state` 服务（30s 超时）和三个话题（20s 超时）。
2. **无头环境**：VM 重启后可能停在 GDM，shuji 无 X 权限，`gui:=false` 是可靠路径。
3. **杀进程**：gzserver 忽略 SIGTERM，用精确 PID `kill -9`；不要用 `pkill -f "ros2 launch ..."`（会误杀 SSH 会话）。
4. **TensorBoard 端口转发**：宿主机用 `ssh -L 6006:127.0.0.1:6006`（详见原 `tensorboard_tunnel.bat`）。
5. **续训会保留步数**：`PPO.load` 后 `num_timesteps` 延续，TensorBoard 会出现多个 event 文件；解析曲线要按 wall_time 排序。

---

## 实验 E1（待做）：固定随机种子后的可复现基线

**目标**：让 E0 能在相同种子下重现曲线，作为所有后续对比的对照。

**改动清单**：
- `train.py` 增加 `--seed` 参数，设置 `random.seed` / `np.random.seed` / `torch.manual_seed` / `torch.backends.cudnn.deterministic=True`。
- `GazeboEnv.reset()` 用 `self.np_random`（Gymnasium 注入的 seeded RNG）替代全局 `random`。
- 固定 Gazebo 物理步长与障碍物布局（已固定）。
- 记录三次不同种子的曲线，报告均值±方差。

**验收**：同样种子重跑，`ep_rew_mean` 曲线在容差内重合；结果回填本文件。

---

## 实验 E2（待做）：C++ 控制节点重写

**目标**：把速度指令发布 + 安全校验迁到 `rclcpp`，验证功能等价。

**对比项**：控制指令频率、延迟、碰撞率与 E1 基线一致。

---

## 实验 E3（待做）：Gazebo 域随机化

**目标**：reset 时随机化初始位姿（已有）+ 摩擦/质量 + IMU 噪声；对比有无随机化的策略鲁棒性。

**对比项**：同一策略在不同物理参数下的碰撞率、reward 方差。

---

## 实验 E4（待做）：Isaac Lab 并行 PPO

**目标**：把状态/动作空间映射到 Isaac Lab，跑通并行 PPO，与 Gazebo 基线对比。

**对比项**：达到 reward 500 的墙钟时间、fps、收敛曲线形状。

---

## 实验记录模板

新实验请复制下面这块：

```markdown
### 实验 E<N>：<标题>
- 日期：
- 假设：
- 改动：（commit hash）
- 配置/种子：
- 结果指标：
- 结论：
- 是否可作为新基线：
```
