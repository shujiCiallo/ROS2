# 基线文档：Gazebo + PPO 四轮避障机器人

> 这是后续所有对比实验（C++ 重写、域随机化、Isaac Lab 并行训练、Sim2Real 部署）的**唯一基线**。
> 文档中的数据来自真实训练产物（TensorBoard event 文件与模型权重），不是估算。
> 最后更新：2026-11-29

---

## 1. 项目概述

| 项目 | 内容 |
| --- | --- |
| 机器人 | `four_wheel_bot`，四轮差速底盘 |
| 仿真器 | Gazebo Classic 11.10.2 + ROS 2 Humble |
| 物理引擎 | ODE（`max_step_size=0.001`，`real_time_factor=1`） |
| 算法 | PPO（stable-baselines3，`MlpPolicy`） |
| 任务 | 在 12m×12m 有障碍场地中避障行走，尽量前进、少碰撞 |
| 训练产物 | `ppo_four_wheel_bot.zip`（201 KB，保存于 232457 步） |

---

## 2. 环境定义（GazeboEnv）

源码：`scripts/gazebo_env.py`

### 2.1 状态空间（观测，41 维）

`spaces.Box(shape=(41,), low=-2.0, high=2.0, dtype=float32)`

| 维度 | 内容 | 处理 |
| --- | --- | --- |
| 0–35 | 360 线激光雷达降采样为 36 个 bin，每个 bin 取 `min` | 除以 `lidar_max=10.0` 归一化到 [0.01, 1.0]；nan/inf 安全处理 |
| 36 | 机器人 x 坐标 | `/6.0`（场地半宽） |
| 37 | 机器人 y 坐标 | `/6.0` |
| 38 | 航向角 yaw | `/π` |
| 39 | 线速度 vx | `/0.5` |
| 40 | 角速度 wz | `/1.5` |

**关键设计决策**：位姿来自 `/gazebo/model_states`（`gazebo_ros_state` 插件 50Hz），**不是** `diff_drive_controller/odom`。原因：轮子积分里程计会跨 episode 累加，导致 `reset()` 后观测里带着上一局的位置。速度仍取 odom。

### 2.2 动作空间（2 维连续）

`spaces.Box(low=[-0.5, -1.5], high=[0.5, 1.5], dtype=float32)`

| 维度 | 含义 | 范围 |
| --- | --- | --- |
| 0 | 线速度 v (m/s) | [-0.5, 0.5] |
| 1 | 角速度 w (rad/s) | [-1.5, 1.5] |

控制频率：`step_duration=0.1s`（10Hz），话题 `/diff_drive_controller/cmd_vel_unstamped`。

### 2.3 奖励函数

```
reward = 0
if bumper_hit:           reward -= 50.0;  done = True      # 碰撞终止
reward += max(v, 0) * 5.0                                   # 只奖励前进，不奖励倒车刷分
if v > 0.05:
    if 0.1 <= |w| <= 0.8: reward += 0.5                     # 鼓励"少量转弯"
    elif |w| > 1.2:       reward -= 0.3                     # 抑制急转
reward -= 1.0                                               # 每步时间惩罚
if min_lidar < 0.2:  reward -= 2.0                          # 贴墙重罚
elif min_lidar < 0.4: reward -= 0.3                         # 靠近障碍轻罚
```

**设计意图**（面试素材）：
- 时间惩罚和"只奖励正前进"是为了防止智能体原地打转或倒车刷分。
- "少量转弯"奖励是针对性修复：早期模型学成了"胆小鬼"——只敢直走、遇到障碍就停，因为转弯没有任何奖励而碰撞惩罚很重。加入温和转弯奖励后才学会绕障。

### 2.4 终止条件

| 类型 | 条件 |
| --- | --- |
| `terminated` | bumper 碰撞（`done=True`） |
| `truncated` | `current_step >= 400`（地图扩大后延长） |

### 2.5 Reset 随机化（当前已有）

从 12 个预设出生点随机选一个（分布在场地四周，避开内部障碍），位置加 ±0.3m 扰动，yaw 均匀随机 `[-π, π]`。通过 `/gazebo/set_entity_state` 服务瞬移；等待新位姿帧到达后才返回观测，避免跨 episode 状态泄漏。

**注意**：这只做了初始位姿随机化，物理参数（摩擦/质量）、传感器噪声尚未随机化——这正是后续"域随机化"阶段要补的（见 WORK_PLAN.md 第 3 阶段）。

---

## 3. 场地与传感器

- 场地：12m×12m，四面围墙（±6m），8 个静态障碍物（box/cylinder/短墙混合）。
- 激光雷达：360 线，0.1–10m，`update_rate=10Hz`，话题 `/scan`。
- IMU：`update_rate=50Hz`，当前 `enable_noise=false`（未参与观测）。
- Bumper：contact 传感器，话题 `/bumper`；joint 用 `fixed` + `preserveFixedJoint=true`，避免碰撞把车弹飞。
- 控制器：`diff_drive_controller`，50Hz，轮距 0.30m，轮半径 0.06m。

---

## 4. 训练配置（train.py）

```python
PPO(
    "MlpPolicy",
    env,
    verbose=1,
    learning_rate=0.0003,
    n_steps=2048,
    ent_coef=0.01,          # 维持探索，新训/续训一致
    tensorboard_log="./ppo_tensorboard/",
)
model.learn(total_timesteps=300000, reset_num_timesteps=not loaded_existing)
```

- 续训逻辑：若 `ppo_four_wheel_bot.zip` 存在则 `PPO.load(...)` 续训，否则新建。
- 环境检查：`check_env(env, warn=True)` 通过（只有 action space 归一化的建议性警告）。
- 随机种子：**当前未固定** —— 这是基线阶段第一要务（见 WORK_PLAN.md 第 1 阶段）。

---

## 5. 实测训练结果（来自 TensorBoard）

数据源：`~/ros2_ws/ppo_tensorboard/PPO_8/events.out.tfevents.*`（4 个 event 文件，因多次续训产生）。

| 指标 | 起始 | 结束 | 峰值 |
| --- | --- | --- | --- |
| `rollout/ep_rew_mean` | 5.0（step 2048） | 596.4（step ~336905） | 642.4 |
| `rollout/ep_len_mean` | 332 | 386 | 400（截断上限） |
| `train/entropy_loss` | -2.83 | -1.83 | -1.80 |
| `train/value_loss` | 25.9 | 34.0 | 280.7（不稳定） |
| `time/fps` | 7 | 6 | 7（最低 3） |

奖励曲线采样点（step → ep_rew_mean）：

| step | 2048 | 38912 | 75776 | 114308 | 151172 | 188036 | 224900 | 263177 | 300041 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| reward | 5.0 | 153.4 | 486.3 | 511.9 | 595.1 | 589.1 | 584.0 | 627.7 | 580.8 |

**解读**：
- 约 7.5 万步时 reward 从 ~5 跃升到 ~486，说明策略在这个阶段学会了稳定前进。
- 之后进入平台期（580–640 震荡），接近单环境 Gazebo 的上限。
- `ep_len_mean` 长期贴着 400 上限，说明大部分 episode 是超时结束而非碰撞终止——避障已经比较稳。
- **fps 只有 3–7**：单环境 Gazebo 是训练速度瓶颈，这是转向 Isaac Lab GPU 并行训练的核心动机。
- `value_loss` 峰值 280 说明价值函数估计有过冲，后续可考虑调 `vf_coef` 或 network 结构。

---

## 6. 已知问题与基线风险

1. **不可复现**：未固定 `random` / `numpy` / `torch` 种子；reset 用 Python `random` 未受控。
2. **配置与代码耦合**：地图半宽 6.0 硬编码在观测归一化里，改地图要改代码。
3. **续训语义**：`PPO.load` 保留 `num_timesteps`，TensorBoard 出现多个 event 文件，曲线拼接需按 wall_time 排序。
4. **单环境瓶颈**：fps 3–7，30 万步实际耗时数小时。
5. **模型与日志不同步**：模型权重保存于 232457 步，TensorBoard 记录到 336905 步（模型保存后仍有续训但权重未更新到最新）。

---

## 7. 基线冻结约定

从本仓库建立起：

- 任何改动（C++ 重写、域随机化、Isaac Lab 迁移）都必须能与本基线对比。
- 对比指标固定为：`ep_rew_mean`、收敛到 500 所需步数、`ep_len_mean`、碰撞率、fps。
- 每次实验写入 `EXPERIMENTS.md`，附上配置、种子、曲线截图路径和结论。


### 7.1 基线产物与种子声明（2026-11-29 补记）

- **本基线无 seed**：训练时未固定 `random` / `numpy` / `torch` 种子，`utils/seed.py` 当时未接入 `train.py`。因此本基线不可逐点复现，但作为一次性冻结锚点有效。
- **唯一冻结锚点**：后续 C++ 重写、域随机化、Isaac Lab 迁移、Sim2Real 部署都以本基线为唯一对比对象；不要为它补 seed 重跑，否则会得到一条不同的基线、破坏对比一致性。
- **基线产物路径（不得覆盖）**：
  - 模型：`~/ros2_ws/ppo_four_wheel_bot.zip`（201 KB，保存于 232457 步）
  - 曲线：`~/ros2_ws/ppo_tensorboard/PPO_8/events.out.tfevents.*`
- **当前状态**：PID 4344 为无 seed 续训，仍写上述旧路径，跑完会更新基线 zip。待其自然结束后，把 zip 与 `PPO_8/` 的 event 文件复制一份到 `records/baseline/` 做冷备份。
- **后续实验**：从 seed=42 起，用改造后的 `scripts/train.py --seed` 与 `~/scripts/start_train_rl.sh SEED DOMAIN_ID GZ_PORT STEPS`；输出自动落到 `runs/s<seed>/`，与基线产物路径隔离，不会互相覆盖。
- **对比口径**：与基线比较时用固定 seed 跑多次取均值±方差，不要拿单次 seed 曲线直接和基线单次曲线比。
