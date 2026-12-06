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

## 实验 E1（代码完成，真实训练待做）：固定随机种子

**目标**：让训练随机源可固定，为后续所有对比实验提供确定性基线。

**状态（2026-11-29）**：代码已实现，并通过"不启动仿真"的复现性验证（seed 42 两次随机序列完全一致、seed 43 不同）；**尚未用真实 Gazebo 训练端到端验证**。E0 基线仍为无 seed 的历史产物（见 `BASELINE.md` 7.1）。

**实际改动清单**：
- `train.py`：argparse 解析 `--seed` → `set_global_seed(args.seed)`（固定 `random` / `numpy` / `torch`）→ `PPO(..., seed=args.seed)`；输出按 seed 隔离到 `runs/s<seed>/`。
- `utils/seed.py`：`set_global_seed()` 固定三类 RNG，开启 `torch.use_deterministic_algorithms(True)`；`PYTHONHASHSEED` 由 `start_train_rl.sh` 在进程启动前 export（进程内设置无效）。
- `GazeboEnv.reset()`：**保持用全局 `random` 采样出生点**，因为它已被 `set_global_seed` 固定。不需要改用 `self.np_random`——那是 Gymnasium 注入的独立 RNG，改错反而断链。
- `start_train_rl.sh`：参数化 `[SEED] [DOMAIN_ID] [GZ_PORT] [STEPS]`，修正 `1logs` 拼写错误。

**验收（部分完成）**：
- [x] 同一 seed 连续两次随机序列完全一致（离线验证，不启动仿真）
- [ ] 真实训练端到端复现：同 seed 从零跑两次，对比 TensorBoard 曲线趋势（待做，不阻塞进入阶段 1）
- [ ] 三次不同种子复跑，报告均值±方差 → **已移到阶段 4（Isaac Lab）**。理由：Gazebo 实时仿真 `step()` 靠 `time.sleep`、物理与话题时序抖动，多 seed 统计信息量低且单次训练数小时；Isaac Lab GPU 并行环境几分钟即可完成。

**结论**：seed 链路已接通，阶段 0 的"可复现代码"部分完成；多 seed 统计推迟到并行训练阶段。

---

## 实验 E2：域随机化留出域验证（完成，结论有边界）

- 日期：2026-12-06（13:03 评估完成，13:58 修正分析结论）
- 假设：训练时对雷达噪声、电机增益、控制延迟、执行噪声、起步扰动做随机化，能提升策略在"没见过的参数组合"下的鲁棒性。
- 改动：`domain_rand=True` 默认开启；`train.py` 加 CheckpointCallback；`eval_holdout.py` 用 monkey-patch 固定域参数（零改动 `gazebo_env.py`）
- 配置/种子：seed 42；DR 检查点 207172 步；基线 `runs/s42/ppo_four_wheel_bot.zip`；domain 43 独立 Gazebo（端口 11346）；train/mild/hard 各 20 局
- **DR 策略结果**（`runs/dr_s42/eval_holdout.json`）：

| 档位 | ep_rew_mean | ep_rew_std | 碰撞率 | 成功率 |
| --- | --- | --- | --- | --- |
| train（域内） | 378.38 | 419.63 | 5% | 95% |
| mild（留出轻度） | 268.93 | 267.68 | 0% | 100% |
| hard（留出重度） | 209.69 | 206.40 | 0% | 100% |

- **基线结果**（`runs/s42/eval_holdout.json`）：

| 档位 | ep_rew_mean | ep_rew_std | 碰撞率 | 成功率 |
| --- | --- | --- | --- | --- |
| train（域内） | -111.70 | 196.98 | 25% | 75% |
| mild（留出轻度） | -201.87 | 235.66 | 15% | 85% |
| hard（留出重度） | -52.85 | 234.76 | 0% | 100% |

- **结论（修正版，见 `docs/E2_robustness.md`）**：
  - 基线域内奖励为负（-111.70），**泛化衰减指标失效**：基线从 -111 "涨"到 -52 是躺平少犯错，不是鲁棒；早期脚本据此判定"DR 不如基线"是错的，已修正。
  - 可以确认的正面信号：DR 在三档的绝对奖励和碰撞率全面占优；留出域平均碰撞率 0% vs 基线 8%、成功率 100% vs 92%。DR 奖励从 378 降到 210 但跑满 400 步、零碰撞，是**变保守**而非崩溃。
  - **不能确认**：基线不合格，无法给出"DR 提升多少鲁棒性"的可信定量结论，也不能据此调整随机化范围。
  - 下一步：用同 seed、同 30 万步、仅关闭 `domain_rand` 的基线重训，在相同留出域重跑评估。
- 是否可作为新基线：暂不，先补合格基线。

---

## 实验 E3（待做）：C++ 观测发布 + 控制节点重写

**目标**：把雷达/位姿打包搬到 C++ 节点，订阅 `/rl_action` 驱动底盘；速度指令发布 + 安全校验也迁到 `rclcpp`，形成完整 episode，安全层仍生效。

**对比项**：C++ 链路与 Python 基线的功能等价性、控制指令频率、延迟、碰撞率、fps。

---

## 实验 E4（待做）：Isaac Lab 并行 PPO

**目标**：把状态/动作空间映射到 Isaac Lab，跑通并行 PPO，与 Gazebo 基线对比。

**对比项**：达到 reward 500 的墙钟时间、fps、收敛曲线形状。

---

## 阶段 C 验证记录：TF2 + rosbag2 碰撞复盘（2026-12-06）

- 目标：验证 TF2 坐标树 + rosbag2 回放能否支撑"碰撞复盘"——即调 RL 观测问题时，能直接看到传感器数据，而不是靠日志猜。
- **关键发现**：TF 树不需要从零建。`gazebo.launch.py` 里的 `robot_state_publisher` 已自动发布静态关节变换；真实树为 `odom → base_footprint → base_link → laser_link / imu_link / bumper_link + 4 个轮子`。`/scan` 的 `frame_id = laser_link`，里程计话题是 `/diff_drive_controller/odom`。
- 方法：在练习沙盒 domain44 录制一次撞墙 episode（`~/bags/collision_demo`，12.4 s / 1945 条消息 / 5 话题），在独立 domain45 循环回放（避开真实 Gazebo 同名话题干扰）。写了 `analyze_bag_replay.py` 从 bag 直接提取验收数据，无需 rviz2 / GUI。

- **验收结果**：

| 验收项 | 结果 |
| --- | --- |
| 雷达是否提前看到墙 | 是。碰撞前正前方持续 0.350 m，碰撞瞬间 0.219 m（雷达量程 0.1–10 m / 360 束）。学到了信号但没避让——发的是固定速度直顶 |
| TF 链各跳发布者 | `/tf_static`（robot_state_publisher）：base_footprint→base_link→laser/imu/bumper；`/tf`（gazebo/diff_drive_controller）：odom→base_footprint + 4 轮 |
| bag 是否可复现 | 是。时间戳 0 次倒序，`ros2 bag play` 按记录时间戳原样重放；前提是回放时不要让真实 Gazebo 同时发布同名话题 |

- **踩坑与修复**：rviz2 回放"没反应"的根因是默认配置 `~/.rviz2/default.rviz` 只有 Grid/TF/RobotModel、**没有 LaserScan 显示项**，且 bag 未录 `/robot_description` 导致 RobotModel 空白，加上 bag 仅 12 s 播完即止。解决：生成 `replay.rviz`（加 LaserScan 订阅 `/scan`、`Fixed Frame: odom`、禁用 RobotModel），并在独立 domain 循环播放。
- 结论：阶段 C 核心两项（TF2 + rosbag2）验收通过，调试能力从"猜日志"升级为"看数据"。剩余 QoS 实测与 lifecycle 节点改造暂缓（QoS 已有现成教材：回放时的 `/tf` 混合 QoS 告警）。
- 是否可作为新基线：不适用（工具链验证，非策略实验）。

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
