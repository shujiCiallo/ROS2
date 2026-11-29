# 技术路线图：从 Python PPO 基线到工程化 / Sim2Real

> 原则：**先固化基线，再扩展能力**。
> 阶段顺序：① 基线可复现 → ② C++/ROS 2 工程化 → ③ 域随机化 → ④ Isaac Lab 并行训练 → ⑤ Sim2Real 部署。
> 每项完成后在 `EXPERIMENTS.md` 中记录配置、种子、曲线与结论。

---

## 阶段 0：基线可复现

- [x] 整理 `BASELINE.md`：状态/动作/奖励/终止、场地、传感器、训练配置
- [x] 导出真实训练曲线与模型步数 → `EXPERIMENTS.md` E0、`records/tensorboard_scalars.json`
- [x] 归档旧 TensorBoard run（PPO_1–7），只保留基线 PPO_8
- [x] 固定随机种子：`train.py` argparse → `set_global_seed()` → `PPO(seed=)`；`GazeboEnv.reset()` 继续使用被固定的全局 `random`（详见 `EXPERIMENTS.md` E1）
- [ ] 三次不同种子复跑，报告 reward 均值 ± 方差 → **移至阶段 4（Isaac Lab）**：Gazebo 实时仿真抖动大、单 seed 训练数小时，多 seed 统计在 GPU 并行环境做才有意义
- [x] 复核 `BASELINE.md` 第 2 节 MDP 定义无遗漏（2.1 状态 / 2.2 动作 / 2.3 奖励 / 2.4 终止 / 2.5 reset 随机化）

---

## 阶段 1：C++ 与 ROS 2 工程化

- [ ] 用 `rclcpp` 重写速度指令发布节点：`/diff_drive_controller/cmd_vel_unstamped`
- [ ] 加入安全校验：速度限幅（|v|≤0.5、|w|≤1.5）、超时停机、异常输入拒绝
- [ ] 实现状态订阅：`/scan`、`/gazebo/model_states`、`/bumper`
- [ ] 理解 `rclcpp` 与 `rclpy` 差异（执行器、回调组、参数、生命周期）
- [ ] 理解 ROS 2 生命周期管理（`rclcpp_lifecycle`）与 DDS QoS/发现机制
- [ ] 验收：C++ 节点稳定收发控制指令，功能与 Python 基线等价

---

## 阶段 2：Gazebo 域随机化

- [ ] `reset()` 扩展初始位姿随机化范围（位置扰动、yaw 均匀采样）
- [ ] 随机化物理参数：摩擦系数（`<mu1>/<mu2>`）与质量
- [ ] 随机化传感器噪声：IMU 高斯噪声（随机 stddev）
- [ ] 设定合理范围，确认 reward 不崩溃
- [ ] 对比"无域随机化"与"有域随机化"策略在变化物理参数下的鲁棒性

---

## 阶段 3：C++ 链路闭环 + Isaac Sim 接入

- [ ] 用 C++ 节点复现 PPO 数据采集链路（观测发布、动作执行）
- [ ] 形成工程化闭环：C++ 控制 + 域随机化 + PPO 训练
- [ ] 安装 Isaac Sim，跑通第一个场景
- [ ] 导入 `four_wheel_bot` URDF，配置 lidar / IMU / contact 传感器
- [ ] 打通与 ROS 2 的通信，实现场景随机化

---

## 阶段 4：Isaac Lab 并行训练

- [ ] 跑通官方并行 PPO 示例（Ant 或 Humanoid locomotion）
- [ ] 理解 GPU 并行环境 VecEnv 原理（批处理、同步/异步向量环境）
- [ ] 将 Gazebo 的 41 维观测 + 2 维动作映射到 Isaac Lab 任务
- [ ] 并行 PPO 训练，与 Gazebo 基线对比 fps、收敛曲线、达到 reward 500 的墙钟时间
- [ ] 量化训练速度提升倍数

---

## 阶段 5：Sim2Real 与 C++ 部署

- [ ] PyTorch 策略导出为 ONNX（或 TorchScript）
- [ ] 使用 LibTorch（PyTorch C++ 前端）在 ROS 2 C++ 节点中加载策略并实时推理
- [ ] 理解系统辨识与域随机化关系，在仿真中调质量/摩擦/延迟匹配真实分布
- [ ] 完整 Demo：训练 → ONNX 导出 → C++ 推理 → 控制 Gazebo 中模型

---

## 补充：MuJoCo（了解即可）

- [ ] 了解 MJCF 建模格式，跑通 `humanoid` 或 `half_cheetah` PPO 示例
- [ ] 理解其在快速接触动力学与 RL 基准中的定位

---

## 对比指标约定

所有阶段与基线对比时固定使用：`ep_rew_mean`、收敛到 reward 500 所需步数、`ep_len_mean`、碰撞率、fps。
