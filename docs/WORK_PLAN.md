# 工作清单：从 Python PPO 起点到工程化 / Sim2Real

> 总原则：**先固化基线，别急着堆 RL 算法**。
> 优先级：① C++/ROS 2 + Gazebo 工程化 → ② Isaac Sim/Lab 并行训练 → ③ ONNX/LibTorch + Sim2Real → 补充 MuJoCo → 最后简历对齐。
> 本清单对应路线图的 4 周最小行动计划，每项完成请在 `[ ]` 打勾并回填 `EXPERIMENTS.md`。

---

## 第 0 阶段：固化基线（本周完成）

- [x] 整理 `BASELINE.md`：环境定义（状态/动作/奖励/终止）、场地、传感器、训练配置
- [x] 提取真实训练曲线 + 模型步数 → `EXPERIMENTS.md` E0、 `records/tensorboard_scalars.json`
- [x] 归档旧 TensorBoard run（PPO_1–7），只留当前基线 PPO_8
- [x] 建 GitHub 仓库 `ros2` 并推送基线
- [ ] **固定随机种子**（`train.py` + `GazeboEnv.reset()` 用 seeded RNG）→ E1
- [ ] 三次不同种子复跑，报告 reward 均值±方差
- [ ] 补齐"胆小鬼问题"分析（已写入 BASELINE.md 第 2.3、EXPERIMENTS.md 时间线，可再补曲线截图）
- [ ] 明确记录当前 Gazebo 环境完整 MDP（已在 BASELINE.md 第 2 节，复核无遗漏）

**产出**：可复现实验记录 + 基线文档（✅ 已建骨架，种子待补）
**目的**：后面 Isaac Lab 和 C++ 部署都和这个基线对比。

---

## 第 1 周：夯实工程底座 —— C++ 与 ROS 2

- [ ] C++ 基础：类、智能指针（`shared_ptr`/`unique_ptr`）、CMake、多线程基础
- [ ] 用 `rclcpp` 重写核心控制节点：速度指令发布 `/diff_drive_controller/cmd_vel_unstamped`
- [ ] 加安全校验逻辑：速度限幅（|v|≤0.5、|w|≤1.5）、超时停障、异常输入拒绝
- [ ] 实现状态订阅节点：`/scan`、`/gazebo/model_states`、`/bumper`
- [ ] 理解 `rclcpp` vs `rclpy` 差异（执行器、回调组、参数、生命周期）
- [ ] 理解 ROS 2 生命周期管理（`rclcpp_lifecycle`）
- [ ] 了解 DDS 底层通信机制基本概念（QoS、发现机制、可靠性/时效策略）
- [ ] 验收：`ros2 run` 一个 C++ 节点能稳定发布/订阅控制指令，带安全校验 → E2

**验收标准**：C++ 节点跑通 + 与 E1 基线功能等价对比。

---

## 第 2 周：Gazebo 仿真环境工程化 —— 域随机化

- [ ] `reset()` 随机化机器人初始位姿（位置/朝向已有，扩展扰动范围）
- [ ] URDF/World 随机化摩擦系数（`<mu1>/<mu2>`）与质量（通过 `/gazebo/set_entity_state` 或重新生成模型）
- [ ] 传感器噪声随机化：IMU 高斯噪声（`enable_noise=true`，随机 stddev）
- [ ] 设定合理随机化范围，不破坏训练稳定性（先小范围，观察 reward 不崩）
- [ ] 对比"无域随机化"vs"有域随机化"策略鲁棒性（同一策略跨物理参数测试）→ E3

**里程碑产出**：具备域随机化能力的仿真环境 + 鲁棒性对比数据。

---

## 第 3 周：C++ 节点复现 PPO 流程 + 启动 Isaac Lab

- [ ] 用 C++ 节点复现现有 PPO 训练的数据采集链路（观测发布、动作执行）
- [ ] 形成第一个工程化里程碑：C++ 控制链路 + 域随机化 + PPO 训练闭环
- [ ] 安装 Isaac Sim 并跑通第一个场景
- [ ] 导入 `four_wheel_bot` 的 URDF 到 Isaac Sim
- [ ] 配置传感器（lidar / IMU / contact）
- [ ] 学习与 ROS 2 通信（`ros2_bridge` / `Isaac Simulation Gateway`）
- [ ] 做场景随机化（Isaac 的 `domain randomization` 机制）

**里程碑产出**：C++ 工程化闭环 + Isaac Sim 中可运行的机器人场景。

---

## 第 4 周及以后：Isaac Lab 并行训练（核心差异化）

- [ ] 在 Isaac Lab 跑通官方并行 PPO 示例（Ant 或 Humanoid locomotion）
- [ ] 理解 GPU 并行环境 VecEnv 原理（`VecEnv` / `SyncVectorEnv` / `AsyncVectorEnv` / GPU tensor 批处理）
- [ ] 把 Gazebo 环境的 41 维观测 + 2 维动作映射成 Isaac Lab 任务
- [ ] 并行 PPO 训练，与 Gazebo 基线对比：fps、收敛曲线、达到 reward 500 的墙钟时间 → E4
- [ ] 量化训练速度提升倍数（这是简历上的关键数字）

**里程碑产出**：Isaac Lab 并行 PPO 项目 + 与 Gazebo 基线的对比分析。

---

## 第 5 阶段：Sim2Real 与 C++ 部署（方向二闭环）

- [ ] PyTorch 策略导出为 ONNX（或 TorchScript）
- [ ] 学习 LibTorch（PyTorch C++ 前端）
- [ ] ROS 2 C++ 节点加载策略并实时推理
- [ ] 理解系统辨识与域随机化关系
- [ ] 在仿真中调质量/摩擦/延迟参数匹配真实世界分布
- [ ] 完整 Demo：训练 → ONNX 导出 → C++ 节点加载 → 控制 Gazebo 中模型

**里程碑产出**：`训练 → 导出 → C++ 推理 → 控制` 完整链路 Demo。

---

## 补充：MuJoCo（了解即可，不主攻）

- [ ] 了解 MJCF 建模格式
- [ ] 跑通 `humanoid` 或 `half_cheetah` 的 PPO 示例
- [ ] 理解其在快速接触动力学与 RL 基准中的定位

**目标**：知识广度，不投入主攻时间。

---

## 最后：项目整合与简历重构

不要只写"用 PPO 训练了避障小车"，拆成三条项目：

1. **Gazebo 工程化项目**：ROS 2 + Gazebo + C++ 控制节点 + 域随机化 + PPO 鲁棒避障
2. **Isaac Lab 高性能训练项目**：GPU 并行 RL 管线，训练速度提升 X 倍，locomotion 策略
3. **Sim2Real 部署项目**：Isaac Lab 训练 → ONNX 导出 → LibTorch + ROS 2 C++ 实时推理

技能清单对齐：Python/C++、ROS 2、PyTorch、Isaac Sim/Lab、MuJoCo（了解）、Gazebo、PPO/SAC、域随机化、ONNX/LibTorch。

---

## 核心提醒

> 重点不是继续堆 RL 算法，而是把已有 PPO 项目做成**可复现的 Gazebo 工程基线**，
> 然后尽快进入 **Isaac Lab 并行训练** 和 **C++ 部署**。这两点在本科生简历中最突出。
