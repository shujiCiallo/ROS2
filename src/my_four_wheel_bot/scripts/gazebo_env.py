#!/usr/bin/env python3
import threading
import time
import math
import random

import numpy as np
import gymnasium as gym
from gymnasium import spaces

import rclpy
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from rclpy.callback_groups import ReentrantCallbackGroup

from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from gazebo_msgs.msg import ContactsState, ModelStates
from gazebo_msgs.srv import SetEntityState


class GazeboEnv(gym.Env, Node):
    def __init__(self, domain_rand=True):
        gym.Env.__init__(self)
        Node.__init__(self, 'gazebo_env')
        self.declare_parameter('odom_topic', '/diff_drive_controller/odom')
        self.odom_topic = self.get_parameter('odom_topic').value

        # ===== 可调参数：必须和你的实际配置一致 =====
        self.robot_name = 'four_wheel_bot'          # URDF 里 <robot name="...">
        self.num_lidar_bins = 36
        self.step_duration = 0.1
        self.lidar_max = 10.0
        self.near_obstacle_dist = 0.3

        # ===== 域随机化（Domain Randomization）=====
        # 默认开启：每个 episode 重新采样一套参数，让策略见到多种物理/传感器条件。
        # 传 domain_rand=False 可关闭，此时代码路径与旧版一致，用于复现冻结基线。
        self.domain_rand = bool(domain_rand)
        self.dr_lidar_sigma = (0.0, 0.03)    # 每 episode 雷达测距噪声 sigma（米）
        self.dr_lidar_bias = (-0.04, 0.04)   # 每 episode 固定测距偏差（米）
        self.dr_gain = (0.8, 1.2)            # 每 episode 电机增益（线/角独立采样）
        self.dr_delay = (0, 2)               # 每 episode 控制延迟帧数（0.1s/帧）
        self.dr_act_noise = (0.0, 0.02)      # 每 episode 执行噪声 sigma
        self.dr_push = (0.0, 0.15)           # reset 初始速度扰动（米/秒）
        # 未开启随机化时的中性值，保证关闭路径行为不变
        self._lidar_sigma = 0.0
        self._lidar_bias = 0.0
        self._gain_v = 1.0
        self._gain_w = 1.0
        self._act_noise = 0.0
        self._delay_frames = 0
        self._push = 0.0
        self._cmd_history = []

        # ===== 动作空间 [v, w] =====
        self.action_space = spaces.Box(
            low=np.array([-0.5, -1.5], dtype=np.float32),
            high=np.array([0.5, 1.5], dtype=np.float32),
            dtype=np.float32,
        )

        # ===== 观测空间：36 维雷达 + [x, y, yaw, vx, wz] =====
        obs_dim = self.num_lidar_bins + 5
        self.observation_space = spaces.Box(
            low=np.full(obs_dim, -2.0, dtype=np.float32),
            high=np.full(obs_dim, 2.0, dtype=np.float32),
            dtype=np.float32,
        )

        # ===== 共享数据 =====
        self._lock = threading.Lock()
        self._latest_scan = None
        self._latest_odom = None
        self._bumper_hit = False
        # 真实位姿来自 /gazebo/model_states，不受 diff_drive_controller
        # 轮子积分里程计的跨 episode 累加影响。
        self._model_pose = None          # (x, y, yaw)
        self._model_pose_stamp = 0.0
        self._pose_fallback_warned = False
        # 扩大地图后的安全出生点（分布在场地四周，避开内部障碍物）
        self._spawn_points = [
            (-5.2, -5.2), (5.2, 5.2), (-5.2, 5.2), (5.2, -5.2),
            (0.0, 5.2), (0.0, -5.2), (5.2, 0.0), (-5.2, 0.0),
            (-3.5, -4.8), (3.5, 4.8), (-3.5, 4.8), (3.5, -4.8),
        ]
        self.max_episode_steps = 400   # 地图扩大后延长回合，保证探索完整地形
        self.current_step = 0          # reset() 里也会归零；此处初始化避免 reset 前调用 step 报错

        cb = ReentrantCallbackGroup()
        self.create_subscription(LaserScan, '/scan', self._scan_cb, 10, callback_group=cb)
        self.create_subscription(Odometry, self.odom_topic, self._odom_cb, 10, callback_group=cb)
        self.create_subscription(ContactsState, '/bumper', self._bumper_cb, 10, callback_group=cb)
        self.create_subscription(ModelStates, '/gazebo/model_states', self._model_states_cb, 10, callback_group=cb)

        self.cmd_pub = self.create_publisher(Twist, '/diff_drive_controller/cmd_vel_unstamped', 10)

        self.set_state_client = self.create_client(SetEntityState, '/gazebo/set_entity_state')
        svc_deadline = time.time() + 30.0
        while not self.set_state_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('Waiting for /gazebo/set_entity_state ...')
            if time.time() > svc_deadline:
                raise RuntimeError(
                    '/gazebo/set_entity_state unavailable after 30s. '
                    'Start Gazebo first: ros2 launch my_four_wheel_bot gazebo.launch.py')

        # ===== 后台 spin =====
        self._executor = MultiThreadedExecutor()
        self._executor.add_node(self)
        threading.Thread(target=self._executor.spin, daemon=True).start()

        # 等第一帧传感器数据到位
        self.get_logger().info(
            f'Waiting for /scan, {self.odom_topic} and /gazebo/model_states ...')
        deadline = time.time() + 20.0
        next_hint = 0.0
        while (self._latest_scan is None or self._latest_odom is None
               or self._model_pose is None):
            if time.time() > deadline:
                raise RuntimeError(
                    f'Timeout waiting for sensors: /scan={self._latest_scan is not None}, '
                    f'{self.odom_topic}={self._latest_odom is not None}, '
                    f'/gazebo/model_states={self._model_pose is not None}. '
                    'Check Gazebo + diff_drive_controller are running, and that the '
                    'gazebo_ros_state plugin update_rate is >10Hz.')
            if time.time() > next_hint:
                self.get_logger().info(
                    f'  waiting... scan={self._latest_scan is not None}, '
                    f'odom={self._latest_odom is not None}, '
                    f'pose={self._model_pose is not None}')
                next_hint = time.time() + 3.0
            time.sleep(0.1)
        self.get_logger().info('GazeboEnv ready.')

    # ---------- 回调 ----------
    def _scan_cb(self, msg):
        with self._lock:
            self._latest_scan = msg

    def _odom_cb(self, msg):
        with self._lock:
            self._latest_odom = msg

    def _bumper_cb(self, msg):
        if len(msg.states) > 0:
            with self._lock:
                self._bumper_hit = True

    def _model_states_cb(self, msg):
        try:
            i = msg.name.index(self.robot_name)
        except ValueError:
            return
        pos = msg.pose[i].position
        q = msg.pose[i].orientation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        with self._lock:
            self._model_pose = (pos.x, pos.y, yaw)
            self._model_pose_stamp = time.time()

    # ---------- 域随机化内部方法 ----------
    def _sample_domain(self):
        """每个 episode 开始时采样一套新参数。

        使用 Gymnasium 的 self.np_random（由 reset(seed=...) 播种），
        因此给定 seed 后整条随机化序列可复现，且不污染 numpy 全局 RNG。
        """
        r = self.np_random
        self._lidar_sigma = float(r.uniform(*self.dr_lidar_sigma))
        self._lidar_bias = float(r.uniform(*self.dr_lidar_bias))
        self._gain_v = float(r.uniform(*self.dr_gain))
        self._gain_w = float(r.uniform(*self.dr_gain))
        self._act_noise = float(r.uniform(*self.dr_act_noise))
        self._delay_frames = int(r.integers(self.dr_delay[0], self.dr_delay[1] + 1))
        self._push = float(r.uniform(*self.dr_push))

    def _domain_info(self):
        """把本 episode 的随机化参数放进 info，便于日志核对与可视化。"""
        return {
            'lidar_sigma': round(self._lidar_sigma, 4),
            'lidar_bias': round(self._lidar_bias, 4),
            'gain_v': round(self._gain_v, 4),
            'gain_w': round(self._gain_w, 4),
            'act_noise': round(self._act_noise, 4),
            'delay_frames': self._delay_frames,
            'push': round(self._push, 4),
        }

    def _apply_action_randomization(self, v, w):
        """把策略原始动作变成实际送达底盘的动作。

        增益/噪声/延迟都作用在这里，奖励也用变换后的 v_eff/w_eff 计算，
        保证"策略得到的反馈"与"底盘实际收到的指令"因果一致。
        """
        v_eff = v * self._gain_v + float(self.np_random.normal(0.0, self._act_noise))
        w_eff = w * self._gain_w + float(self.np_random.normal(0.0, self._act_noise))
        self._cmd_history.append((v_eff, w_eff))
        if len(self._cmd_history) > self._delay_frames:
            v_eff, w_eff = self._cmd_history.pop(0)
        else:
            # 延迟未满：这一步发出停止指令（模拟通信排队）
            v_eff, w_eff = 0.0, 0.0
        return (float(np.clip(v_eff, -0.5, 0.5)),
                float(np.clip(w_eff, -1.5, 1.5)))

    # ---------- Gymnasium 接口 ----------
    def reset(self, seed=None, options=None):
        super().reset(seed=seed)
        yaw = random.uniform(-math.pi, math.pi)
        req = SetEntityState.Request()
        req.state.name = self.robot_name
        req.state.pose.orientation.z = math.sin(yaw / 2.0)
        req.state.pose.orientation.w = math.cos(yaw / 2.0)
        sx, sy = random.choice(self._spawn_points)
        req.state.pose.position.x = sx + random.uniform(-0.3, 0.3)
        req.state.pose.position.y = sy + random.uniform(-0.3, 0.3)
        req.state.pose.position.z = 0.1
        req.state.twist.linear.x = 0.0
        req.state.twist.angular.z = 0.0

        self.current_step = 0
        self._cmd_history.clear()
        if self.domain_rand:
            self._sample_domain()
            # 初始速度不为零：让每个 episode 的起步条件也不同
            req.state.twist.linear.x = float(
                self.np_random.uniform(-self._push, self._push))
            req.state.twist.angular.z = float(
                self.np_random.uniform(-self._push, self._push)) * 2.0

        future = self.set_state_client.call_async(req)
        deadline = time.time() + 2.0
        while not future.done() and time.time() < deadline:
            time.sleep(0.01)
        if not future.done():
            self.get_logger().error('SetEntityState timed out (2.0s)')
        else:
            try:
                resp = future.result()
                if not resp.success:
                    self.get_logger().warn('SetEntityState returned success=False; model was NOT moved')
            except Exception as e:
                self.get_logger().error(f'SetEntityState failed: {e}')

        self.cmd_pub.publish(Twist())

        # 等到收到 SetEntityState 生效之后发布的新位姿帧，
        # 否则 reset() 返回的 obs 会带着上一 episode 末尾的位置。
        t_applied = time.time()
        pose_deadline = t_applied + 1.0
        while time.time() < pose_deadline:
            with self._lock:
                stamp = self._model_pose_stamp
            if stamp >= t_applied:
                break
            time.sleep(0.01)

        with self._lock:
            self._bumper_hit = False

        info = {'domain': self._domain_info()} if self.domain_rand else {}
        return self._get_obs(), info

    def step(self, action):
        v = float(np.clip(action[0], -0.5, 0.5))
        w = float(np.clip(action[1], -1.5, 1.5))
        # 随机化只作用在"实际送达底盘"的指令上；关闭时 v_eff/w_eff 就是原值
        v_eff, w_eff = (self._apply_action_randomization(v, w)
                        if self.domain_rand else (v, w))

        cmd = Twist()
        cmd.linear.x = v_eff
        cmd.angular.z = w_eff
        self.cmd_pub.publish(cmd)

        time.sleep(self.step_duration)

        self.current_step += 1

        truncated = self.current_step >= self.max_episode_steps

        obs = self._get_obs()
        reward, done = self._compute_reward(v_eff, w_eff)

        info = {'domain': self._domain_info()} if self.domain_rand else {}
        return obs, reward, done, truncated, info

    def _get_obs(self):
        with self._lock:
            scan = self._latest_scan
            odom = self._latest_odom
            pose = self._model_pose

        ranges = np.array(scan.ranges, dtype=np.float32)
        ranges = np.nan_to_num(ranges, nan=self.lidar_max, posinf=self.lidar_max, neginf=0.1)
        if self.domain_rand:
            # sigma 每步随机（电子噪声），bias 每 episode 固定（标定偏差）
            ranges = (ranges
                      + self.np_random.normal(0.0, self._lidar_sigma, size=ranges.shape)
                      + self._lidar_bias).astype(np.float32)
        ranges = np.clip(ranges, 0.1, self.lidar_max)

        bins = np.array_split(ranges, self.num_lidar_bins)
        lidar = np.array([b.min() for b in bins], dtype=np.float32) / self.lidar_max

        # 位姿用 Gazebo 真实值：瞬移后立刻归零，不跨 episode 累加。
        if pose is not None:
            px, py, yaw = pose
        else:
            p = odom.pose.pose.position
            q = odom.pose.pose.orientation
            px, py = p.x, p.y
            yaw = math.atan2(
                2.0 * (q.w * q.z + q.x * q.y),
                1.0 - 2.0 * (q.y * q.y + q.z * q.z))
            if not self._pose_fallback_warned:
                self.get_logger().warn('model_states unavailable; falling back to odom pose')
                self._pose_fallback_warned = True

        vx = odom.twist.twist.linear.x
        wz = odom.twist.twist.angular.z

        state = np.array([
            px / 6.0,   # 地图半宽 6m，归一化到 [-1, 1]
            py / 6.0,
            yaw / math.pi,
            vx / 0.5,
            wz / 1.5,
        ], dtype=np.float32)

        return np.concatenate([lidar, state])

    def _compute_reward(self, v, w):
        """鼓励前进 + 少量转弯，抑制原地打转与贴墙。"""
        with self._lock:
            scan = self._latest_scan
            hit = self._bumper_hit

        reward = 0.0
        done = False

        # 碰撞：重罚并终止
        if hit:
            reward -= 50.0
            done = True

        # 前进奖励（只奖励正向前进度，不奖励倒车刷分）
        reward += max(v, 0.0) * 5.0

        # 鼓励"少量转弯"：必须有前进速度 + 温和转向才给分，
        # 防止原地打转刷分；转向过猛则轻微惩罚。
        abs_w = abs(w)
        if v > 0.05:
            if 0.1 <= abs_w <= 0.8:
                reward += 0.5
            elif abs_w > 1.2:
                reward -= 0.3

        # 每步时间惩罚（促使尽快完成任务）
        reward -= 1.0

        # 避障：距离惩罚（nan/inf 安全）
        if scan is not None:
            ranges = np.asarray(scan.ranges, dtype=np.float32)
            ranges = np.nan_to_num(ranges, nan=self.lidar_max,
                                   posinf=self.lidar_max, neginf=0.1)
            min_dist = float(np.min(np.clip(ranges, 0.1, self.lidar_max)))
            if min_dist < 0.2:
                reward -= 2.0
            elif min_dist < 0.4:
                reward -= 0.3

        return reward, done

    def close(self):
        self._executor.shutdown()
        self.destroy_node()


# ==================== 手动测试主程序 ====================
def main(args=None):
    rclpy.init(args=args)
    env = GazeboEnv()

    try:
            ep = 0
            obs, _ = env.reset()
            print(f'\n=== Episode {ep} ===')
            print(f'reset: obs.shape={obs.shape}, obs[:5]={obs[:5]}')

            total_reward = 0.0
            for t in range(200):
                action = np.array([0.5, 0.0], dtype=np.float32)
                obs, reward, done, truncated, info = env.step(action)
                total_reward += reward

                if t % 10 == 0:
                    print(f'  t={t:3d}  reward={reward:7.2f}  done={done}  x={obs[-5]:.3f}')

                if done:
                    print(f'\n terminated at t={t}, total_reward={total_reward:.2f}')
                    break
            else:
                print(f'\n timeout, total_reward={total_reward:.2f}')
    finally:
        env.close()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
