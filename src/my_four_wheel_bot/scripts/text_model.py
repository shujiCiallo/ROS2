#!/usr/bin/env python3
import rclpy
import time
from stable_baselines3 import PPO
from gazebo_env import GazeboEnv

def main():
    rclpy.init()
    env = GazeboEnv()

    # 1. 加载刚才训练好的模型
    print("正在加载模型...")
    model = PPO.load("ppo_four_wheel_bot", env=env)
    
    print("模型加载成功！开始测试（不探索，纯按经验走）...")
    
    # 2. 跑 3 局测试
    for ep in range(3):
        obs, _ = env.reset()
        total_reward = 0
        done = False
        step = 0
        
        while not done and step < 300:
            # 注意这里：deterministic=True 表示不使用随机动作，完全相信模型的判断
            action, _states = model.predict(obs, deterministic=True)
            obs, reward, done, truncated, info = env.step(action)
            total_reward += reward
            step += 1
            
            # 稍微睡一下，方便你用肉眼看 Gazebo 里的反应
            time.sleep(0.05)
            
        print(f"回合 {ep+1} 结束: 存活步数={step}, 总得分={total_reward:.2f}")

    env.close()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
