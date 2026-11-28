#!/usr/bin/env python3
import os
import sys
import rclpy
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env
from gazebo_env import GazeboEnv

def main():
    rclpy.init(args=sys.argv[1:])

    env = GazeboEnv()

    print("====check the Gym API ====")
    try:
        check_env(env, warn=True)
    except Exception as e:
        print(f"[check_env] FAILED: {type(e).__name__}: {e}")
        print("[check_env] Make sure Gazebo + diff_drive_controller are running.")
        env.close()
        rclpy.shutdown()
        raise
    print("====check pass, start training====")


    model_path = "ppo_four_wheel_bot.zip"
    loaded_existing = os.path.exists(model_path)
    if loaded_existing:
        print("====find model, continue learning====")
        model = PPO.load(model_path, env=env, ent_coef=0.01, tensorboard_log="./ppo_tensorboard/")
    else:
        print("couldn't find model,start new learning")
        model = PPO(
            "MlpPolicy",
            env,
            verbose=1,
            learning_rate=0.0003,
            n_steps=2048,
            ent_coef=0.01,   # 与续训分支一致，维持探索
            tensorboard_log="./ppo_tensorboard/"
        )
        
    target_total_steps = 300000

    try:
        model.learn(
            total_timesteps=target_total_steps,
            reset_num_timesteps=not loaded_existing,
            progress_bar=True
        )
    except KeyboardInterrupt:
        print("====learning interrupt====")
    finally:
        model.save("ppo_four_wheel_bot")
        print(f"====model saved at ppo_four_wheel_bot,{model.num_timesteps}====")

        env.close()
        rclpy.shutdown()

if  __name__ == '__main__':
    main()

