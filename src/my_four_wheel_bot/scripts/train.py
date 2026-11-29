#!/usr/bin/env python3
import os
import sys
import argparse

import rclpy
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env

# utils/seed.py 在 scripts/ 的上一级目录；显式加入 sys.path 才能 import
_PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(_PKG_ROOT, "utils"))
from seed import set_global_seed

from gazebo_env import GazeboEnv


def parse_args(argv):
    p = argparse.ArgumentParser(description="PPO training for four_wheel_bot")
    p.add_argument("--seed", type=int, default=42, help="random seed")
    p.add_argument("--out", default=None,
                   help="output dir (default: <pkg>/runs/s<seed>)")
    p.add_argument("--steps", type=int, default=300000,
                   help="total timesteps")
    # 其余参数留给 rclpy（例如 --ros-args ...）
    known, ros_argv = p.parse_known_args(argv)
    return known, ros_argv


def main():
    args, ros_argv = parse_args(sys.argv[1:])

    # 固定 random / numpy / torch 的随机源。gazebo_env.reset() 用的是全局
    # random，所以这一步同时决定了出生点序列是否可复现。
    set_global_seed(args.seed)

    rclpy.init(args=ros_argv)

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

    # 每个 seed 一个独立目录：模型 / TensorBoard / 日志互不覆盖。
    out_dir = args.out or os.path.join(_PKG_ROOT, "runs", f"s{args.seed}")
    os.makedirs(out_dir, exist_ok=True)
    model_path = os.path.join(out_dir, "ppo_four_wheel_bot.zip")
    tb_log = os.path.join(out_dir, "tb")
    loaded_existing = os.path.exists(model_path)

    if loaded_existing:
        print(f"====find model at {out_dir}, continue learning====")
        # 续训沿用检查点里保存的 RNG 状态，这里不再重设 seed
        model = PPO.load(model_path, env=env, ent_coef=0.01,
                         tensorboard_log=tb_log)
    else:
        print(f"couldn't find model, start new learning (seed={args.seed})")
        model = PPO(
            "MlpPolicy",
            env,
            verbose=1,
            learning_rate=0.0003,
            n_steps=2048,
            ent_coef=0.01,
            seed=args.seed,
            tensorboard_log=tb_log,
        )

    print(f"====output dir: {out_dir}====")

    try:
        model.learn(
            total_timesteps=args.steps,
            reset_num_timesteps=not loaded_existing,
            progress_bar=True,
        )
    except KeyboardInterrupt:
        print("====learning interrupt====")
    finally:
        model.save(os.path.join(out_dir, "ppo_four_wheel_bot"))
        print(f"====model saved at {out_dir}, {model.num_timesteps} steps====")
        env.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
