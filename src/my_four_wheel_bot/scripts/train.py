#!/usr/bin/env python3
import os
import sys
import argparse

import rclpy
from stable_baselines3 import PPO
from stable_baselines3.common.env_checker import check_env
from stable_baselines3.common.callbacks import CheckpointCallback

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
    p.add_argument("--ckpt-freq", type=int, default=20480,
                   help="checkpoint interval in timesteps (default: 20480 = 10*n_steps)")
    p.add_argument("--no-domain-rand", dest="domain_rand", action="store_false",
                   help="disable domain randomization (for frozen baseline reproduction)")
    p.set_defaults(domain_rand=True)
    # 其余参数留给 rclpy（例如 --ros-args ...）
    known, ros_argv = p.parse_known_args(argv)
    return known, ros_argv


def main():
    args, ros_argv = parse_args(sys.argv[1:])

    # 固定 random / numpy / torch 的随机源。gazebo_env.reset() 用的是全局
    # random，所以这一步同时决定了出生点序列是否可复现。
    set_global_seed(args.seed)

    rclpy.init(args=ros_argv)

    env = GazeboEnv(domain_rand=args.domain_rand)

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
    # 域随机化的模型写到 dr_s<seed>，与冻结基线 s<seed> 物理隔离，避免覆盖。
    run_name = f"dr_s{args.seed}" if args.domain_rand else f"s{args.seed}"
    out_dir = args.out or os.path.join(_PKG_ROOT, "runs", run_name)
    os.makedirs(out_dir, exist_ok=True)
    ckpt_dir = os.path.join(out_dir, "checkpoints")
    os.makedirs(ckpt_dir, exist_ok=True)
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

    print(f"====checkpoints: {ckpt_dir}, every {args.ckpt_freq} steps====")

    # 周期保存，训练中途就有权重可用于留出域评估；
    # 与主模型 ppo_four_wheel_bot.zip 分开存放，互不覆盖。
    checkpoint_cb = CheckpointCallback(
        save_freq=args.ckpt_freq,
        save_path=ckpt_dir,
        name_prefix="ppo_four_wheel_bot",
        verbose=1,
    )

    try:
        model.learn(
            total_timesteps=args.steps,
            reset_num_timesteps=not loaded_existing,
            progress_bar=True,
            callback=checkpoint_cb,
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
