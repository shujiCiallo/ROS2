#!/usr/bin/env python3
"""留出域评估：在策略没见过的参数组合上测鲁棒性。

用法（先在独立 domain 起 Gazebo）：
  ROS_DOMAIN_ID=43 GAZEBO_MASTER_URI=http://localhost:11346 \
    python3 eval_holdout.py --model <checkpoint.zip> --preset mild --episodes 20

关键设计：
  1. env 以 domain_rand=True 创建，但把 _sample_domain 替换成固定值注入，
     这样每局参数由本脚本精确控制，而不是随机采样——零改动 gazebo_env.py。
  2. 留出域参数故意设在训练范围之外（见 PRESETS），否则测不出泛化。
  3. 同时报告 train_domain（域内）作为对照，避免把策略本身差误判为泛化差。
"""
import os
import sys
import glob
import json
import argparse

import numpy as np
import rclpy

_PKG_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(_PKG_ROOT, "src", "my_four_wheel_bot", "scripts"))
sys.path.insert(0, os.path.join(_PKG_ROOT, "src", "my_four_wheel_bot", "utils"))

from stable_baselines3 import PPO
from gazebo_env import GazeboEnv

# 训练时见过的范围（gazebo_env.py）：
#   lidar_sigma (0, 0.03) | bias (-0.04, 0.04) | gain (0.8, 1.2)
#   delay (0, 2) | act_noise (0, 0.02) | push (0, 0.15)
PRESETS = {
    "train": dict(
        lidar_sigma=0.015, lidar_bias=0.0,
        gain_v=1.0, gain_w=1.0,
        act_noise=0.01, delay_frames=0, push=0.05),
    "mild": dict(
        lidar_sigma=0.045, lidar_bias=0.055,
        gain_v=0.72, gain_w=1.28,
        act_noise=0.028, delay_frames=3, push=0.18),
    "hard": dict(
        lidar_sigma=0.07, lidar_bias=-0.08,
        gain_v=0.62, gain_w=1.42,
        act_noise=0.04, delay_frames=4, push=0.25),
}


def parse_args(argv):
    p = argparse.ArgumentParser(description="holdout-domain evaluation for PPO policy")
    p.add_argument("--model", required=True,
                   help="path to .zip checkpoint (or a directory: pick the latest checkpoint)")
    p.add_argument("--preset", default="mild", choices=list(PRESETS) + ["all"],
                   help="domain parameter preset (default: mild)")
    p.add_argument("--episodes", type=int, default=20, help="episodes per preset")
    p.add_argument("--holdout-json", default=None,
                   help="optional JSON file overriding preset parameters")
    p.add_argument("--out", default=None, help="optional JSON path to save results")
    # 其余参数留给 rclpy
    known, ros_argv = p.parse_known_args(argv)
    return known, ros_argv


def resolve_model(path):
    if os.path.isdir(path):
        zips = sorted(glob.glob(os.path.join(path, "ppo_four_wheel_bot_*_steps.zip")),
                      key=lambda f: int(f.rsplit("_", 2)[-2].split("_")[-1]))
        if not zips:
            # 目录里没有 checkpoint 就找主模型
            zips = sorted(glob.glob(os.path.join(path, "ppo_four_wheel_bot.zip")))
        if not zips:
            raise FileNotFoundError("no model zip found in " + path)
        return zips[-1]
    if not os.path.isfile(path):
        raise FileNotFoundError(path)
    return path


def inject_domain(env, params):
    """把 reset() 里的随机采样替换为固定参数注入（零改动 env 源码）。"""
    def _fixed():
        env._lidar_sigma = float(params["lidar_sigma"])
        env._lidar_bias = float(params["lidar_bias"])
        env._gain_v = float(params["gain_v"])
        env._gain_w = float(params["gain_w"])
        env._act_noise = float(params["act_noise"])
        env._delay_frames = int(params["delay_frames"])
        env._push = float(params["push"])
    env._sample_domain = _fixed


def evaluate(model, env, params, n_episodes):
    inject_domain(env, params)
    ep_rewards, ep_lengths, collisions, successes = [], [], [], []

    for ep in range(n_episodes):
        obs, _ = env.reset()
        total_reward = 0.0
        steps = 0
        done = False
        while not done and steps < env.max_episode_steps:
            action, _ = model.predict(obs, deterministic=True)
            obs, reward, done, truncated, info = env.step(action)
            total_reward += float(reward)
            steps += 1
            if truncated:
                break
        # bumper 命中是碰撞的可靠判据（reset 时清零，episode 内累积）
        hit = bool(env._bumper_hit)
        collisions.append(hit)
        successes.append((not hit) and steps >= env.max_episode_steps)
        ep_rewards.append(total_reward)
        ep_lengths.append(steps)
        print(f"  ep {ep + 1:2d}/{n_episodes}: reward={total_reward:8.2f} "
              f"steps={steps:3d} collision={'YES' if hit else 'no'}", flush=True)

    n = float(n_episodes)
    return {
        "params": params,
        "episodes": n_episodes,
        "ep_rew_mean": round(float(np.mean(ep_rewards)), 3),
        "ep_rew_std": round(float(np.std(ep_rewards)), 3),
        "ep_len_mean": round(float(np.mean(ep_lengths)), 2),
        "collision_rate": round(sum(collisions) / n, 3),
        "success_rate": round(sum(successes) / n, 3),
    }


def main():
    args, ros_argv = parse_args(sys.argv[1:])
    print("=== holdout evaluation ===")
    print("ROS_DOMAIN_ID =", os.environ.get("ROS_DOMAIN_ID", "<unset>"))
    print("GAZEBO_MASTER_URI =", os.environ.get("GAZEBO_MASTER_URI", "<unset>"))
    print("NOTE: run this in an ISOLATED domain (e.g. 43) with a separate Gazebo instance.")

    model_file = resolve_model(args.model)
    print("model:", model_file)

    if args.holdout_json:
        with open(args.holdout_json, encoding="utf-8") as f:
            presets = json.load(f)
    elif args.preset == "all":
        presets = PRESETS
    else:
        presets = {args.preset: PRESETS[args.preset]}

    rclpy.init(args=ros_argv)
    # domain_rand 必须开启，否则 env 不做动作扰动；参数由 inject_domain 固定
    env = GazeboEnv(domain_rand=True)
    model = PPO.load(model_file, env=env)

    results = {}
    try:
        for name, params in presets.items():
            print(f"\n--- preset: {name} ---")
            print("   params:", params)
            results[name] = evaluate(model, env, params, args.episodes)
    finally:
        env.close()
        rclpy.shutdown()

    print("\n=== summary ===")
    print(f"{'preset':<10} {'ep_rew':>10} {'ep_len':>8} {'collision':>10} {'success':>9}")
    for name, r in results.items():
        print(f"{name:<10} {r['ep_rew_mean']:>10.2f} {r['ep_len_mean']:>8.1f} "
              f"{r['collision_rate']:>10.2%} {r['success_rate']:>9.2%}")

    if args.out:
        with open(args.out, "w", encoding="utf-8") as f:
            json.dump({"model": model_file, "results": results}, f,
                      ensure_ascii=False, indent=2)
        print("results written to", args.out)


if __name__ == "__main__":
    main()
