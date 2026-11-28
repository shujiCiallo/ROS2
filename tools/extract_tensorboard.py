#!/usr/bin/env python3
"""Extract scalar curves from PPO tensorboard events (no browser needed)."""
import os
import json
from tensorboard.backend.event_processing.event_accumulator import EventAccumulator

LOGDIR = os.path.expanduser("~/ros2_ws/ppo_tensorboard/PPO_8")


def extract(path):
    ea = EventAccumulator(path, size_guidance={"scalars": 0})
    ea.Reload()
    tags = ea.Tags().get("scalars", [])
    out = {}
    for tag in tags:
        events = ea.Scalars(tag)
        out[tag] = [
            {"step": e.step, "wall_time": e.wall_time, "value": e.value}
            for e in events
        ]
    return out, tags


def summarize(name, data):
    vals = [d["value"] for d in data]
    steps = [d["step"] for d in data]
    if not vals:
        return {"name": name, "count": 0}
    finite = [v for v in vals if v == v and abs(v) != float("inf")]
    return {
        "name": name,
        "count": len(vals),
        "step_range": [min(steps), max(steps)],
        "first": round(vals[0], 4),
        "last": round(vals[-1], 4),
        "min": round(min(finite), 4) if finite else None,
        "max": round(max(finite), 4) if finite else None,
    }


all_data, tags = extract(LOGDIR)
print("TAGS:", json.dumps(tags, ensure_ascii=False))

# Key curves: sample first/middle/last for the baseline doc
key_tags = ["rollout/ep_rew_mean", "rollout/ep_len_mean", "train/learning_rate",
            "train/entropy_loss", "train/policy_gradient_loss", "train/value_loss",
            "time/fps"]
summaries = []
for t in key_tags:
    if t in all_data:
        summaries.append(summarize(t, all_data[t]))
print("SUMMARIES:", json.dumps(summaries, ensure_ascii=False, indent=2))

# Sample ep_rew_mean across training (10 evenly spaced points)
if "rollout/ep_rew_mean" in all_data:
    d = all_data["rollout/ep_rew_mean"]
    n = len(d)
    idxs = sorted(set(int(i * (n - 1) / 9) for i in range(10)))
    print("REWARD_CURVE:", json.dumps(
        [{"step": d[i]["step"], "reward": round(d[i]["value"], 2)} for i in idxs],
        ensure_ascii=False))
if "rollout/ep_len_mean" in all_data:
    d = all_data["rollout/ep_len_mean"]
    n = len(d)
    idxs = sorted(set(int(i * (n - 1) / 9) for i in range(10)))
    print("LENGTH_CURVE:", json.dumps(
        [{"step": d[i]["step"], "len": round(d[i]["value"], 1)} for i in idxs],
        ensure_ascii=False))

# Save full scalars to json for the repo record
os.makedirs(os.path.expanduser("~/ros2_baseline_export"), exist_ok=True)
with open(os.path.expanduser("~/ros2_baseline_export/tensorboard_scalars.json"), "w") as f:
    json.dump(all_data, f, ensure_ascii=False)
print("SAVED: ~/ros2_baseline_export/tensorboard_scalars.json")
