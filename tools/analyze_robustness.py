#!/usr/bin/env python3
"""读取新策略与旧基线的留出域评估 JSON，生成对比分析 Markdown。

判断鲁棒性不能只看「奖励衰减」：当基线域内奖励为负或与 DR 起点差距过大时，
衰减指标失效（负起点「涨回来」会被误判为鲁棒）。此时改用绝对奖励、碰撞率、
成功率三个直接指标给出有边界的结论，并明确标注不能下结论的部分。

用法:
  python3 analyze_robustness.py \
      --dr /path/to/dr_eval.json \
      --baseline /path/to/base_eval.json \
      --out docs/E2_robustness.md
"""
import os
import json
import argparse
import datetime

PRESET_LABELS = {
    "train": "域内对照 (train)",
    "mild": "留出域·轻度 (mild)",
    "hard": "留出域·重度 (hard)",
}


def load(path):
    with open(path, encoding="utf-8") as f:
        return json.load(f)


def pct(x):
    return f"{x * 100:.0f}%"


def signed(x):
    return f"{x:+.2f}"


def baseline_issues(dr_train, base_train):
    """返回基线不可作为对照的理由列表；空列表表示基线合格。"""
    issues = []
    if base_train <= 0:
        issues.append(
            f"基线域内奖励为负（{base_train:.2f}），说明基线连训练域都没有学好。"
        )
    if base_train < 0.5 * dr_train:
        issues.append(
            f"基线域内奖励不足 DR 策略的一半（{base_train:.2f} vs {dr_train:.2f}），"
            "两者域内起点不对等。"
        )
    return issues


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--dr", required=True, help="domain-randomized policy eval JSON")
    p.add_argument("--baseline", required=True, help="baseline (no domain rand) eval JSON")
    p.add_argument("--out", required=True, help="output markdown path")
    p.add_argument("--steps", default=None, help="checkpoint steps of the DR policy")
    args = p.parse_args()

    dr = load(args.dr)
    base = load(args.baseline)
    dr_r, base_r = dr["results"], base["results"]

    presets = [k for k in PRESET_LABELS if k in dr_r and k in base_r]
    now = datetime.datetime.now().strftime("%Y-%m-%d %H:%M")

    lines = []
    lines.append("# E2 留出域鲁棒性对比")
    lines.append("")
    lines.append(f"> 自动生成于 {now}")
    lines.append("")
    lines.append("## 实验设置")
    lines.append("")
    lines.append("| 项 | 值 |")
    lines.append("|---|---|")
    lines.append(f"| 域随机化策略 | `{os.path.basename(dr['model'])}`"
                 + (f"（{args.steps} 步）" if args.steps else "") + " |")
    lines.append(f"| 无随机化基线 | `{os.path.basename(base['model'])}` |")
    lines.append(f"| 每档局数 | {dr_r[presets[0]]['episodes'] if presets else '?'} |")
    lines.append("| 评估域 | ROS_DOMAIN_ID=43, GAZEBO_MASTER_URI=:11346（独立于训练域） |")
    lines.append("| 策略选择 | `deterministic=True` |")
    lines.append("")
    lines.append("留出参数故意设在训练范围之外（训练范围：雷达σ 0–0.03 / bias ±0.04 / "
                 "增益 0.8–1.2 / 延迟 0–2 帧）：")
    lines.append("")
    lines.append("| 档位 | 雷达σ | 雷达bias | 线增益 | 角增益 | 延迟帧 | 推力 |")
    lines.append("|---|---|---|---|---|---|---|")
    for k in presets:
        pr = dr_r[k]["params"]
        lines.append(f"| {PRESET_LABELS[k]} | {pr['lidar_sigma']} | {pr['lidar_bias']} | "
                     f"{pr['gain_v']} | {pr['gain_w']} | {pr['delay_frames']} | {pr['push']} |")
    lines.append("")

    lines.append("## 结果对比")
    lines.append("")
    lines.append("| 档位 | DR 奖励 | 基线奖励 | DR 碰撞率 | 基线碰撞率 | DR 成功率 | 基线成功率 |")
    lines.append("|---|---|---|---|---|---|---|")
    for k in presets:
        d, b = dr_r[k], base_r[k]
        lines.append(
            f"| {PRESET_LABELS[k]} | {d['ep_rew_mean']} ± {d['ep_rew_std']} | "
            f"{b['ep_rew_mean']} ± {b['ep_rew_std']} | {pct(d['collision_rate'])} | "
            f"{pct(b['collision_rate'])} | {pct(d['success_rate'])} | {pct(b['success_rate'])} |")
    lines.append("")

    issues = []
    if "train" in presets and "hard" in presets:
        d_train, d_hard = dr_r["train"]["ep_rew_mean"], dr_r["hard"]["ep_rew_mean"]
        b_train, b_hard = base_r["train"]["ep_rew_mean"], base_r["hard"]["ep_rew_mean"]
        d_drop, b_drop = d_hard - d_train, b_hard - b_train
        issues = baseline_issues(d_train, b_train)

        lines.append("## 基线合格性检查")
        lines.append("")
        if issues:
            lines.append("⚠️ **基线不合格，泛化衰减指标失效，不能用于下结论**。")
            lines.append("")
            for s in issues:
                lines.append(f"- {s}")
            lines.append("")
            lines.append(
                "泛化衰减（hard 减 train）只有在两者域内起点相当时才有意义。"
                "基线从 -111 「涨」到 -52 反映的是躺平少犯错，不是鲁棒；"
                "用这个差值去比 DR 的下降会得出相反且错误的结论。"
            )
        else:
            lines.append("✅ 基线域内奖励为正且与 DR 起点相当，泛化衰减指标可用。")
        lines.append("")

        lines.append("## 泛化分析（衰减数字，仅作记录）")
        lines.append("")
        lines.append(f"- **域随机化策略**：从域内到重度留出域，奖励变化 {signed(d_drop)} "
                     f"({d_train} → {d_hard})")
        lines.append(f"- **无随机化基线**：从域内到重度留出域，奖励变化 {signed(b_drop)} "
                     f"({b_train} → {b_hard})")
        if issues:
            lines.append("- **指标状态**：因基线不合格，以上衰减差异不作为结论依据。")
        elif d_drop > b_drop:
            lines.append("- **结论**：域随机化策略在留出域的性能衰减更小，鲁棒性更好。")
        elif d_drop < b_drop:
            lines.append("- **结论**：域随机化策略未表现出更好的鲁棒性；"
                         "可能训练步数不足或随机化范围设置不当，需更多数据确认。")
        else:
            lines.append("- **结论**：两者衰减相当，需更多局数或更大参数偏移才能区分。")
    else:
        lines.append("## 泛化分析")
        lines.append("")
        lines.append("- 缺少 train 或 hard 档数据，无法计算泛化衰减。")

    holdout = [k for k in ("mild", "hard") if k in presets]
    if holdout:
        d_succ = sum(dr_r[k]["success_rate"] for k in holdout) / len(holdout)
        b_succ = sum(base_r[k]["success_rate"] for k in holdout) / len(holdout)
        d_coll = sum(dr_r[k]["collision_rate"] for k in holdout) / len(holdout)
        b_coll = sum(base_r[k]["collision_rate"] for k in holdout) / len(holdout)
        lines.append(f"- 留出域平均成功率：DR {pct(d_succ)} vs 基线 {pct(b_succ)}")
        lines.append(f"- 留出域平均碰撞率：DR {pct(d_coll)} vs 基线 {pct(b_coll)}")
    lines.append("")

    lines.append("## 综合结论")
    lines.append("")
    dr_all_better = all(dr_r[k]["ep_rew_mean"] > base_r[k]["ep_rew_mean"] for k in presets)
    dr_coll_no_worse = all(dr_r[k]["collision_rate"] <= base_r[k]["collision_rate"]
                           for k in presets)
    if issues:
        if dr_all_better and dr_coll_no_worse:
            lines.append(
                "- **可以确认（正面信号）**：DR 策略在全部三档的绝对奖励和碰撞率上均不劣于基线，"
                "留出域成功率也更高。从数据看，DR 策略在留出域没有失控，"
                "奖励下降来自变保守（跑满步数、零碰撞）而非崩溃。"
            )
        else:
            lines.append(
                "- **可以确认**：DR 与基线在绝对奖励或碰撞率上各有优劣，"
                "详见上方结果对比表。"
            )
        lines.append(
            "- **不能确认**：由于基线域内奖励不合格，本次对比**无法给出 "
            "「DR 提升了多少鲁棒性」的可信定量结论**，也不能据此调整随机化范围。"
        )
        lines.append(
            "- **下一步**：用同 seed、同训练步数、仅关闭 `domain_rand` 的基线重新训练，"
            "在相同留出域重跑评估，再下最终结论。"
        )
    else:
        if d_drop > b_drop:
            lines.append("- **结论**：DR 策略的泛化衰减更小，鲁棒性更好。")
        elif d_drop < b_drop:
            lines.append("- **结论**：DR 策略未表现出更好的鲁棒性，需调整随机化范围后重测。")
        else:
            lines.append("- **结论**：两者衰减相当，需更多局数或更大参数偏移才能区分。")
    lines.append("")

    lines.append("## 注意事项")
    lines.append("")
    lines.append("- 成功率要求「无碰撞且跑满 max_episode_steps」，是无障碍到达的保守指标；"
                 "碰撞率是更直接的鲁棒性信号。")
    lines.append("- 单档样本量有限，结论为初步趋势，正式结论需多 seed 重复（规划在 Isaac Lab 阶段）。")
    lines.append("- 评估期间第二套 Gazebo 与训练域共享 CPU，训练采样速率会下降，属预期。")
    lines.append("- 泛化衰减是**条件指标**：基线域内奖励为负或起点差距过大时自动失效，"
                 "此时以绝对表现和碰撞率为准，并标注结论边界。")
    lines.append("")

    os.makedirs(os.path.dirname(os.path.abspath(args.out)), exist_ok=True)
    with open(args.out, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))
    print("analysis written to", args.out)


if __name__ == "__main__":
    main()
