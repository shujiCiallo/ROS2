#!/bin/bash
# 自动留出域鲁棒性评估：等待检查点 → 评估新策略+旧基线 → 生成报告 → 推送 GitHub
# 由定时任务触发；设计为一键、幂等、全程日志。
set -u

WS=/home/shuji/ros2_ws
PKG=$WS/src/my_four_wheel_bot
RUNS=$PKG/runs
CHEAP_LOG=$WS/scripts/robustness_eval.log
EVAL_DOMAIN=43
EVAL_PORT=11346
EPISODES=20

log() { echo "[$(date '+%H:%M:%S')] $*" | tee -a "$CHEAP_LOG"; }

log "========== robustness eval started =========="

# ---------- 0. 环境 ----------
set +u  # ROS setup.bash 在 set -u 下会引用未定义变量
source /opt/ros/humble/setup.bash
source $WS/install/setup.bash
set -u

# ---------- 1. 等待新策略检查点 ----------
log "waiting for DR checkpoint ..."
CKPT=""
for i in $(seq 1 90); do  # 最多等 90 分钟
    CKPT=$(ls -t $RUNS/dr_s42/checkpoints/ppo_four_wheel_bot_*_steps.zip 2>/dev/null | head -1)
    if [ -n "$CKPT" ]; then
        STEPS=$(basename "$CKPT" | sed 's/.*_\([0-9]*\)_steps.zip/\1/')
        log "checkpoint ready: $(basename "$CKPT") (steps=$STEPS)"
        break
    fi
    if [ $((i % 10)) -eq 0 ]; then log "  still waiting ... ${i}0s"; fi
    sleep 60
done
if [ -z "$CKPT" ]; then
    log "ERROR: no checkpoint after 90 min. abort."
    exit 1
fi

BASE=$RUNS/s42/ppo_four_wheel_bot.zip
if [ ! -f "$BASE" ]; then
    log "ERROR: baseline not found: $BASE"
    exit 1
fi

# ---------- 2. 启动独立评估 Gazebo（domain 43）----------
# 若已有则复用（幂等：端口占用就跳过启动）
if ss -tln 2>/dev/null | grep -q ":$EVAL_PORT "; then
    log "Gazebo on :$EVAL_PORT already running, reuse."
else
    log "starting eval Gazebo on domain $EVAL_DOMAIN / port $EVAL_PORT ..."
    cd $WS
    DISPLAY=:0 nohup $WS/scripts/start_gazebo_rl.sh $EVAL_DOMAIN $EVAL_PORT \
        > $WS/scripts/gazebo_eval43.log 2>&1 &
    GAZ_PID=$!
    for i in $(seq 1 30); do
        if ss -tln 2>/dev/null | grep -q ":$EVAL_PORT "; then
            log "Gazebo ready (pid=$GAZ_PID) after ${i}0s"
            sleep 5  # 让控制器/传感器稳定
            break
        fi
        sleep 2
    done
    if ! ss -tln 2>/dev/null | grep -q ":$EVAL_PORT "; then
        log "ERROR: eval Gazebo failed to start"
        exit 1
    fi
fi

export ROS_DOMAIN_ID=$EVAL_DOMAIN
export GAZEBO_MASTER_URI=http://127.0.0.1:$EVAL_PORT

run_eval() {
    local model=$1 out=$2 tag=$3
    log "[$tag] evaluating $(basename "$model") ($EPISODES ep x 3 presets) ..."
    timeout 3600 python3 $WS/scripts/eval_holdout.py \
        --model "$model" --preset all --episodes $EPISODES \
        --out "$out" >> "$CHEAP_LOG" 2>&1
    local rc=$?
    if [ $rc -ne 0 ] || [ ! -f "$out" ]; then
        log "ERROR: [$tag] eval failed (rc=$rc)"
        return 1
    fi
    log "[$tag] done -> $out"
}

# ---------- 3. 评估新策略（域随机化）----------
DR_JSON=$RUNS/dr_s42/eval_holdout.json
if ! run_eval "$CKPT" "$DR_JSON" DR; then exit 1; fi

# ---------- 4. 评估旧基线（无随机化）----------
BASE_JSON=$RUNS/s42/eval_holdout.json
if ! run_eval "$BASE" "$BASE_JSON" BASELINE; then exit 1; fi

# ---------- 5. 生成分析报告 ----------
DOC=$PKG/docs/E2_robustness.md
log "generating analysis -> $DOC"
python3 $WS/scripts/analyze_robustness.py \
    --dr "$DR_JSON" --baseline "$BASE_JSON" --out "$DOC" --steps "$STEPS" \
    >> "$CHEAP_LOG" 2>&1
if [ ! -f "$DOC" ]; then
    log "ERROR: analysis doc not generated"
    exit 1
fi
log "analysis doc ready: $DOC"

# ---------- 6. 关闭评估 Gazebo ----------
log "stopping eval Gazebo (domain $EVAL_DOMAIN) ..."
for pid in $(pgrep -f "gazebo.launch.py gui:=false" | while read p; do
    d=$(tr '\000' '\n' < /proc/$p/environ 2>/dev/null | grep '^ROS_DOMAIN_ID=' | cut -d= -f2)
    [ "$d" = "$EVAL_DOMAIN" ] && echo $p
done); do
    kill $pid 2>/dev/null
done
# gzserver 按 /proc 环境里的 master 端口判断，避免 pkill -f 误杀自身
for p in $(pgrep -x gzserver); do
    u=$(tr '\000' '\n' < /proc/$p/environ 2>/dev/null | grep '^GAZEBO_MASTER_URI=' | cut -d= -f2)
    case "$u" in *":$EVAL_PORT"*) kill $p 2>/dev/null;; esac
done

# ---------- 7. 同步到 GitHub 并推送 ----------
STAGE=/home/shuji/ros2_github_pending
log "syncing doc to GitHub stage ..."
cp "$DOC" "$STAGE/docs/E2_robustness.md"
cd "$STAGE"
git add docs/E2_robustness.md
if git diff --cached --quiet; then
    log "no changes to commit (doc identical)"
else
    git -c user.name="shujiCiallo" -c user.email="shujiCiallo@users.noreply.github.com" \
        commit -m "Add E2 holdout-domain robustness comparison" >> "$CHEAP_LOG" 2>&1
    log "pushing to GitHub ..."
    git push origin main >> "$CHEAP_LOG" 2>&1
    if [ $? -ne 0 ]; then
        log "ERROR: git push failed (see log)"
        exit 1
    fi
    log "push OK: $(git rev-parse --short HEAD)"
fi

log "========== robustness eval COMPLETE =========="
