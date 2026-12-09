#!/usr/bin/env bash
# R1207-01 follow-up: imitation + RL1 + RL2 again on the real layout (PLAN.md 3.5, 270 mm).
# Same steps and settings as the 300 mm run. Re-run this script after any interruption:
# finished steps are skipped, training resumes from its last checkpoint.
#   tmux new-session -d -s r270 'bash sim/out/pipeline_270.sh'
set -u
cd "$HOME/lecture/robotics/omx-dual-arm"
export OMX_SIM_LAYOUT=sim/layouts/real_270.yaml
O=sim/out/l270
L=$O/logs
mkdir -p "$L"
P=$L/pipeline.log
say() { echo "[$(date '+%F %T')] $*" | tee -a "$P"; }
summ() { python3 -c "import json,sys;s=json.load(open(sys.argv[1]));print(s['half_fold_pass'],'/',s['trials'],s['wilson95'],s['stages'])" "$1"; }

# GPU use every 30 s (memory MiB, utilisation %), for the study guide
( while true; do nvidia-smi --query-gpu=timestamp,memory.used,utilization.gpu --format=csv,noheader >> "$L/gpu.csv" 2>/dev/null; sleep 30; done ) &
GPU_PID=$!
trap 'kill $GPU_PID 2>/dev/null' EXIT

demo() {   # out, extra args...
    local out=$1; shift
    if [ -f "$out/meta_sim/demo_summary.json" ]; then say "demo $out: already done"; return 0; fi
    if [ -d "$out" ]; then
        local aside="${out}_interrupted_$(date +%Y%m%d%H%M)"
        say "demo $out: interrupted folder moved to $aside (a half-written LeRobot dataset is not appended to); starting over"
        mv "$out" "$aside"
    fi
    say "demo $out: start"
    ./omx sim demo --out "$out" --episodes 200 --seed 1000 --workers 8 "$@" >> "$L/$(basename $out).log" 2>&1 \
        && say "demo $out: $(cat $out/meta_sim/demo_summary.json | tr -d '\n ')" || { say "demo $out: FAILED"; return 1; }
}

train() {   # dataset, out
    local ds=$1 out=$2 last=$2/checkpoints/last/pretrained_model log=$L/train_$(basename $2).log
    if [ -f "$out/checkpoints/030000/pretrained_model/model.safetensors" ]; then say "train $out: already done"; return 0; fi
    if [ -f "$last/train_config.json" ]; then
        say "train $out: resume from $(readlink -f $out/checkpoints/last)"
        if ./omx sim train --dataset "$ds" --out "$out" --steps 30000 --batch 32 --workers 3 --save-freq 5000 \
                --resume=true --config_path="$last/train_config.json" >> "$log" 2>&1; then
            say "train $out: done"; return 0
        fi
        say "train $out: resume failed, moved to ${out}_broken_$(date +%Y%m%d%H%M), starting over"
        mv "$out" "${out}_broken_$(date +%Y%m%d%H%M)"
    elif [ -d "$out" ]; then
        mv "$out" "${out}_nockpt_$(date +%Y%m%d%H%M)"
    fi
    say "train $out: start (batch 32, 30k, save every 5k)"
    ./omx sim train --dataset "$ds" --out "$out" --steps 30000 --batch 32 --workers 3 --save-freq 5000 >> "$log" 2>&1 \
        && say "train $out: done" || { say "train $out: FAILED"; return 1; }
}

ev() {   # name, eval args...
    local name=$1; shift
    if [ -f "$O/$name/summary.json" ]; then say "eval $name: already done"; return 0; fi
    say "eval $name: start"
    ./omx sim eval --trials 30 --workers 8 --videos 3 --out "$O/$name" "$@" >> "$L/evals.log" 2>&1 \
        && say "eval $name: $(summ $O/$name/summary.json)" || { say "eval $name: FAILED"; return 1; }
}

rl1() {
    if [ -f "$O/rl1/best.json" ]; then say "rl1: already done"; return 0; fi
    say "rl1: start/resume"
    ./omx sim rl1 --out "$O/rl1" --iters 8 --pop 12 --seeds 6 --val-seeds 30 --workers 7 >> "$L/rl1.log" 2>&1 \
        && say "rl1: $(python3 -c "import json;b=json.load(open('$O/rl1/best.json'));print(b['picked'],b['params'],b['validation'])")" \
        || { say "rl1: FAILED"; return 1; }
}

rl2() {
    say "rl2: train/resume"
    ./omx sim rl2 train --policy "$O/act/checkpoints/030000/pretrained_model" --out "$O/rl2" --iters 20 --seeds 8 --k 6 \
        --workers 8 >> "$L/rl2.log" 2>&1 && say "rl2: done" || { say "rl2: FAILED"; return 1; }
}

say "pipeline start (pid $$, layout $OMX_SIM_LAYOUT)"
# 1. imitation: demos with the hand-tuned numbers
demo "$O/ds" || exit 1
# 2. ACT on them (GPU) and RL1 search (CPU) side by side
train "$O/ds" "$O/act" & T=$!
rl1; R=$?
wait $T; TR=$?
[ $TR -eq 0 ] || { say "stop: train act failed"; exit 1; }
ev eval_act --policy "$O/act/checkpoints/030000/pretrained_model" || exit 1
[ $R -eq 0 ] || { say "stop: rl1 failed"; exit 1; }
ev eval_expert_default --expert --videos 0 || exit 1
ev eval_expert_rl1 --expert --expert-params "$O/rl1/best.json" || exit 1
# 3. demos with the RL1 numbers, then ACT on them (GPU) and RL2 on the first ACT (CPU)
demo "$O/ds_rl1" --expert-params "$O/rl1/best.json" || exit 1
train "$O/ds_rl1" "$O/act_rl1" & T=$!
rl2; R=$?
wait $T; TR=$?
[ $R -eq 0 ] || { say "stop: rl2 failed"; exit 1; }
if [ ! -f "$O/rl2/vision.pt" ]; then
    say "rl2 vision: train"
    ./omx sim rl2 vision --data "$O/rl2/vision" --out "$O/rl2/vision.pt" >> "$L/rl2_vision.log" 2>&1 \
        && say "rl2 vision: $(tail -1 $L/rl2_vision.log)" || { say "stop: rl2 vision failed"; exit 1; }
fi
ev eval_act_rl2_truth --policy "$O/act/checkpoints/030000/pretrained_model" --residual "$O/rl2/policy.pt" || exit 1
ev eval_act_rl2_image --policy "$O/act/checkpoints/030000/pretrained_model" --residual "$O/rl2/policy.pt" \
    --residual-obs image --vision "$O/rl2/vision.pt" || exit 1
[ $TR -eq 0 ] || { say "stop: train act_rl1 failed"; exit 1; }
ev eval_act_rl1 --policy "$O/act_rl1/checkpoints/030000/pretrained_model" || exit 1
say "pipeline DONE"
touch "$O/pipeline.done"
