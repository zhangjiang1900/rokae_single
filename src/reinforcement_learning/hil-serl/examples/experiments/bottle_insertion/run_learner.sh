#!/usr/bin/env bash
# Bottle v8 SAC learner. PREFLIGHT_ONLY never sources ROS/JAX or builds an env.
set -euo pipefail

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
HILSERL_ROOT=$(cd -- "$SCRIPT_DIR/../../.." && pwd)
EXAMPLES_DIR="$HILSERL_ROOT/examples"
PREFLIGHT="$SCRIPT_DIR/bottle_preflight.py"
PREFLIGHT_PYTHON=${ROKAE_PREFLIGHT_PYTHON:-/home/zj/anaconda3/envs/hilserl/bin/python}

DEMO_SPLIT=${ROKAE_SAC_DEMO_SPLIT:-/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_eef_v8_cube_ball_10hz/demo_split.json}
CROP_CONFIG=${ROKAE_RL_CROP_CONFIG:-/home/zj/rokae_single/record_data/2026-08-17/rl_crop.json}
CLASSIFIER_CKPT=${ROKAE_REWARD_CLASSIFIER_CKPT:-/home/zj/rokae_single/src/reinforcement_learning/checkpoint/reward_classifier/reward_classifier_08_17_grasp}
CHECKPOINT_PATH=${CHECKPOINT_PATH:-$SCRIPT_DIR/bottle_cartesian_eef_v8_cube_ball_grasp_left_right_run_01}

DEMO_SPLIT=$(realpath "$DEMO_SPLIT")
CROP_CONFIG=$(realpath "$CROP_CONFIG")
CLASSIFIER_CKPT=$(realpath "$CLASSIFIER_CKPT")
CHECKPOINT_PATH=$(realpath -m "$CHECKPOINT_PATH")

"$PREFLIGHT_PYTHON" "$PREFLIGHT" check-launch-args \
    --launcher learner -- "$@"

if [[ ! -f "$CROP_CONFIG" ]]; then
    echo "[run_learner][ERROR] crop config not found: $CROP_CONFIG" >&2
    exit 2
fi
if [[ ! -d "$CLASSIFIER_CKPT" ]] || \
   [[ -z "$(find "$CLASSIFIER_CKPT" -maxdepth 1 -type d -name 'checkpoint_*' -print -quit)" ]]; then
    echo "[run_learner][ERROR] classifier checkpoint not found: $CLASSIFIER_CKPT" >&2
    exit 2
fi

TRAIN_PATH_OUTPUT=$("$PREFLIGHT_PYTHON" "$PREFLIGHT" validate \
    --split "$DEMO_SPLIT" \
    --checkpoint-path "$CHECKPOINT_PATH" \
    --artifact-family sac \
    --artifact-mode inspect \
    --emit training-paths)
GATE_PATH_OUTPUT=$("$PREFLIGHT_PYTHON" "$PREFLIGHT" validate \
    --split "$DEMO_SPLIT" \
    --skip-row-validation \
    --emit policy-gate-paths)
mapfile -t DEMO_PATHS <<< "$TRAIN_PATH_OUTPUT"
mapfile -t POLICY_GATE_PATHS <<< "$GATE_PATH_OUTPUT"
if (( ${#DEMO_PATHS[@]} != 24 || ${#POLICY_GATE_PATHS[@]} != 6 )); then
    echo "[run_learner][ERROR] canonical split must contain 24 train + 6 gate episodes" >&2
    exit 2
fi

echo "[run_learner] preflight OK: action=v8/eef_body/cube_to_ball_v1"
echo "[run_learner] bounds=30mm translation-vector norm, 2deg rotvec norm per 0.1s"
echo "[run_learner] policy_cameras=left+right train_episodes=24 gate_episodes=6"
echo "[run_learner] demo_split=$DEMO_SPLIT"
echo "[run_learner] rl_checkpoint=$CHECKPOINT_PATH"

if [[ "${PREFLIGHT_ONLY:-0}" == "1" ]]; then
    echo "[run_learner] PREFLIGHT_ONLY=1; ROS/JAX env was not sourced and learner was not started."
    exit 0
fi

# shellcheck disable=SC1091
source "$SCRIPT_DIR/runtime_logging.sh"
# shellcheck disable=SC1091
source "$HILSERL_ROOT/env_hilserl.sh"

LEARNER_CUDA_DEVICE=${ROKAE_LEARNER_CUDA_DEVICE:-0}
export CUDA_VISIBLE_DEVICES="$LEARNER_CUDA_DEVICE"
export HILSERL_REQUIRE_GPU=1
export ROKAE_RL_CROP_CONFIG="$CROP_CONFIG"
export ROKAE_REWARD_CLASSIFIER_CKPT="$CLASSIFIER_CKPT"
export TF_ENABLE_ONEDNN_OPTS=0
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export XLA_PYTHON_CLIENT_MEM_FRACTION=${XLA_PYTHON_CLIENT_MEM_FRACTION:-.5}
export PYTHONPATH="$EXAMPLES_DIR:$HILSERL_ROOT/serl_launcher:$HILSERL_ROOT/serl_robot_infra:${PYTHONPATH:-}"

DEMO_ARGS=()
for path in "${DEMO_PATHS[@]}"; do
    DEMO_ARGS+=(--demo_path "$path")
done
POLICY_GATE_ARGS=()
for path in "${POLICY_GATE_PATHS[@]}"; do
    POLICY_GATE_ARGS+=(--policy_gate_path "$path")
done

echo "[run_learner] crop_config=$CROP_CONFIG"
echo "[run_learner] classifier_ckpt=$CLASSIFIER_CKPT"
echo "[run_learner] demo_warmup_steps=${ROKAE_SAC_DEMO_WARMUP_STEPS:-20000}"
echo "[run_learner] physical_gpu=$LEARNER_CUDA_DEVICE (CUDA_VISIBLE_DEVICES=$CUDA_VISIBLE_DEVICES)"
start_bottle_runtime_log learner

cd "$EXAMPLES_DIR"
exec python train_rlpd.py \
    --exp_name=bottle_insertion \
    --checkpoint_path="$CHECKPOINT_PATH" \
    --demo_split="$DEMO_SPLIT" \
    "${DEMO_ARGS[@]}" \
    "${POLICY_GATE_ARGS[@]}" \
    --learner \
    "$@"
