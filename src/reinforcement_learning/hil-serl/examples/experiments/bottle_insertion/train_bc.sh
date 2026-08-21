#!/usr/bin/env bash
# Bottle v8 BC train/eval launcher with an imitation-only artifact family.
set -euo pipefail

MODE=${1:-}
if [[ "$MODE" != "train" && "$MODE" != "eval" ]]; then
    echo "Usage: bash train_bc.sh {train|eval} [train_bc.py flags...]" >&2
    exit 2
fi
shift

SCRIPT_DIR=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
HILSERL_ROOT=$(cd -- "$SCRIPT_DIR/../../.." && pwd)
EXAMPLES_DIR="$HILSERL_ROOT/examples"
PREFLIGHT="$SCRIPT_DIR/bottle_preflight.py"
PREFLIGHT_PYTHON=${ROKAE_PREFLIGHT_PYTHON:-/home/zj/anaconda3/envs/hilserl/bin/python}

DEMO_SPLIT=${ROKAE_SAC_DEMO_SPLIT:-/home/zj/rokae_single/record_data/2026-08-17/rl_derived/2026-08-17_eef_v8_cube_ball_10hz/demo_split.json}
CROP_CONFIG=${ROKAE_RL_CROP_CONFIG:-/home/zj/rokae_single/record_data/2026-08-17/rl_crop.json}
CLASSIFIER_CKPT=${ROKAE_REWARD_CLASSIFIER_CKPT:-/home/zj/rokae_single/src/reinforcement_learning/checkpoint/reward_classifier/reward_classifier_08_17_grasp}
IMITATION_CHECKPOINT_PATH=${IMITATION_CHECKPOINT_PATH:-$SCRIPT_DIR/bottle_bc_dagger_eef_v8_cube_ball_grasp_left_right_run_01}
BC_TRAIN_STEPS=${BC_TRAIN_STEPS:-20000}
BC_EVAL_N_TRAJS=${BC_EVAL_N_TRAJS:-20}
BC_EVAL_CHECKPOINT_STEP=${BC_EVAL_CHECKPOINT_STEP:-$BC_TRAIN_STEPS}

DEMO_SPLIT=$(realpath "$DEMO_SPLIT")
CROP_CONFIG=$(realpath "$CROP_CONFIG")
CLASSIFIER_CKPT=$(realpath "$CLASSIFIER_CKPT")
IMITATION_CHECKPOINT_PATH=$(realpath -m "$IMITATION_CHECKPOINT_PATH")

"$PREFLIGHT_PYTHON" "$PREFLIGHT" check-launch-args \
    --launcher bc -- "$@"
for setting in BC_TRAIN_STEPS BC_EVAL_N_TRAJS BC_EVAL_CHECKPOINT_STEP; do
    value=${!setting}
    if ! [[ "$value" =~ ^[1-9][0-9]*$ ]]; then
        echo "[train_bc][ERROR] $setting must be a positive integer" >&2
        exit 2
    fi
done
if [[ ! -f "$CROP_CONFIG" ]]; then
    echo "[train_bc][ERROR] crop config not found: $CROP_CONFIG" >&2
    exit 2
fi
if [[ ! -d "$CLASSIFIER_CKPT" ]] || \
   [[ -z "$(find "$CLASSIFIER_CKPT" -maxdepth 1 -type d -name 'checkpoint_*' -print -quit)" ]]; then
    echo "[train_bc][ERROR] classifier checkpoint not found: $CLASSIFIER_CKPT" >&2
    exit 2
fi

ARTIFACT_MODE=inspect
if [[ "$MODE" == "eval" ]]; then
    ARTIFACT_MODE=require
fi
TRAIN_PATH_OUTPUT=$("$PREFLIGHT_PYTHON" "$PREFLIGHT" validate \
    --split "$DEMO_SPLIT" \
    --checkpoint-path "$IMITATION_CHECKPOINT_PATH" \
    --artifact-family imitation \
    --artifact-mode "$ARTIFACT_MODE" \
    --emit training-paths)
mapfile -t DEMO_PATHS <<< "$TRAIN_PATH_OUTPUT"
if (( ${#DEMO_PATHS[@]} != 24 )); then
    echo "[train_bc][ERROR] canonical BC split must contain 24 training episodes" >&2
    exit 2
fi

echo "[train_bc] preflight OK: v8 cube_to_ball_v1, left+right, train_episodes=24, held_out=6"
echo "[train_bc] artifact_family=imitation (never load as SAC)"
echo "[train_bc] demo_split=$DEMO_SPLIT"
echo "[train_bc] imitation_checkpoint=$IMITATION_CHECKPOINT_PATH"
if [[ "${PREFLIGHT_ONLY:-0}" == "1" ]]; then
    echo "[train_bc] PREFLIGHT_ONLY=1; ROS/JAX env was not sourced and no training/robot env started."
    exit 0
fi

# shellcheck disable=SC1091
source "$SCRIPT_DIR/runtime_logging.sh"
# shellcheck disable=SC1091
source "$HILSERL_ROOT/env_hilserl.sh"

export ROKAE_RL_CROP_CONFIG="$CROP_CONFIG"
export ROKAE_REWARD_CLASSIFIER_CKPT="$CLASSIFIER_CKPT"
export TF_ENABLE_ONEDNN_OPTS=0
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export PYTHONPATH="$EXAMPLES_DIR:$HILSERL_ROOT/serl_launcher:$HILSERL_ROOT/serl_robot_infra:${PYTHONPATH:-}"
if [[ "$MODE" == "train" ]]; then
    CUDA_DEVICE=${ROKAE_BC_CUDA_DEVICE:-0}
    export XLA_PYTHON_CLIENT_MEM_FRACTION=${XLA_PYTHON_CLIENT_MEM_FRACTION:-.5}
else
    CUDA_DEVICE=${ROKAE_BC_CUDA_DEVICE:-1}
    export XLA_PYTHON_CLIENT_MEM_FRACTION=${XLA_PYTHON_CLIENT_MEM_FRACTION:-.2}
fi
export CUDA_VISIBLE_DEVICES="$CUDA_DEVICE"

if [[ "$MODE" == "train" ]]; then
    if find "$IMITATION_CHECKPOINT_PATH" -maxdepth 1 -type d \
        -name 'checkpoint_*' -print -quit 2>/dev/null | grep -q .; then
        echo "[train_bc][ERROR] checkpoint already exists; use a new path or HG-DAgger" >&2
        exit 2
    fi
else
    if [[ ! -d "$IMITATION_CHECKPOINT_PATH/checkpoint_$BC_EVAL_CHECKPOINT_STEP" ]]; then
        echo "[train_bc][ERROR] checkpoint_$BC_EVAL_CHECKPOINT_STEP not found" >&2
        exit 2
    fi
    if [[ "${ROKAE_ALLOW_MOTION:-0}" != "1" ]]; then
        echo "[train_bc][SAFETY] Real BC evaluation not started; set ROKAE_ALLOW_MOTION=1 explicitly." >&2
        exit 2
    fi
fi

DEMO_ARGS=()
for path in "${DEMO_PATHS[@]}"; do
    DEMO_ARGS+=(--demo_path "$path")
done

cd "$EXAMPLES_DIR"
if [[ "$MODE" == "train" ]]; then
    exec python train_bc.py \
        --exp_name=bottle_insertion \
        --bc_checkpoint_path="$IMITATION_CHECKPOINT_PATH" \
        --demo_split="$DEMO_SPLIT" \
        --train_steps="$BC_TRAIN_STEPS" \
        "${DEMO_ARGS[@]}" \
        "$@"
fi

exec python train_bc.py \
    --exp_name=bottle_insertion \
    --bc_checkpoint_path="$IMITATION_CHECKPOINT_PATH" \
    --demo_split="$DEMO_SPLIT" \
    --eval_n_trajs="$BC_EVAL_N_TRAJS" \
    --eval_checkpoint_step="$BC_EVAL_CHECKPOINT_STEP" \
    --eval_argmax=true \
    --eval_debug=true \
    --eval_debug_every=30 \
    "$@"
