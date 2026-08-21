#!/usr/bin/env bash
# Bottle v8 HG-DAgger launcher. It may continue only an imitation-family BC run.
set -euo pipefail

ROLE=${1:-}
if [[ "$ROLE" != "learner" && "$ROLE" != "actor" && "$ROLE" != "eval" ]]; then
    echo "Usage: bash train_dagger.sh {learner|actor|eval} [flags...]" >&2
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
LEARNER_IP=${LEARNER_IP:-127.0.0.1}
BC_TRAIN_STEPS=${BC_TRAIN_STEPS:-20000}
DAGGER_MAX_INTERVENTION_TRANSITIONS=${DAGGER_MAX_INTERVENTION_TRANSITIONS:-1000}
DAGGER_FINETUNE_STEPS=${DAGGER_FINETUNE_STEPS:-5000}
DAGGER_EVAL_N_TRAJS=${DAGGER_EVAL_N_TRAJS:-20}
BC_PRETRAIN_STEP=${DAGGER_PRETRAIN_STEP:-$BC_TRAIN_STEPS}
DAGGER_FINAL_STEP=$((BC_PRETRAIN_STEP + DAGGER_FINETUNE_STEPS))
DAGGER_EVAL_CHECKPOINT_STEP=${DAGGER_EVAL_CHECKPOINT_STEP:-$DAGGER_FINAL_STEP}

DEMO_SPLIT=$(realpath "$DEMO_SPLIT")
CROP_CONFIG=$(realpath "$CROP_CONFIG")
CLASSIFIER_CKPT=$(realpath "$CLASSIFIER_CKPT")
IMITATION_CHECKPOINT_PATH=$(realpath -m "$IMITATION_CHECKPOINT_PATH")

"$PREFLIGHT_PYTHON" "$PREFLIGHT" check-launch-args \
    --launcher dagger -- "$@"
for setting in BC_TRAIN_STEPS BC_PRETRAIN_STEP DAGGER_MAX_INTERVENTION_TRANSITIONS DAGGER_FINETUNE_STEPS DAGGER_EVAL_N_TRAJS DAGGER_EVAL_CHECKPOINT_STEP; do
    value=${!setting}
    if ! [[ "$value" =~ ^[1-9][0-9]*$ ]]; then
        echo "[train_dagger][ERROR] $setting must be a positive integer" >&2
        exit 2
    fi
done
if [[ ! -f "$CROP_CONFIG" ]]; then
    echo "[train_dagger][ERROR] crop config not found: $CROP_CONFIG" >&2
    exit 2
fi
if [[ ! -d "$CLASSIFIER_CKPT" ]] || \
   [[ -z "$(find "$CLASSIFIER_CKPT" -maxdepth 1 -type d -name 'checkpoint_*' -print -quit)" ]]; then
    echo "[train_dagger][ERROR] classifier checkpoint not found: $CLASSIFIER_CKPT" >&2
    exit 2
fi

TRAIN_PATH_OUTPUT=$("$PREFLIGHT_PYTHON" "$PREFLIGHT" validate \
    --split "$DEMO_SPLIT" \
    --checkpoint-path "$IMITATION_CHECKPOINT_PATH" \
    --artifact-family imitation \
    --artifact-mode require \
    --emit training-paths)
mapfile -t DEMO_PATHS <<< "$TRAIN_PATH_OUTPUT"
if (( ${#DEMO_PATHS[@]} != 24 )); then
    echo "[train_dagger][ERROR] canonical split must contain 24 training episodes" >&2
    exit 2
fi
if [[ ! -d "$IMITATION_CHECKPOINT_PATH/checkpoint_$BC_PRETRAIN_STEP" ]]; then
    echo "[train_dagger][ERROR] compatible BC checkpoint_$BC_PRETRAIN_STEP not found" >&2
    exit 2
fi
if [[ "$ROLE" == "eval" && ! -d "$IMITATION_CHECKPOINT_PATH/checkpoint_$DAGGER_EVAL_CHECKPOINT_STEP" ]]; then
    echo "[train_dagger][ERROR] checkpoint_$DAGGER_EVAL_CHECKPOINT_STEP not found" >&2
    exit 2
fi
if [[ "$ROLE" == "learner" && -d "$IMITATION_CHECKPOINT_PATH/checkpoint_$DAGGER_FINAL_STEP" ]]; then
    echo "[train_dagger][ERROR] bounded DAgger output checkpoint already exists" >&2
    exit 2
fi

echo "[train_dagger] preflight OK: v8 cube_to_ball_v1, left+right, artifact_family=imitation"
echo "[train_dagger] demo_split=$DEMO_SPLIT"
echo "[train_dagger] imitation_checkpoint=$IMITATION_CHECKPOINT_PATH"
if [[ "${PREFLIGHT_ONLY:-0}" == "1" ]]; then
    echo "[train_dagger] PREFLIGHT_ONLY=1; ROS/JAX env was not sourced and no learner/robot env started."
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
if [[ "$ROLE" == "learner" ]]; then
    CUDA_DEVICE=${ROKAE_DAGGER_LEARNER_CUDA_DEVICE:-0}
    export XLA_PYTHON_CLIENT_MEM_FRACTION=${XLA_PYTHON_CLIENT_MEM_FRACTION:-.5}
else
    CUDA_DEVICE=${ROKAE_DAGGER_ACTOR_CUDA_DEVICE:-1}
    export XLA_PYTHON_CLIENT_MEM_FRACTION=${XLA_PYTHON_CLIENT_MEM_FRACTION:-.2}
    if [[ "${ROKAE_ALLOW_MOTION:-0}" != "1" ]]; then
        echo "[train_dagger][SAFETY] Real HG-DAgger Actor not started; set ROKAE_ALLOW_MOTION=1 explicitly." >&2
        exit 2
    fi
fi
export CUDA_VISIBLE_DEVICES="$CUDA_DEVICE"

DEMO_ARGS=()
for path in "${DEMO_PATHS[@]}"; do
    DEMO_ARGS+=(--demo_path "$path")
done
COMMON_ARGS=(
    --exp_name=bottle_insertion
    --checkpoint_path="$IMITATION_CHECKPOINT_PATH"
    --demo_split="$DEMO_SPLIT"
    --demo_buffer_path="$IMITATION_CHECKPOINT_PATH/demo_buffer"
    --pretrain_steps="$BC_PRETRAIN_STEP"
    --max_intervention_transitions="$DAGGER_MAX_INTERVENTION_TRANSITIONS"
    --dagger_finetune_steps="$DAGGER_FINETUNE_STEPS"
    --policy_argmax=true
)

cd "$EXAMPLES_DIR"
if [[ "$ROLE" == "learner" ]]; then
    exec python train_hgdagger.py \
        "${COMMON_ARGS[@]}" "${DEMO_ARGS[@]}" --learner "$@"
fi
if [[ "$ROLE" == "eval" ]]; then
    exec python train_hgdagger.py \
        "${COMMON_ARGS[@]}" \
        --eval_checkpoint_step="$DAGGER_EVAL_CHECKPOINT_STEP" \
        --eval_n_trajs="$DAGGER_EVAL_N_TRAJS" \
        --actor "$@"
fi
exec python train_hgdagger.py \
    "${COMMON_ARGS[@]}" --ip="$LEARNER_IP" --actor "$@"
