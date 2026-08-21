#!/usr/bin/env bash
# Bottle v8 SAC Actor. Real motion still requires ROKAE_ALLOW_MOTION=1.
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
LEARNER_IP=${LEARNER_IP:-127.0.0.1}
TRAIN_RECORD_DIR=${ROKAE_TRAIN_RECORD_DIR:-$SCRIPT_DIR/train_record_data_v8}

DEMO_SPLIT=$(realpath "$DEMO_SPLIT")
CROP_CONFIG=$(realpath "$CROP_CONFIG")
CLASSIFIER_CKPT=$(realpath "$CLASSIFIER_CKPT")
CHECKPOINT_PATH=$(realpath -m "$CHECKPOINT_PATH")
TRAIN_RECORD_DIR=$(realpath -m "$TRAIN_RECORD_DIR")

"$PREFLIGHT_PYTHON" "$PREFLIGHT" check-launch-args \
    --launcher actor -- "$@"
if [[ ! -f "$CROP_CONFIG" ]]; then
    echo "[run_actor][ERROR] crop config not found: $CROP_CONFIG" >&2
    exit 2
fi
if [[ ! -d "$CLASSIFIER_CKPT" ]] || \
   [[ -z "$(find "$CLASSIFIER_CKPT" -maxdepth 1 -type d -name 'checkpoint_*' -print -quit)" ]]; then
    echo "[run_actor][ERROR] classifier checkpoint not found: $CLASSIFIER_CKPT" >&2
    exit 2
fi
"$PREFLIGHT_PYTHON" "$PREFLIGHT" validate \
    --split "$DEMO_SPLIT" \
    --checkpoint-path "$CHECKPOINT_PATH" \
    --artifact-family sac \
    --artifact-mode require \
    --require-run-contract \
    --emit summary

echo "[run_actor] preflight OK: v8 cube_to_ball_v1, left+right, 30mm/2deg per 0.1s"
echo "[run_actor] demo_split=$DEMO_SPLIT"
echo "[run_actor] rl_checkpoint=$CHECKPOINT_PATH"
if [[ "${PREFLIGHT_ONLY:-0}" == "1" ]]; then
    echo "[run_actor] PREFLIGHT_ONLY=1; ROS/JAX env was not sourced and no robot environment was created."
    exit 0
fi

# shellcheck disable=SC1091
source "$SCRIPT_DIR/runtime_logging.sh"
# shellcheck disable=SC1091
source "$HILSERL_ROOT/env_hilserl.sh"

ACTOR_CUDA_DEVICE=${ROKAE_ACTOR_CUDA_DEVICE:-1}
export CUDA_VISIBLE_DEVICES="$ACTOR_CUDA_DEVICE"
export HILSERL_REQUIRE_GPU=1
export ROKAE_RL_CROP_CONFIG="$CROP_CONFIG"
export ROKAE_REWARD_CLASSIFIER_CKPT="$CLASSIFIER_CKPT"
export TF_ENABLE_ONEDNN_OPTS=0
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export XLA_PYTHON_CLIENT_MEM_FRACTION=${XLA_PYTHON_CLIENT_MEM_FRACTION:-.2}
export PYTHONPATH="$EXAMPLES_DIR:$HILSERL_ROOT/serl_launcher:$HILSERL_ROOT/serl_robot_infra:${PYTHONPATH:-}"

if [[ "${ROKAE_ALLOW_MOTION:-0}" != "1" ]]; then
    echo "[run_actor][SAFETY] Real Actor not started." >&2
    echo "Verify E-stop, Home/workspace, cameras, single-writer ownership, and rl_cart system node." >&2
    echo "Then set ROKAE_ALLOW_MOTION=1 explicitly." >&2
    exit 2
fi

select_actor_reward_crop() {
    local answer=${ROKAE_ACTOR_CROP_CHOICE:-}
    local output
    answer=${answer,,}
    while [[ "$answer" != "y" && "$answer" != "n" ]]; do
        if [[ ! -t 0 ]]; then
            echo "[run_actor][CROP][ERROR] set ROKAE_ACTOR_CROP_CHOICE=y or n" >&2
            return 2
        fi
        read -r -p "[run_actor][CROP] select a new reward ROI? y/n: " answer
        answer=${answer,,}
    done
    if [[ "$answer" == "y" ]]; then
        output="$TRAIN_RECORD_DIR/crop_configs/$(date +%Y-%m-%d_%H-%M-%S)_pid$$_rl_crop.json"
        python "$SCRIPT_DIR/select_actor_crop.py" --base "$CROP_CONFIG" --output "$output"
        CROP_CONFIG=$(realpath "$output")
        export ROKAE_RL_CROP_CONFIG="$CROP_CONFIG"
    fi
}

start_bottle_runtime_log actor
select_actor_reward_crop
echo "[run_actor] crop_config=$CROP_CONFIG"
echo "[run_actor] learner_ip=$LEARNER_IP physical_gpu=$ACTOR_CUDA_DEVICE"

cd "$EXAMPLES_DIR"
exec python train_rlpd.py \
    --exp_name=bottle_insertion \
    --checkpoint_path="$CHECKPOINT_PATH" \
    --demo_split="$DEMO_SPLIT" \
    --train_record_dir="$TRAIN_RECORD_DIR" \
    --ip="$LEARNER_IP" \
    --actor \
    "$@"
