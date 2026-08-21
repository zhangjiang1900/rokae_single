#!/bin/bash
# Actor node (on the robot machine): runs the policy + your keyboard interventions.
# Needs the Rokae stack up (arm enabled, effector, cameras) and `source ../../../env_hilserl.sh`.
# By default this uses the latest ROI-cropped, short-horizon 30Hz Cartesian-delta shard set.
# Override with either:
#   DEMO="/path/a.pkl /path/b.pkl" bash run_actor.sh --ip=127.0.0.1
#   DEMO_DIR=/path/to/shards bash run_actor.sh --ip=127.0.0.1
#   CHECKPOINT_PATH=/path/to/rl/checkpoints bash run_actor.sh --ip=127.0.0.1
set -euo pipefail

DEMO_DIR=${DEMO_DIR:-../../../data/BC/rokae_grasp_cartesian_xyz_delta_30hz_roi}
CHECKPOINT_PATH=${CHECKPOINT_PATH:-$(pwd)/checkpoints_cartesian_xyz_delta_30hz_roi}
if [[ -n "${DEMO:-}" ]]; then
    read -r -a DEMO_PATHS <<< "$DEMO"
else
    latest=$(ls -t "$DEMO_DIR"/rokae_grasp_*_30hz_*_shard*.pkl 2>/dev/null | head -1 || true)
    if [[ -z "$latest" ]]; then
        echo "[run_actor][ERROR] no 30Hz demo shards found in $DEMO_DIR" >&2
        exit 1
    fi
    base=$(basename "$latest")
    stamp=${base#rokae_grasp_}
    stamp=${stamp#*_demos_30hz_}
    stamp=${stamp%_shard*.pkl}
    mapfile -t DEMO_PATHS < <(ls "$DEMO_DIR"/rokae_grasp_*_demos_30hz_"$stamp"_shard*.pkl | sort)
fi

DEMO_ARGS=()
for path in "${DEMO_PATHS[@]}"; do
    echo "[run_actor] demo_path=$path"
    DEMO_ARGS+=(--demo_path "$path")
done

export TF_ENABLE_ONEDNN_OPTS=0
export XLA_PYTHON_CLIENT_PREALLOCATE=false
export XLA_PYTHON_CLIENT_MEM_FRACTION=.2
python ../../train_rlpd.py "$@" \
    --exp_name=rokae_grasp \
    --checkpoint_path="$CHECKPOINT_PATH" \
    "${DEMO_ARGS[@]}" \
    --actor
