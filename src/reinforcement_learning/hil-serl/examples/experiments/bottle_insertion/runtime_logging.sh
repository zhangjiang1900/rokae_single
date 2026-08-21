#!/usr/bin/env bash

# Read the literal POLICY_CAMERA_KEYS tuple without importing ROS/JAX. This
# keeps the default checkpoint directory tied to the configured network input
# contract while preserving config.py as the single user-facing option.
bottle_policy_camera_tag() {
    local config_path=$1
    python - "$config_path" <<'PY'
import ast
import sys
from pathlib import Path

config_path = Path(sys.argv[1])
tree = ast.parse(config_path.read_text(encoding="utf-8"), filename=str(config_path))
value_node = None
for node in tree.body:
    if isinstance(node, ast.Assign) and any(
        isinstance(target, ast.Name)
        and target.id == "POLICY_CAMERA_KEYS"
        for target in node.targets
    ):
        value_node = node.value
        break
if value_node is None:
    raise SystemExit(f"POLICY_CAMERA_KEYS not found in {config_path}")
camera_keys = ast.literal_eval(value_node)
available = ("head", "left", "right")
if (
    not isinstance(camera_keys, (tuple, list))
    or not camera_keys
    or len(set(camera_keys)) != len(camera_keys)
    or any(key not in available for key in camera_keys)
):
    raise SystemExit(
        f"invalid literal POLICY_CAMERA_KEYS={camera_keys!r} in {config_path}"
    )
print("_".join(camera_keys))
PY
}

# Tee one real bottle Actor/Learner run to a timestamped file while leaving
# stdin attached to the operator's terminal for checkpoint y/n prompts.
start_bottle_runtime_log() {
    local role=$1
    local log_dir=${ROKAE_RL_LOG_DIR:-/home/zj/rokae_single/logs}
    local timestamp
    local log_file
    local latest_link

    case "$role" in
        actor|learner) ;;
        *)
            echo "[runtime_logging][ERROR] role must be actor or learner, got: $role" >&2
            return 2
            ;;
    esac

    timestamp=$(date +%Y-%m-%d_%H-%M-%S)
    mkdir -p "$log_dir"
    if [[ "$role" == "actor" ]]; then
        log_file=${ROKAE_ACTOR_LOG_FILE:-$log_dir/hilserl_bottle_actor_${timestamp}_pid$$.log}
    else
        log_file=${ROKAE_LEARNER_LOG_FILE:-$log_dir/hilserl_bottle_learner_${timestamp}_pid$$.log}
    fi
    mkdir -p "$(dirname -- "$log_file")"
    log_file=$(realpath -m "$log_file")
    latest_link="$log_dir/hilserl_bottle_${role}_latest.log"
    ln -sfn "$log_file" "$latest_link"

    export PYTHONUNBUFFERED=1
    export ROKAE_CURRENT_RUNTIME_LOG="$log_file"
    exec > >(tee -a "$log_file") 2>&1

    echo "[run_${role}] runtime_log=$log_file"
    echo "[run_${role}] latest_log=$latest_link"
}
