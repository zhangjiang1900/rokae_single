#!/usr/bin/env bash
# Train the ROKAE Cartesian image policy from the clean official OpenPI tree.

set -euo pipefail

OPENPI_DIR="/home/zj/rokae_single/third/openpi"
CONFIG_NAME="pi05_rokae_cartesian_image_lora_v1"
EXP_NAME="rokae_cartesian_image_v1_official_clean"
CHECKPOINT_BASE_DIR="/mnt/data/openpi_checkpoints"
CUDA_DEVICES="${ROKAE_CUDA_DEVICES:-1}"
MEM_FRACTION="${ROKAE_XLA_MEM_FRACTION:-0.9}"

export HF_HOME="${HF_HOME:-/mnt/data/hub}"
unset HTTP_PROXY HTTPS_PROXY ALL_PROXY http_proxy https_proxy all_proxy

cd "$OPENPI_DIR"

usage() {
  echo "用法: $0 setup|smoke|resume|status"
  echo
  echo "  setup   创建 clean OpenPI 独立 uv 环境"
  echo "  smoke   GPU1 单卡训练 101 steps，并在 step 50/100 保存 checkpoint"
  echo "  resume  从 clean experiment 最新 checkpoint 续训到 50,000 steps"
  echo "  status  查看训练进程、GPU 和 checkpoint"
}

run_train() {
  CUDA_VISIBLE_DEVICES="$CUDA_DEVICES" \
  XLA_PYTHON_CLIENT_MEM_FRACTION="$MEM_FRACTION" \
    uv run scripts/train.py "$CONFIG_NAME" \
      --exp-name="$EXP_NAME" \
      --checkpoint-base-dir="$CHECKPOINT_BASE_DIR" \
      "$@"
}

case "${1:-help}" in
  setup)
    GIT_LFS_SKIP_SMUDGE=1 uv sync --frozen
    ;;
  smoke)
    run_train \
      --overwrite \
      --batch-size=1 \
      --num-train-steps=101 \
      --log-interval=10 \
      --save-interval=50
    ;;
  resume)
    run_train \
      --resume \
      --batch-size=1 \
      --num-train-steps=50000 \
      --log-interval=30 \
      --save-interval=1000
    ;;
  status)
    pgrep -af "scripts/train.py $CONFIG_NAME" || true
    nvidia-smi
    find "$CHECKPOINT_BASE_DIR/$CONFIG_NAME/$EXP_NAME" \
      -mindepth 1 -maxdepth 1 -type d -printf "%f\n" 2>/dev/null | sort -n || true
    ;;
  help|-h|--help)
    usage
    ;;
  *)
    echo "错误: 未知子命令 '$1'" >&2
    usage >&2
    exit 2
    ;;
esac
