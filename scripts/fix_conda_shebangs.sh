#!/bin/bash
# Repoint sampler_py entry-point scripts at the conda `rokae` Python.
#
# ROS2 ament_python bakes the build-time interpreter into each console script's
# shebang. colcon refuses to introspect setup.py under conda, so after every
# `colcon build` of sampler_py the shebangs revert to /usr/bin/python3.
# Run this script once after each rebuild (launch_all.sh calls it automatically).

CONDA_PY="/home/zj/anaconda3/envs/rokae/bin/python"
SCRIPT_DIR="/home/zj/rokae_single/install/sampler_py/lib/sampler_py"

if [ ! -x "$CONDA_PY" ]; then
    echo "[错误] 未找到 conda 环境 rokae 的 python: $CONDA_PY"
    echo "       先创建环境：conda create -n rokae python=3.10"
    exit 1
fi

if [ ! -d "$SCRIPT_DIR" ]; then
    echo "[错误] 未找到 $SCRIPT_DIR —— 请先 colcon build sampler_py"
    exit 1
fi

patched=0
for f in "$SCRIPT_DIR"/*; do
    if head -1 "$f" | grep -q "^#!.*python"; then
        sed -i "1s|^#!.*python.*|#!$CONDA_PY|" "$f"
        patched=$((patched + 1))
    fi
done
echo "已将 $patched 个 sampler_py 入口脚本指向 conda rokae python"
