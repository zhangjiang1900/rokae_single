#!/bin/bash
# Canonical environment for all Rokae nodes — sourced by every Terminator pane.
#
# Order matters:
#   1. conda env `rokae`  — isolated Python deps (numpy<2, pyrealsense2, h5py, ...)
#   2. ROS2 Humble        — rclpy + base messages
#   3. src/common         — interface underlay (sampler_common etc. that bridge_node imports)
#   4. rokae_single       — this project (driver_pvt / end_pos / system / sampler_py ...)

export PYTHONUNBUFFERED=1   # flush node logs immediately so panes aren't "frozen"

source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate rokae

source /opt/ros/humble/setup.bash
# sampler_common lives only in the src/common workspace; source it as an underlay
# BEFORE the main install so main packages overlay it. Without this, bridge_node fails
# with: ModuleNotFoundError: No module named 'sampler_common'.
[ -f ~/rokae_single/src/common/install/setup.bash ] && source ~/rokae_single/src/common/install/setup.bash
source ~/rokae_single/install/setup.bash
