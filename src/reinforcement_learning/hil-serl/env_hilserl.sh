# Source me before running HIL-SERL on Rokae:  source env_hilserl.sh
# Gives: hilserl conda (jax 0.4.35 GPU) + ignore ~/.local + ROS (rclpy/arm_common).
# ROS/ament and conda setup scripts are not safe when a caller uses `set -u`.
# Preserve the caller's nounset option while sourcing those external scripts.
_hilserl_restore_nounset=0
if [[ $- == *u* ]]; then
    _hilserl_restore_nounset=1
    set +u
fi

source /home/zj/rokae_single/scripts/ros_local_domain.sh
source ~/anaconda3/etc/profile.d/conda.sh
conda activate hilserl
export PYTHONNOUSERSITE=1                 # ignore ~/.local so the env's packages win
source /opt/ros/humble/setup.bash
[ -f ~/rokae_single/install/setup.bash ] && source ~/rokae_single/install/setup.bash

if [[ "$_hilserl_restore_nounset" == "1" ]]; then
    set -u
fi
unset _hilserl_restore_nounset

echo "[env_hilserl] hilserl + ROS ready. python=$(which python)"
