conda activate rokae
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src
source /home/zj/rokae_single/src/common/install/setup.bash
source /home/zj/rokae_single/scripts/ros_setup.sh

#openpi
source /home/zj/openpi/.venv/bin/activate

CUDA_VISIBLE_DEVICES=0 XLA_PYTHON_CLIENT_PREALLOCATE=false \
uv run /home/zj/openpi/scripts/serve_policy.py --port 8000 policy:checkpoint \
  --policy.config=pi0_rokae_lora_v3 \
  --policy.dir=/home/zj/openpi/checkpoints/pi05_rokae_lora_v3/rokae_v3_pi05_lora/15000


CUDA_VISIBLE_DEVICES=0 XLA_PYTHON_CLIENT_PREALLOCATE=false \
uv run /home/zj/openpi/scripts/serve_policy.py --port 8000 policy:checkpoint \
  --policy.config=pi05_rokae_lora_v3 \
  --policy.dir=/home/zj/openpi/checkpoints/pi05_rokae_lora_v3/rokae_v3_pi05_lora/15000
  

ros2 run rokae_arm rokae_arm_driver_node_ar5




ros2 run driver effector_node


ros2 run sampler_py rs_camera_node


ros2 service call /arm/switch_servo_vla_joint arm_common/srv/SwitchServo "{servo_mode: true}"

#sim
source /home/zj/anaconda3/etc/profile.d/conda.sh
conda activate env_isaaclab
cd /home/zj/IsaacLab

env -u PYTHONPATH -u ROS_DISTRO \
  PYTHONNOUSERSITE=1 TERM=xterm PYTHONUNBUFFERED=1 \
  ./isaaclab.sh -p /home/zj/rokae_single/src/sim/rokae_isaaclab_bridge.py \
  -test_traj  --device cuda:1 --shm-wait-sec 300




cd /home/zj/rokae_single/src/vla/openpi-client
python execute_openpi_rokae_v3.py


cd /home/zj/rokae_single
python3 src/tools/analyze_vla_trace.py --latest --plot-joints 4,6,7

##########VLA reference RTC+SE3
cd /home/zj/rokae_single

source /opt/ros/humble/setup.bash
source scripts/ros_setup.sh

export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src
export PYTHONPATH=/home/zj/rokae_single/third/openpi/packages/openpi-client/src:${PYTHONPATH:-}
export ROKAE_VLA_ALLOW_MOTION=1

python3 src/vla/openpi-client/execute_openpi_rokae_final.py \
  --action-space cartesian \
  --servo vla_cart \
  --server-host 127.0.0.1 \
  --server-port 8000 \
  --execution-horizon 10 \
  --max-guidance-weight 10.0 \
  --prefix-attention-schedule exp \
  --rtc-queue-threshold 30 \
  --rtc-warmup-timeout-s 120 \
  --max-command-feedback-gap-m 10.0
