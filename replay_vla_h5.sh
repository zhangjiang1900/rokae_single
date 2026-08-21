source scripts/ros_setup.sh
ros2 service call /arm/switch_servo_vla arm_common/srv/SwitchServo "{servo_mode: true}"

conda activate rokae
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src
source /home/zj/rokae_single/src/common/install/setup.bash
source /home/zj/rokae_single/scripts/ros_setup.sh




python3 src/vla/openpi-client/replay_h5_rokae.py \
  --h5_path /home/zj/rokae_single/record_data/2026-07-19/14_24_33/14_24_33_normalize.h5