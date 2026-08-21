
colcon build --packages-up-to rokae_arm bridge system driver \
  --allow-overriding arm_common bridge_common camera_common chassis_common control_profile_common \
  gripper_common io_common remote_common system_common task_common vision_common wheel_utils




source /opt/ros/humble/setup.bash

PYTHONNOUSERSITE=1 colcon build \
  --packages-up-to rokae_arm bridge system driver \
  --allow-overriding \
  arm_common bridge_common camera_common chassis_common control_profile_common \
  gripper_common io_common remote_common system_common \
  task_common vision_common wheel_utils utils_common






colcon build --packages-select hand_eye_calibrate

然后按这个顺序操作。


export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src
ros2 run bridge bridge_node


source /opt/ros/humble/setup.bash
cd /home/zj/rokae_single
colcon build --packages-up-to rokae_arm bridge system driver   # 现在会自动带上 sampler_common
colcon build --packages-select hand_eye_calibrate
