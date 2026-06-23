
colcon build --packages-up-to rokae_arm bridge system driver \
  --allow-overriding arm_common bridge_common camera_common chassis_common \
  gripper_common io_common remote_common system_common task_common vision_common wheel_utils

colcon build --packages-select hand_eye_calibrate

然后按这个顺序操作。


export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src
ros2 run bridge bridge_node


终端1，启动机械臂：

source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
ros2 run rokae_arm rokae_arm_driver_node_ar5
终端2，启动 bridge：

source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
ros2 run bridge bridge_node
终端3，启动 system：

source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
ros2 run system system_node_vr
终端4，做实验前准备：

source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash

ros2 service call /arm/clear_error arm_common/srv/ClearError "{}"
ros2 service call /arm/set_enable arm_common/srv/SetEnable "{enable: true, servo_mode: false}"
ros2 service call /system_vr/reset system_common/srv/Reset "{reset: true}"


ros2 service call /arm/switch_servo arm_common/srv/SwitchServo "{servo_mode: true}"

ros2 service call /arm/set_joint arm_common/srv/SetJoints "{key: 0, start: true, joints_left: [0.20829530, 0.20637915, 0.06499980, 0.53424764, -0.00437856, 0.19334798, 0.00000431], joints_right: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], zone: 0.0}"


ros2 service call /vr_loop arm_common/srv/VrLoop "{start: true}"
先确认三件事：

ros2 topic echo /bridge/get_info --once
ros2 topic echo /system_vr/vr_state --once
ros2 topic echo /arm/get_info --once
你要看到：

/bridge/get_info 里 remote.online: true
/system_vr/vr_state 有数据
/arm/get_info 里机械臂在线，且伺服模式已经切上去
VR 里不是“进 Unity 就自动动”，当前按键映射在 vr_config.h：

长按 X：左臂初始化/重置参考点
按住 LB：左臂开始跟随
松开 LB：停止跟随，保持当前位置
短按 B：重置 teleop anchor
LT：左手抓取量