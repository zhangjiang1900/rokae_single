source /home/user/rokae/common/install/setup.bash

ros2 service call /arm/clear_error arm_common/srv/ClearError "{}"


ros2 service call /arm/set_joint arm_common/srv/SetJoints "{key: 0, start: true, joints_left: [0.17453293, 0.17453293, 0.0, 0.34906585, 0.0, 0.17453293, 0.0], joints_right: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], zone: 0.0}"



ros2 service call /arm/switch_servo arm_common/srv/SwitchServo "{servo_mode: true}"

ros2 service call /arm/switch_servo arm_common/srv/SwitchServo "{servo_mode: true}"


source install/setup.bash