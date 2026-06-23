————————————————————————————————————————————————————————————————————————————
jaka 手眼标定
————————————————————————————————————————————————————————————————————————————

<-- 启动相机节点 -->
sudo -i
source /opt/ros/humble/setup.bash
source /home/user/realsense_ws/install/setup.bash
ros2 launch realsense2_camera rs_launch.py

————————————————————————————————————————————————————————————————————————————

<-- 启动机械臂节点 -->
sudo -i 
ros2 run arm arm_driver_node

————————————————————————————————————————————————————————————————————————————

<-- 上使能 -->
sudo -i
ros2 service call /arm/set_enable arm_common/srv/SetEnable "{enable: true, servo_mode: true}"

<-- 下使能 -->
ros2 service call /arm/set_enable arm_common/srv/SetEnable "{enable: false, servo_mode: true}"
————————————————————————————————————————————————————————————————————————————

<-- 获取机械臂位置信息 -->
ros2 topic echo /arm/get_info

————————————————————————————————————————————————————————————————————————————
<-- 暂停机械臂 -->
ros2 service call /arm/set_hold arm_common/srv/HoldOn "{hold_on: true}"

————————————————————————————————————————————————————————————————————————————

<!-- 启动手眼标定脚本 -->
cd /home/user/q_wheel/src/calibration/hand_eye_calibrate
colcon build
source install/setup.bash
ros2 run hand_eye_calibrate jaka_eye_on_hand_calibrator_left
ros2 run hand_eye_calibrate jaka_eye_on_hand_calibrator_right
ros2 run hand_eye_calibrate jaka_eye_to_hand_calibrator 


————————————————————————————————————————————————————————————————————————————