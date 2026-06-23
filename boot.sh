ps -ef | grep bridge_node
ps -ef | grep system_node
ss -ltnp | grep 5001

#A
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
ros2 run rokae_arm rokae_arm_driver_node_ar5

#B
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash

ros2 service call /arm/set_joint arm_common/srv/SetJoints "{key: 0, start: true, joints_left: [0.0, 0.00, 0.00, 0.000, -0.00, 0.00, 0.0000], joints_right: [0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0], zone: 0.0}"

ros2 service call /arm/switch_servo arm_common/srv/SwitchServo "{servo_mode: true}"

#c
ros2 run rokae_arm arm_write_test --mode official_cos

ros2 run rokae_arm arm_write_test1


#d
python3 /home/zj/rokae/src/tools/monitor_arm_shm.py --output-stem arm_shm_monitor_latest_official --plot-joint 4


#IK
/home/zj/rokae/src/tools/test_fk -fk_joint 0 0 0 0 0 0 0 -ik 534.66 0 451.432  0 0



source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
cd /home/zj/rokae_single
colcon build --packages-select bridge system rokae_arm --symlink-install
source install/setup.bash
运行顺序，每个命令单独开一个终端：

ros2 run bridge bridge_node
ros2 run rokae_arm rokae_arm_driver_node_ar5
ros2 run system system_node_vr
伺服就绪后再发这几个服务：

bash

ros2 service call /arm/clear_error arm_common/srv/ClearError "{}"

ros2 service call /arm/set_enable arm_common/srv/SetEnable "{enable: true, servo_mode: false}"

ros2 service call /servo_move_enable arm_common/srv/ServoMoveEnable "{enable: true, robot_index: 0}"


这次测试请用 system_node_vr，不要用 system_launch.launch，因为它走的是 system_node 和一堆别的节点，不是你现在这条 VR 路径。