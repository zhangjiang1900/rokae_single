conda activate rokae
source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash
export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src
source /home/zj/rokae_single/src/common/install/setup.bash
source /home/zj/rokae_single/scripts/ros_setup.sh


ros2 run rokae_arm rokae_arm_driver_node_ar5


ros2 run bridge bridge_node


ros2 run driver effector_node #夹抓-无，
ros2 run sampler_py rs_camera_node #相机节点，无


#VR 笛卡尔
ros2 service call /arm/switch_servo_vr_cart arm_common/srv/SwitchServo "{servo_mode: true}"

ros2 run system system_node_vr --ros-args \
  -p remote_plan_type:=cartesian \
  -p period_profile:=vr_cart
  
#VR joint
ros2 service call /arm/switch_servo_vr_joint \
  arm_common/srv/SwitchServo "{servo_mode: true}"
  
ros2 run system system_node_vr --ros-args \
  -p remote_plan_type:=joint \
  -p period_profile:=vr_joint



ros2 run sampler_bag_server tcp_bag_server

#sampler（record.py 连的 WS 服务，localhost:18780）
ros2 run sampler_py sampler

# 手臂/夹爪状态 → /sampler/driver_pvt（录进数据 + GUI 显示关节）
ros2 run sampler_py sampler_driver_state



#终端9（必须在 (rokae) 里）
python /home/zj/rokae_single/record.py



##########################笛卡尔####################################


source /opt/ros/humble/setup.bash
source /home/zj/rokae_single/install/setup.bash


ros2 run rokae_arm rokae_arm_driver_node_ar5



export WHEEL_CONFIG_HOME=/home/zj/rokae_single/src
ros2 run bridge bridge_node



ros2 service call /arm/switch_servo_vr_cart \
  arm_common/srv/SwitchServo "{servo_mode: true}"



ros2 run system system_node_vr \
  --ros-args -p remote_plan_type:=cartesian -p period_profile:=vr_cart
