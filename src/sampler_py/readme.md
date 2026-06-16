```sh
source install/setup.bash && ros2 run sampler fake_joint_status_node --ros-args -p topic:=driver_status
source install/setup.bash && ros2 run sampler fake_joint_data_node --ros-args -p fake_joint_data_topic:=driver_pvt
source install/setup.bash && ros2 run sampler fake_endexp_data_node  --ros-args -p topic:=end_pos


export ROS_DOMAIN_ID=30

source install/setup.bash && ros2 run sampler_py sampler

source install/setup.bash && ros2 run sampler_py mock_driverpvt --ros-args -p topic:=driver_pvt
source install/setup.bash && ros2 run sampler_py mock_endpos --ros-args -p topic:=end_pos
source install/setup.bash && ros2 run sampler_py mock_driverstate --ros-args -p topic:=driver_state

ros2 launch realsense2_camera rs_launch.py
```

# old

```
ros2 launch sampler launch.py \
  camera_names:='["head"]' \
  camera_topic_names:='["/camera/camera/color/image_rect_raw/compressed"]' \
  camera_depth_topic_names:='["/camera/camera/depth/image_rect_raw"]' \
  camera_fpses:='[30]' \
  driver_pvt_topic_name:=/driver_pvt \
  end_pos_topic_name:=/end_pos \
  config:=loong.yaml
```
