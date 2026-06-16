```sh
source install/setup.bash
ros2 run sampler_bag_server bag_server

source install/setup.bash
ros2 service call /start_storage sampler_bag_server/srv/StartStorage "{storage_root: './my_bag_test_01', topics: ['/head/color/image_raw/compressed', '/left/color/image_raw/compressed', '/driver_pvt']}"
```



代码变更说明:

之前采用 命令行的方式启动，而不是采用api的方式，无法解决第一针的数据延迟问题，因为不知道什么时候真正开始采集
采用rosbag的python api并配合Qos，尝试多次后发现有坑。如采用线程方式会有丢帧情况，采用进程方式会无法正确关闭录制
最后采用rosbag c++ api，然后也优化了sampler-py中的ros通讯的一些底层参数
用的tcp来和录制（c++ rosbag）进行通讯的，没有用ros的服务（service）机制，用了service测试有点问题