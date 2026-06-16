

## wheel_config

`package.xml`

```xml
<depend>wheel_utils_py</depend>
```


使用方法代码参考: `src/wheel_utils_py/wheel_config/example.py`

```python
# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/03/10

from wheel_utils_py.wheel_config.config import (
    WheelConfig
)


if __name__ == "__main__":
    # 如果配置文件不存在，会抛异常
    config = WheelConfig("test_config/test_config.yaml")

    #
    # read
    #

    # ip = config.get("ip_1", "")
    ip = config.require("ip_1")
    print(f"ip_1: {ip}")

    # dof = config.get("dof", 7)
    dof = config.require("dof")
    print(f"dof: {dof}")

    traj_vel_max = config.require("traj_vel_max")
    print(f"traj_vel_max: {traj_vel_max}")

    dh_convention = config.require("dh_convention")
    print(f"dh_convention: {dh_convention}")

    tf_row_0 = config.require("tf_cameraLeft_flangeLeft[0]")
    tf_row_1 = config.require("tf_cameraLeft_flangeLeft[1]")
    tf_row_2 = config.require("tf_cameraLeft_flangeLeft[2]")
    tf_row_3 = config.require("tf_cameraLeft_flangeLeft[3]")
    print("tf_row_0: ", tf_row_0)
    print("tf_row_1: ", tf_row_1)
    print("tf_row_2: ", tf_row_2)
    print("tf_row_3: ", tf_row_3)
    print("tf_0_0: ", tf_row_0[0])
    print("tf_0_1: ", tf_row_0[1])
    tf_0_0 = config.require("tf_cameraLeft_flangeLeft[0][0]")
    tf_0_1 = config.require("tf_cameraLeft_flangeLeft[0][1]")
    print("tf_0_0: ", tf_0_0)
    print("tf_0_1: ", tf_0_1)

    e_armR_grasp = config.require("e_armR_grasp")
    print("e_armR_grasp: ", e_armR_grasp)

    home_cart_left = config.require("home_carLeft")
    print("home_cart_left: ", home_cart_left)
    for i in range(len(home_cart_left)):
        print(f"home_cart_left[{i}]: ", home_cart_left[i])

    j1_joint_pos_min = config.require("joint_parameters.joint_1.joint_pos_min")
    j1_d = config.require("joint_parameters.joint_1.d")
    print("joint_1.joint_pos_min: ", j1_joint_pos_min)
    print("joint_1.d: ", j1_d)

    try:
        # 访问不存在的path值，会抛异常
        # 可以使用get方法提供默认值，避免抛异常
        config.require("non_existent_path")
    except Exception as e:
        print("Error: ", e)

    #
    # write
    #
    config.set("ip_1", "192.168.1.1")
    config.set("joint_parameters.joint_1.d", 220.0)
    config.set("e_armR_grasp", [1.1, 2.2, 3.3, 4.4, 5.5, 6.6])
    config.set("tf_cameraLeft_flangeLeft[0]", [1.1, 2.2, 3.3, 4.4])
    config.set("tf_cameraLeft_flangeLeft[1]", [-1.1, -2.2, -3.3, -4.4])
    config.set("tf_cameraLeft_flangeLeft[2]", [5.5, 6.6, 7.7, 8.8])
    config.set("tf_cameraLeft_flangeLeft[3]", [0, 0, 0, 1])
    config.set("home_carLeft", ["home", "backward", "forward"])

    try:
        # 设置不存在的path值，会抛异常
        config.set("non_existent_path", 1)
    except Exception as e:
        print("Error: ", e)
    config.save()

```
