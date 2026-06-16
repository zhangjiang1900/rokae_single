# Copyright (c) WheelLoong - All Rights Reserved.
#
# Unauthorized copying of this file, via any medium is strictly prohibited
# Proprietary and confidential
# Author: Min.Wu <wumin@openloong.net>, 2026/03/18

from __future__ import annotations

import time

from shm_py_tools.layouts import (
    SharedMemoryBinding,
    build_supported_specs,
    load_driver_config,
)


def main():
    config = load_driver_config()
    specs = build_supported_specs(config)
    bindings: list[SharedMemoryBinding] = []

    try:
        jnt_sens = SharedMemoryBinding(specs["jntSens"])
        bindings.append(jnt_sens)
        jnt_sens.write(
            {
                "j": [1.0, 1.1, 1.2, 1.3],
                "w": [11.0, 11.1, 11.2, 11.3],
                "t": [21.0, 21.1, 21.2, 21.3],
                "c": [31.0, 31.1, 31.2, 31.3],
                "enable": [32, 33, 34, 35],
                "state": [41, 42, 43, 44],
                "errCode": [51, 52, 53, 54],
                "temperature": [61, 62, 63, 64],
            }
        )
        print("wrote jntSens")

        jnt_ctrl = SharedMemoryBinding(specs["jntCtrl"])
        bindings.append(jnt_ctrl)
        jnt_ctrl.write(
            {
                "j": [101.0, 101.1, 101.2, 101.3],
                "w": [111.0, 111.1, 111.2, 111.3],
                "t": [121.0, 121.1, 121.2, 121.3],
                "kp": [131.0, 131.1, 131.2, 131.3],
                "kd": [141.0, 141.1, 141.2, 141.3],
                "maxTorFwd": [151.0, 151.1, 151.2, 151.3],
            }
        )
        print("wrote jntCtrl")

        arm_sens = SharedMemoryBinding(specs["armSens"])
        bindings.append(arm_sens)
        arm_sens.write(
            {
                "j": [
                    [201.0, 201.1, 201.2, 201.3, 201.4, 201.5, 201.6, 201.7],
                    [301.0, 301.1, 301.2, 301.3, 301.4, 301.5, 301.6, 301.7],
                ],
                "w": [
                    [211.0, 211.1, 211.2, 211.3, 211.4, 211.5, 211.6, 211.7],
                    [311.0, 311.1, 311.2, 311.3, 311.4, 311.5, 311.6, 311.7],
                ],
                "t": [
                    [221.0, 221.1, 221.2, 221.3, 221.4, 221.5, 221.6, 221.7],
                    [321.0, 321.1, 321.2, 321.3, 321.4, 321.5, 321.6, 321.7],
                ],
                "enable": [
                    [231, 232, 233, 234, 235, 236, 237, 238],
                    [331, 332, 333, 334, 335, 336, 337, 338],
                ],
                "state": [
                    [241, 242, 243, 244, 245, 246, 247, 248],
                    [341, 342, 343, 344, 345, 346, 347, 348],
                ],
                "errCode": [
                    [251, 252, 253, 254, 255, 256, 257, 258],
                    [351, 352, 353, 354, 355, 356, 357, 358],
                ],
                "temperature": [
                    [261, 262, 263, 264, 265, 266, 267, 268],
                    [361, 362, 363, 364, 365, 366, 367, 368],
                ],
            }
        )
        print("wrote armSens")

        arm_ctrl = SharedMemoryBinding(specs["armCtrl"])
        bindings.append(arm_ctrl)
        arm_ctrl.write(
            {
                "j": [
                    [401.0, 401.1, 401.2, 401.3, 401.4, 401.5, 401.6, 401.7],
                    [501.0, 501.1, 501.2, 501.3, 501.4, 501.5, 501.6, 501.7],
                ],
                "w": [
                    [411.0, 411.1, 411.2, 411.3, 411.4, 411.5, 411.6, 411.7],
                    [511.0, 511.1, 511.2, 511.3, 511.4, 511.5, 511.6, 511.7],
                ],
                "t": [
                    [421.0, 421.1, 421.2, 421.3, 421.4, 421.5, 421.6, 421.7],
                    [521.0, 521.1, 521.2, 521.3, 521.4, 521.5, 521.6, 521.7],
                ],
                "kp": [
                    [431.0, 431.1, 431.2, 431.3, 431.4, 431.5, 431.6, 431.7],
                    [531.0, 531.1, 531.2, 531.3, 531.4, 531.5, 531.6, 531.7],
                ],
                "kd": [
                    [441.0, 441.1, 441.2, 441.3, 441.4, 441.5, 441.6, 441.7],
                    [541.0, 541.1, 541.2, 541.3, 541.4, 541.5, 541.6, 541.7],
                ],
                "maxTorFwd": [
                    [451.0, 451.1, 451.2, 451.3, 451.4, 451.5, 451.6, 451.7],
                    [551.0, 551.1, 551.2, 551.3, 551.4, 551.5, 551.6, 551.7],
                ],
            }
        )
        print("wrote armCtrl")

        effector_sens = SharedMemoryBinding(specs["effectorSens"])
        bindings.append(effector_sens)
        effector_sens.write(
            {
                "j": [[601.0], [701.0]],
                "w": [[611.0], [711.0]],
            }
        )
        print("wrote effectorSens")

        effector_ctrl = SharedMemoryBinding(specs["effectorCtrl"])
        bindings.append(effector_ctrl)
        effector_ctrl.write(
            {
                "j": [[801.0], [901.0]],
                "w": [[811.0], [911.0]],
            }
        )
        print("wrote effectorCtrl")

        driver_ctrl = SharedMemoryBinding(specs["driverCtrl"])
        bindings.append(driver_ctrl)
        driver_ctrl.write(
            {
                "arm_enable": [
                    [0, 1, 2, 3, 4, 5, 6, 7],
                    [10, 11, 12, 13, 14, 15, 16, 17],
                ],
                "arm_mode": [
                    [20, 21, 22, 23, 24, 25, 26, 27],
                    [30, 31, 32, 33, 34, 35, 36, 37],
                ],
                "effector_enable": [
                    [40],
                    [50],
                ],
                "effector_mode": [
                    [60],
                    [70],
                ],
                "jnt_enable": [80, 81, 82, 83],
                "jnt_mode": [90, 91, 92, 93],
            }
        )
        print("wrote driverCtrl")

        shm_imu = SharedMemoryBinding(specs["shmImu"])
        bindings.append(shm_imu)
        shm_imu.write(
            {
                "rpy": [1001.0, 1001.1, 1001.2],
                "gyr": [1011.0, 1011.1, 1011.2],
                "acc": [1021.0, 1021.1, 1021.2],
            }
        )
        print("wrote shmImu")

        shm_chassis_info = SharedMemoryBinding(specs["shmChassisInfo"])
        bindings.append(shm_chassis_info)
        shm_chassis_info.write(
            {
                "fbGear": 6,
                "fbXLinear": 1101.1,
                "fbYLinear": 1102.2,
                "fbZAngular": 10.3,
                "fbChargeState": 1,
                "fbRemainingCapacity": 87.56,
                "fbEStop": 0,
            }
        )
        print("wrote shmChassisInfo")

        shm_chassis_ctrl = SharedMemoryBinding(specs["shmChassisCtrl"])
        bindings.append(shm_chassis_ctrl)
        shm_chassis_ctrl.write(
            {
                "cmdGear": 6,
                "cmdXLinear": 1201.1,
                "cmdYLinear": 1202.2,
                "cmdZAngular": 12.3,
            }
        )
        print("wrote shmChassisCtrl")

        shm_io_ctrl = SharedMemoryBinding(specs["shmIoCtrl"])
        bindings.append(shm_io_ctrl)
        shm_io_ctrl.write(
            {
                "do_enable": 1,
                "do_index": 0b11_1111_1111,
                "do_value": 1,
                "go_enable": 0,
                "go_index": 0,
                "go_value": 2,
            }
        )
        print("wrote shmIoCtrl")

        shm_io_sense = SharedMemoryBinding(specs["shmIoSense"])
        bindings.append(shm_io_sense)
        shm_io_sense.write(
            {
                "di_values": [1, 0, 1, 0, 1, 0, 1, 0, 1, 0],
                "do_values": [0, 1, 0, 1, 0, 1, 0, 1, 0, 1],
                "gi": [0, 1, 0, 1, 0],
                "go": [0, 1, 2, 3, 4],
                "ai": [3100.0, 3100.1, 3100.2, 3100.3, 3100.4, 3100.5, 3100.6],
                "ao": [3200.0, 3200.1, 3200.2, 3200.3, 3200.4, 3200.5, 3200.6],
            }
        )
        print("wrote shmIoSense")

        shm_mani_info = SharedMemoryBinding(specs["shmManiInfo"])
        bindings.append(shm_mani_info)
        shm_mani_info.write(
            {
                "planKey": 1301,
                "planName": "manual_test",
                "state": [2, 3],
                "refCoordinate": 2,
                "realEffector": [
                    [
                        1400.0, 1400.1, 1400.2, 1400.3, 1400.4, 1400.5, 1400.6,
                    ],
                    [
                        1500.0, 1500.1, 1500.2, 1500.3, 1500.4, 1500.5, 1500.6,
                    ],
                ],
                "expEffector": [
                    [
                        1600.0, 1600.1, 1600.2, 1600.3, 1600.4, 1600.5, 1600.6,
                    ],
                    [
                        1700.0, 1700.1, 1700.2, 1700.3, 1700.4, 1700.5, 1700.6,
                    ],
                ],
                "errorNeck": [0.1, 0.2],
                "errorLumbar": [0.3, 0.4],
                "errorChassis": [0.5, 0.6],
            }
        )
        print("wrote shmManiInfo")

        shm_mani_ctrl = SharedMemoryBinding(specs["shmManiCtrl"])
        bindings.append(shm_mani_ctrl)
        shm_mani_ctrl.write(
            {
                "filtLevel": 3,
                "useCoordinate": 2,
                "armBasePosUsed": "ref_pose",
                "armBasePosDisplay": "ref_display",
                "toolLocalPosUsed": "tool_used",
                "toolLocalPosDisplay": "tool_display",
                "armMode": [2, 3],
                "neckMode": 2,
                "lumbarMode": 3,
                "chassisMode": 2,
                "armCmd": [
                    [2000.0, 2000.1, 2000.2, 2000.3, 2000.4, 2000.5, 2000.6],
                    [2100.0, 2100.1, 2100.2, 2100.3, 2100.4, 2100.5, 2100.6],
                ],
                "armFM": [
                    [2200.0, 2200.1, 2200.2, 2200.3, 2200.4, 2200.5],
                    [2300.0, 2300.1, 2300.2, 2300.3, 2300.4, 2300.5],
                ],
                "neckCmd": [2400.0, 2400.1],
                "lumbarCmd": [2410.0, 2410.1],
                "effectorCmd": [2420.0, 2420.1],
                "armAngleCmd": [2430.0, 2430.1],
                "chassisCmd": [2440.0, 2440.1, 2440.2],
            }
        )
        print("wrote shmManiCtrl")
        print("------")
        print("stop with Ctrl+C")
        # 如果直接退出，则可能会因为析构导致共享内存被删除，不方便测试
        while True:
            time.sleep(0.2)
    finally:
        for binding in reversed(bindings):
            binding.destroy_like_dc()


if __name__ == "__main__":
    main()
