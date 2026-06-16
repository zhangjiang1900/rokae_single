import pytest

from shm_py_tools.layouts import (
    DriverConfig,
    SharedMemoryBinding,
    build_supported_specs,
)


def test_contiguous_layout_roundtrip():
    config = DriverConfig(arm_dof=8, effector_dof=1, neck_dof=2, lumbar_dof=2)
    specs = build_supported_specs(config)
    layout = specs["shmImu"].layout
    payload = layout.encode(
        {
            "rpy": [1.0, 2.0, 3.0],
            "gyr": [4.0, 5.0, 6.0],
            "acc": [7.0, 8.0, 9.0],
        }
    )

    assert len(payload) == 36
    decoded = layout.decode(payload)
    assert decoded["rpy"] == pytest.approx([1.0, 2.0, 3.0])
    assert decoded["gyr"] == pytest.approx([4.0, 5.0, 6.0])
    assert decoded["acc"] == pytest.approx([7.0, 8.0, 9.0])

    layout = specs["shmManiCtrl"].layout
    payload = layout.encode(
        {
            "filtLevel": 2,
            "useCoordinate": 1,
            "armBasePosUsed": "ref_pose_used",
            "armBasePosDisplay": "ref_display",
            "toolLocalPosUsed": "tool_used",
            "toolLocalPosDisplay": "tool_display",
            "armMode": [2, 3],
            "neckMode": 2,
            "lumbarMode": 3,
            "chassisMode": 6,
            "armCmd": [
                [1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.4],
                [4.0, 5.0, 6.0, 0.5, 0.6, 0.7, 0.8],
            ],
            "armFM": [
                [0.1, 0.2, 0.3, 0.4, 0.5, 0.6],
                [0.7, 0.8, 0.9, 1.0, 1.1, 1.2],
            ],
            "neckCmd": [0.1, 0.2],
            "lumbarCmd": [0.3, 0.4],
            "effectorCmd": [0.5, 0.6],
            "armAngleCmd": [0.7, 0.8],
            "chassisCmd": [0.9, 1.0, 1.1],
        }
    )

    assert len(payload) == layout.payload_size
    decoded = layout.decode(payload)
    assert decoded["filtLevel"] == 2
    assert decoded["useCoordinate"] == 1
    assert decoded["armBasePosUsed"] == "ref_pose_used"
    assert decoded["armBasePosDisplay"] == "ref_display"
    assert decoded["toolLocalPosUsed"] == "tool_used"
    assert decoded["toolLocalPosDisplay"] == "tool_display"
    assert decoded["armMode"] == [2, 3]
    assert decoded["neckMode"] == 2
    assert decoded["lumbarMode"] == 3
    assert decoded["chassisMode"] == 6
    assert decoded["armCmd"][0] == pytest.approx(
        [1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.4]
    )
    assert decoded["armCmd"][1] == pytest.approx(
        [4.0, 5.0, 6.0, 0.5, 0.6, 0.7, 0.8]
    )
    assert decoded["armFM"][0] == pytest.approx(
        [0.1, 0.2, 0.3, 0.4, 0.5, 0.6]
    )
    assert decoded["armFM"][1] == pytest.approx(
        [0.7, 0.8, 0.9, 1.0, 1.1, 1.2]
    )
    assert decoded["neckCmd"] == pytest.approx([0.1, 0.2])
    assert decoded["lumbarCmd"] == pytest.approx([0.3, 0.4])
    assert decoded["effectorCmd"] == pytest.approx([0.5, 0.6])
    assert decoded["armAngleCmd"] == pytest.approx([0.7, 0.8])
    assert decoded["chassisCmd"] == pytest.approx([0.9, 1.0, 1.1])

    layout = specs["shmManiInfo"].layout
    payload = layout.encode(
        {
            "planKey": 1301,
            "planName": "manual_test",
            "state": [2, 3],
            "refCoordinate": 2,
            "realEffector": [
                [1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.4],
                [4.0, 5.0, 6.0, 0.5, 0.6, 0.7, 0.8],
            ],
            "expEffector": [
                [7.0, 8.0, 9.0, 0.9, 1.0, 1.1, 1.2],
                [10.0, 11.0, 12.0, 1.3, 1.4, 1.5, 1.6],
            ],
            "errorNeck": [0.1, 0.2],
            "errorLumbar": [0.3, 0.4],
            "errorChassis": [0.5, 0.6],
        }
    )

    assert len(payload) == layout.payload_size
    decoded = layout.decode(payload)
    assert decoded["planKey"] == 1301
    assert decoded["planName"] == "manual_test"
    assert decoded["state"] == [2, 3]
    assert decoded["refCoordinate"] == 2
    assert decoded["realEffector"][0] == pytest.approx(
        [1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.4]
    )
    assert decoded["realEffector"][1] == pytest.approx(
        [4.0, 5.0, 6.0, 0.5, 0.6, 0.7, 0.8]
    )
    assert decoded["expEffector"][0] == pytest.approx(
        [7.0, 8.0, 9.0, 0.9, 1.0, 1.1, 1.2]
    )
    assert decoded["expEffector"][1] == pytest.approx(
        [10.0, 11.0, 12.0, 1.3, 1.4, 1.5, 1.6]
    )
    assert decoded["errorNeck"] == pytest.approx([0.1, 0.2])
    assert decoded["errorLumbar"] == pytest.approx([0.3, 0.4])
    assert decoded["errorChassis"] == pytest.approx([0.5, 0.6])

    layout = specs["shmIoCtrl"].layout
    payload = layout.encode(
        {
            "do_enable": 1,
            "do_index": 0b11_1111_1111,
            "do_value": 1,
            "go_enable": 0,
            "go_index": 0,
            "go_value": 2,
        }
    )
    assert len(payload) == 24
    decoded = layout.decode(payload)
    assert decoded["do_enable"] == 1
    assert decoded["do_index"] == 0b11_1111_1111
    assert decoded["do_value"] == 1
    assert decoded["go_enable"] == 0
    assert decoded["go_index"] == 0
    assert decoded["go_value"] == 2

    layout = specs["shmIoSense"].layout
    payload = layout.encode(
        {
            "di_values": [1, 0, 1, 0, 1, 0, 1, 0, 1, 0],
            "do_values": [0, 1, 0, 1, 0, 1, 0, 1, 0, 1],
            "gi": [0, 1, 0, 1, 0],
            "go": [0, 1, 2, 3, 4],
            "ai": [3100.0, 3100.1, 3100.2, 3100.3, 3100.4, 3100.5, 3100.6],
            "ao": [3200.0, 3200.1, 3200.2, 3200.3, 3200.4, 3200.5, 3200.6],
        }
    )
    assert len(payload) == 88
    decoded = layout.decode(payload)
    assert decoded["di_values"] == [1, 0, 1, 0, 1, 0, 1, 0, 1, 0]
    assert decoded["do_values"] == [0, 1, 0, 1, 0, 1, 0, 1, 0, 1]
    assert decoded["gi"] == [0, 1, 0, 1, 0]
    assert decoded["go"] == [0, 1, 2, 3, 4]
    assert decoded["ai"] == pytest.approx(
        [3100.0, 3100.1, 3100.2, 3100.3, 3100.4, 3100.5, 3100.6]
    )
    assert decoded["ao"] == pytest.approx(
        [3200.0, 3200.1, 3200.2, 3200.3, 3200.4, 3200.5, 3200.6]
    )


def test_segmented_layout_roundtrip():
    config = DriverConfig(arm_dof=8, effector_dof=1, neck_dof=2, lumbar_dof=2)
    specs = build_supported_specs(config)
    layout = specs["jntCtrl"].layout
    # 长度是从配置文件中读取出来的
    encoded = layout.encode_segments(
        {
            "j": [1.0, 1.1, 1.2, 1.3],
            "w": [2.0, 2.1, 2.2, 2.3],
            "t": [3.0, 3.1, 3.2, 3.3],
            "kp": [4.0, 4.1, 4.2, 4.3],
            "kd": [5.0, 5.1, 5.2, 5.3],
            "maxTorFwd": [6.0, 6.1, 6.2, 6.3],
        }
    )

    assert sum(len(chunk) for chunk in encoded) == layout.payload_size
    decoded = layout.decode_segments(encoded)
    assert decoded["j"] == pytest.approx([1.0, 1.1, 1.2, 1.3])
    assert decoded["w"] == pytest.approx([2.0, 2.1, 2.2, 2.3])
    assert decoded["t"] == pytest.approx([3.0, 3.1, 3.2, 3.3])
    assert decoded["kp"] == pytest.approx([4.0, 4.1, 4.2, 4.3])
    assert decoded["kd"] == pytest.approx([5.0, 5.1, 5.2, 5.3])
    assert decoded["maxTorFwd"] == pytest.approx([6.0, 6.1, 6.2, 6.3])

    layout = specs["driverCtrl"].layout
    encoded = layout.encode_segments(
        {
            "arm_enable": [
                [0, 1, 0, 1, 0, 1, 0, 1],
                [0, 1, 0, 1, 0, 1, 0, 1],
            ],
            "arm_mode": [
                [0, 1, 0, 1, 0, 1, 0, 1],
                [1, 0, 1, 0, 1, 0, 1, 0],
            ],
            "effector_enable": [
                [0],
                [1],
            ],
            "effector_mode": [
                [0],
                [1],
            ],
            "jnt_enable": [0, 1, 0, 1],
            "jnt_mode": [1, 0, 1, 0],
        }
    )

    assert sum(len(chunk) for chunk in encoded) == layout.payload_size
    decoded = layout.decode_segments(encoded)
    assert decoded["arm_enable"] == [
        [0, 1, 0, 1, 0, 1, 0, 1],
        [0, 1, 0, 1, 0, 1, 0, 1],
    ]
    assert decoded["arm_mode"] == [
        [0, 1, 0, 1, 0, 1, 0, 1],
        [1, 0, 1, 0, 1, 0, 1, 0],
    ]
    assert decoded["effector_enable"] == [[0], [1]]
    assert decoded["effector_mode"] == [[0], [1]]
    assert decoded["jnt_enable"] == [0, 1, 0, 1]
    assert decoded["jnt_mode"] == [1, 0, 1, 0]


def test_supported_marks_are_stable():
    config = DriverConfig(arm_dof=8, effector_dof=1, neck_dof=2, lumbar_dof=2)
    specs = build_supported_specs(config, base_mark=2178)
    assert list(specs.keys()) == [
        "jntSens",
        "jntCtrl",
        "armSens",
        "armCtrl",
        "effectorSens",
        "effectorCtrl",
        "driverCtrl",
        "shmImu",
        "shmChassisInfo",
        "shmChassisCtrl",
        "shmManiInfo",
        "shmManiCtrl",
        "shmIoCtrl",
        "shmIoSense",
    ]
    assert [spec.mark for spec in specs.values()] == [
        2178,
        2179,
        2180,
        2181,
        2182,
        2183,
        2184,
        2185,
        2186,
        2187,
        2188,
        2189,
        2190,
        2191,
    ]

    driver_fields = [field.name for field in specs["driverCtrl"].layout.fields]
    assert driver_fields == [
        "arm_enable",
        "arm_enable",
        "arm_mode",
        "arm_mode",
        "jnt_enable",
        "jnt_mode",
        "effector_enable",
        "effector_enable",
        "effector_mode",
        "effector_mode",
    ]


def test_binding_roundtrip(tmp_path):
    token = tmp_path / "ftok.token"
    token.write_text("wheel_utils_binding", encoding="utf-8")
    config = DriverConfig(arm_dof=8, effector_dof=1, neck_dof=2, lumbar_dof=2)
    specs = build_supported_specs(config, base_mark=401)
    writer_chassis_ctrl = None
    reader_chassis_ctrl = None
    writer_chassis_info = None
    reader_chassis_info = None
    writer_io_ctrl = None
    reader_io_ctrl = None
    writer_io_sense = None
    reader_io_sense = None

    try:
        writer_chassis_ctrl = SharedMemoryBinding(
            specs["shmChassisCtrl"],
            token_path=str(token),
        )
        reader_chassis_ctrl = SharedMemoryBinding(
            specs["shmChassisCtrl"],
            token_path=str(token),
        )

        writer_chassis_ctrl.write({"cmdGear": 6,
                                   "cmdXLinear": -0.5,
                                   "cmdYLinear": 0.25,
                                   "cmdZAngular": 0.0})
        result = reader_chassis_ctrl.read(enforce=True)
        assert result.value["cmdGear"] == 6
        assert result.value["cmdXLinear"] == pytest.approx(-0.5)
        assert result.value["cmdYLinear"] == pytest.approx(0.25)
        assert result.value["cmdZAngular"] == pytest.approx(0.0)

        writer_chassis_info = SharedMemoryBinding(
            specs["shmChassisInfo"],
            token_path=str(token),
        )
        reader_chassis_info = SharedMemoryBinding(
            specs["shmChassisInfo"],
            token_path=str(token),
        )
        writer_chassis_info.write({"fbGear": 6,
                                   "fbXLinear": -0.45,
                                   "fbYLinear": 0.2,
                                   "fbZAngular": 0.05,
                                   "fbChargeState": True,
                                   "fbRemainingCapacity": 87.56,
                                   "fbEStop": False})
        result = reader_chassis_info.read(enforce=True)
        assert result.value["fbGear"] == 6
        assert result.value["fbXLinear"] == pytest.approx(-0.45)
        assert result.value["fbYLinear"] == pytest.approx(0.2)
        assert result.value["fbZAngular"] == pytest.approx(0.05)
        # 注意布尔值的比较，因为我们用了b编码，所以True会被编码为1，False会被编码为0
        assert result.value["fbChargeState"] == 1
        assert result.value["fbRemainingCapacity"] == pytest.approx(87.56)
        assert result.value["fbEStop"] == 0

        writer_chassis_info.write({"fbGear": 6,
                                   "fbXLinear": -0.45,
                                   "fbYLinear": 0.2,
                                   "fbZAngular": 0.05,
                                   "fbChargeState": 0,
                                   "fbRemainingCapacity": 87.56,
                                   "fbEStop": 100})
        result = reader_chassis_info.read(enforce=True)
        assert result.value["fbGear"] == 6
        assert result.value["fbXLinear"] == pytest.approx(-0.45)
        assert result.value["fbYLinear"] == pytest.approx(0.2)
        assert result.value["fbZAngular"] == pytest.approx(0.05)
        assert result.value["fbChargeState"] == 0
        assert result.value["fbRemainingCapacity"] == pytest.approx(87.56)
        # 本质上是个byte，我们写入100，读取出来也是100
        assert result.value["fbEStop"] == 100

        writer_io_ctrl = SharedMemoryBinding(
            specs["shmIoCtrl"],
            token_path=str(token),
        )
        reader_io_ctrl = SharedMemoryBinding(
            specs["shmIoCtrl"],
            token_path=str(token),
        )
        io_ctrl_value = {
            "do_enable": 1,
            "do_index": 0b11_1111_1111,
            "do_value": 1,
            "go_enable": 0,
            "go_index": 0,
            "go_value": 3,
        }
        writer_io_ctrl.write(io_ctrl_value)
        result = reader_io_ctrl.read(enforce=True)
        assert result.value == io_ctrl_value

        writer_io_sense = SharedMemoryBinding(
            specs["shmIoSense"],
            token_path=str(token),
        )
        reader_io_sense = SharedMemoryBinding(
            specs["shmIoSense"],
            token_path=str(token),
        )
        io_sense_value = {
            "di_values": [1, 0, 1, 0, 1, 0, 1, 0, 1, 0],
            "do_values": [0, 1, 0, 1, 0, 1, 0, 1, 0, 1],
            "gi": [0, 1, 0, 1, 0],
            "go": [0, 1, 2, 3, 4],
            "ai": [3100.0, 3100.1, 3100.2, 3100.3, 3100.4, 3100.5, 3100.6],
            "ao": [3200.0, 3200.1, 3200.2, 3200.3, 3200.4, 3200.5, 3200.6],
        }
        writer_io_sense.write(io_sense_value)
        result = reader_io_sense.read(enforce=True)
        assert result.value["di_values"] == io_sense_value["di_values"]
        assert result.value["do_values"] == io_sense_value["do_values"]
        assert result.value["gi"] == io_sense_value["gi"]
        assert result.value["go"] == io_sense_value["go"]
        assert result.value["ai"] == pytest.approx(io_sense_value["ai"])
        assert result.value["ao"] == pytest.approx(io_sense_value["ao"])
    finally:
        if reader_io_sense is not None:
            reader_io_sense.destroy_like_dc()
        if writer_io_sense is not None:
            writer_io_sense.destroy_like_dc()
        if reader_io_ctrl is not None:
            reader_io_ctrl.destroy_like_dc()
        if writer_io_ctrl is not None:
            writer_io_ctrl.destroy_like_dc()
        if reader_chassis_ctrl is not None:
            reader_chassis_ctrl.destroy_like_dc()
        if writer_chassis_ctrl is not None:
            writer_chassis_ctrl.destroy_like_dc()
        if reader_chassis_info is not None:
            reader_chassis_info.destroy_like_dc()
        if writer_chassis_info is not None:
            writer_chassis_info.destroy_like_dc()

    writer_arm_ctrl = None
    reader_arm_ctrl = None
    writer_driver_ctrl = None
    reader_driver_ctrl = None

    value = {
        "j": [
            [1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 1.6, 1.7],
            [2.0, 2.1, 2.2, 2.3, 2.4, 2.5, 2.6, 2.7],
        ],
        "w": [
            [3.0, 3.1, 3.2, 3.3, 3.4, 3.5, 3.6, 3.7],
            [4.0, 4.1, 4.2, 4.3, 4.4, 4.5, 4.6, 4.7],
        ],
        "t": [
            [5.0, 5.1, 5.2, 5.3, 5.4, 5.5, 5.6, 5.7],
            [6.0, 6.1, 6.2, 6.3, 6.4, 6.5, 6.6, 6.7],
        ],
        "kp": [
            [7.0, 7.1, 7.2, 7.3, 7.4, 7.5, 7.6, 7.7],
            [8.0, 8.1, 8.2, 8.3, 8.4, 8.5, 8.6, 8.7],
        ],
        "kd": [
            [9.0, 9.1, 9.2, 9.3, 9.4, 9.5, 9.6, 9.7],
            [10.0, 10.1, 10.2, 10.3, 10.4, 10.5, 10.6, 10.7],
        ],
        "maxTorFwd": [
            [11.0, 11.1, 11.2, 11.3, 11.4, 11.5, 11.6, 11.7],
            [12.0, 12.1, 12.2, 12.3, 12.4, 12.5, 12.6, 12.7],
        ],
    }
    try:
        writer_arm_ctrl = SharedMemoryBinding(
            specs["armCtrl"],
            token_path=str(token),
        )
        reader_arm_ctrl = SharedMemoryBinding(
            specs["armCtrl"],
            token_path=str(token),
        )

        writer_arm_ctrl.write(value)
        result = reader_arm_ctrl.read(enforce=True)

        assert result.value["j"][0] == pytest.approx(value["j"][0])
        assert result.value["j"][1] == pytest.approx(value["j"][1])
        assert result.value["w"][0] == pytest.approx(value["w"][0])
        assert result.value["w"][1] == pytest.approx(value["w"][1])
        assert result.value["kp"][0] == pytest.approx(value["kp"][0])
        assert result.value["kp"][1] == pytest.approx(value["kp"][1])

        writer_driver_ctrl = SharedMemoryBinding(
            specs["driverCtrl"],
            token_path=str(token),
        )
        reader_driver_ctrl = SharedMemoryBinding(
            specs["driverCtrl"],
            token_path=str(token),
        )

        driver_value = {
            "arm_enable": [
                [0, 1, 0, 1, 0, 1, 0, 1],
                [0, 1, 0, 1, 0, 1, 0, 1],
            ],
            "arm_mode": [
                [0, 1, 0, 1, 0, 1, 0, 1],
                [1, 0, 1, 0, 1, 0, 1, 0],
            ],
            "effector_enable": [
                [0],
                [1],
            ],
            "effector_mode": [
                [0],
                [1],
            ],
            "jnt_enable": [0, 1, 0, 1],
            "jnt_mode": [1, 0, 1, 0],
        }
        writer_driver_ctrl.write(driver_value)
        result = reader_driver_ctrl.read(enforce=True)

        assert result.value["arm_enable"] == driver_value["arm_enable"]
        assert result.value["arm_mode"] == driver_value["arm_mode"]
        assert result.value["effector_enable"] == driver_value["effector_enable"]
        assert result.value["effector_mode"] == driver_value["effector_mode"]
        assert result.value["jnt_enable"] == driver_value["jnt_enable"]
        assert result.value["jnt_mode"] == driver_value["jnt_mode"]
    finally:
        if reader_driver_ctrl is not None:
            reader_driver_ctrl.destroy_like_dc()
        if writer_driver_ctrl is not None:
            writer_driver_ctrl.destroy_like_dc()
        if reader_arm_ctrl is not None:
            reader_arm_ctrl.destroy_like_dc()
        if writer_arm_ctrl is not None:
            writer_arm_ctrl.destroy_like_dc()


if __name__ == "__main__":
    pytest.main([__file__, "-v", "-s"])
