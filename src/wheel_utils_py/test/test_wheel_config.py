import shutil
from pathlib import Path
import pytest

from wheel_utils_py.wheel_config.config import (
    ConfigPathError,
    WheelConfig,
)


RESOURCE_DIR = Path(__file__).parent / "resource"


def _copy_resource(tmp_path: Path, file_name: str) -> Path:
    src = RESOURCE_DIR / file_name
    dst = tmp_path / file_name
    shutil.copyfile(src, dst)
    return dst


def test_relative_path_uses_config_root_env(tmp_path, monkeypatch):
    cfg_dir = tmp_path / "test_config"
    cfg_dir.mkdir()
    shutil.copyfile(RESOURCE_DIR / "arm_config.yaml", cfg_dir / "test_config.yaml")

    monkeypatch.setenv("WHEELLOONG_CONFIG_ROOT", str(tmp_path))
    cfg = WheelConfig(file_path="test_config/test_config.yaml")

    assert cfg.file_path == cfg_dir / "test_config.yaml"
    assert cfg.require("model") == "jaka_k1"


def test_arm_config(tmp_path):
    print("Testing arm_config.yaml...")
    cfg_path = _copy_resource(tmp_path, "arm_config.yaml")

    cfg = WheelConfig(file_path=str(cfg_path))

    assert cfg.format == "yaml"
    # NOTE: 以下2个一样
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())
    print("---")

    # test get
    assert cfg.get("model", "") == "jaka_k1"
    assert cfg.get("ip_1", "") == "192.168.2.98"
    assert cfg.get("ip_2", "") == "192.168.2.99"
    assert cfg.get("dof", 0) == 7
    assert cfg.get("mounting_pose", 0) == 1
    assert cfg.get("dh_convention", "") == "standard"
    assert cfg.get("traj_vel_max", 0) == pytest.approx(2000.0)
    assert cfg.get("traj_acc_max", 0) == pytest.approx(2000.0)
    assert cfg.get("none_exist_path", 2) == 2
    assert cfg.get("none_exist_path", None) is None

    print("joint_parameteres: ", cfg.get("joint_parameters", ""))
    print("---")
    print("joint_parameters.joint_1: ", cfg.get("joint_parameters.joint_1", ""))

    assert type(cfg.get("joint_parameters", "")) == dict
    assert type(cfg.get("joint_parameters.joint_1", "")) == dict

    assert cfg.get("joint_parameters.joint_1.joint_pos_min", 0) == pytest.approx(-180.0)
    assert cfg.get("joint_parameters.joint_1.joint_pos_max", 0) == pytest.approx(180.0)
    assert cfg.get("joint_parameters.joint_1.joint_vel_max", 0) == pytest.approx(90.0)
    assert cfg.get("joint_parameters.joint_1.joint_acc_max", 0) == pytest.approx(400.0)
    assert cfg.get("joint_parameters.joint_1.theta_offset", 1.0) == pytest.approx(0.0)
    assert cfg.get("joint_parameters.joint_1.d", 0.0) == pytest.approx(210.0)
    assert cfg.get("joint_parameters.joint_1.a", 1.0) == pytest.approx(0.0)
    assert cfg.get("joint_parameters.joint_1.alpha", 0.0) == pytest.approx(-90.0)

    assert cfg.get("joint_parameters.joint_7.joint_pos_min", 0) == pytest.approx(-180.0)
    assert cfg.get("joint_parameters.joint_7.joint_pos_max", 0) == pytest.approx(180.0)
    assert cfg.get("joint_parameters.joint_7.joint_vel_max", 0) == pytest.approx(150.0)
    assert cfg.get("joint_parameters.joint_7.joint_acc_max", 0) == pytest.approx(400.0)
    assert cfg.get("joint_parameters.joint_7.theta_offset", 1.0) == pytest.approx(0.0)
    assert cfg.get("joint_parameters.joint_7.d", 0.0) == pytest.approx(203.2)
    assert cfg.get("joint_parameters.joint_7.a", 1.0) == pytest.approx(0.0)
    assert cfg.get("joint_parameters.joint_7.alpha", 0.0) == pytest.approx(0.0)

    cfg.set("joint_parameters.joint_1.joint_pos_min", 1.2)
    cfg.set("joint_parameters.joint_1.joint_pos_max", 3.4)
    cfg.set("joint_parameters.joint_1.joint_vel_max", -1.2)
    cfg.set("joint_parameters.joint_1.joint_acc_max", -3.4)
    cfg.set("joint_parameters.joint_1.theta_offset", 5.6)
    cfg.set("joint_parameters.joint_1.d", 123.456)
    cfg.set("joint_parameters.joint_1.a", -123.456)
    cfg.set("joint_parameters.joint_1.alpha", 78.09)

    assert cfg.get("joint_parameters.joint_1.joint_pos_min", 0) == pytest.approx(1.2)
    assert cfg.get("joint_parameters.joint_1.joint_pos_max", 0) == pytest.approx(3.4)
    assert cfg.get("joint_parameters.joint_1.joint_vel_max", 0) == pytest.approx(-1.2)
    assert cfg.get("joint_parameters.joint_1.joint_acc_max", 0) == pytest.approx(-3.4)
    assert cfg.get("joint_parameters.joint_1.theta_offset", 1.0) == pytest.approx(5.6)
    assert cfg.get("joint_parameters.joint_1.d", 0.0) == pytest.approx(123.456)
    assert cfg.get("joint_parameters.joint_1.a", 1.0) == pytest.approx(-123.456)
    assert cfg.get("joint_parameters.joint_1.alpha", 0.0) == pytest.approx(78.09)

    print("joint_parameters.joint_1 after set: ", cfg.get("joint_parameters.joint_1", ""))

    cfg.set("ip_1", "192.168.112.121")
    assert cfg.get("ip_1", "") == "192.168.112.121"

    ip_1 = cfg.require("ip_1")
    assert ip_1 == "192.168.112.121"

    j1_alpha = cfg.require("joint_parameters.joint_1.alpha")
    assert j1_alpha == pytest.approx(78.09)

    with pytest.raises(ConfigPathError):
        cfg.require("joint_parameters.joint_1.none")

    exist = cfg.exists("joint_parameters.joint_1.alpha")
    assert exist is True

    not_exist = cfg.exists("joint_parameters.joint_1.none")
    assert not_exist is False

    # NOTE: 可以改变类型，但不建议这么做，因为可能会导致后续代码出错
    cfg.set("ip_2", 123)
    assert cfg.get("ip_2", 0) == 123
    # NOTE: 使用中自己规范下使用，否则可能出问题
    cfg.set("joint_parameters.joint_1.alpha", "hello_world")
    assert cfg.get("joint_parameters.joint_1.alpha", 0.0) == "hello_world"

    cfg.save()
    # cfg.save(file_path="/home/wheelloong/tmp/abc.yaml")

    with pytest.raises(ConfigPathError):
        cfg.set("joint_parameters.joint_1.none", 78.09)

    with pytest.raises(ConfigPathError):
        cfg.set("none_exist", 78.09)

    root_data = cfg.get_root()
    assert type(root_data) is dict
    print("root_data: ", root_data)


def test_calibrate_config(tmp_path):
    print("Testing calibrate.yaml...")
    cfg_path = _copy_resource(tmp_path, "calibrate.yaml")
    cfg = WheelConfig(file_path=str(cfg_path))
    assert cfg.format == "yaml"
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())

    # tf_cameraLeft_flangeLeft
    # check row 0
    cfg.get("tf_cameraLeft_flangeLeft[0][0]", 0.0) == pytest.approx(0.016704)
    cfg.get("tf_cameraLeft_flangeLeft[0][1]", 0.0) == pytest.approx(-0.999699)
    cfg.get("tf_cameraLeft_flangeLeft[0][2]", 0.0) == pytest.approx(0.017956)
    cfg.get("tf_cameraLeft_flangeLeft[0][3]", 0.0) == pytest.approx(0.121916)
    row_0 = cfg.get("tf_cameraLeft_flangeLeft[0]", [])
    assert type(row_0) is list
    assert row_0 == pytest.approx([0.016704, -0.999699, 0.017956, 0.121916])
    # check row 1
    cfg.get("tf_cameraLeft_flangeLeft[1][0]", 0.0) == pytest.approx(0.999475)
    cfg.get("tf_cameraLeft_flangeLeft[1][1]", 0.0) == pytest.approx(0.016197)
    cfg.get("tf_cameraLeft_flangeLeft[1][2]", 0.0) == pytest.approx(-0.028061)
    cfg.get("tf_cameraLeft_flangeLeft[1][3]", 0.0) == pytest.approx(-0.001066)
    row_1 = cfg.get("tf_cameraLeft_flangeLeft[1]", [])
    assert type(row_1) is list
    assert row_1 == pytest.approx([0.999475, 0.016197, -0.028061, -0.001066])
    # check row 2
    cfg.get("tf_cameraLeft_flangeLeft[2][0]", 0.0) == pytest.approx(0.027762)
    cfg.get("tf_cameraLeft_flangeLeft[2][1]", 0.0) == pytest.approx(0.018415)
    cfg.get("tf_cameraLeft_flangeLeft[2][2]", 0.0) == pytest.approx(0.999445)
    cfg.get("tf_cameraLeft_flangeLeft[2][3]", 0.0) == pytest.approx(0.062262)
    row_2 = cfg.get("tf_cameraLeft_flangeLeft[2]", [])
    assert type(row_2) is list
    assert row_2 == pytest.approx([0.027762, 0.018415, 0.999445, 0.062262])
    # check row 3
    cfg.get("tf_cameraLeft_flangeLeft[3][0]", 0.0) == pytest.approx(0.0)
    cfg.get("tf_cameraLeft_flangeLeft[3][1]", 0.0) == pytest.approx(0.0)
    cfg.get("tf_cameraLeft_flangeLeft[3][2]", 0.0) == pytest.approx(0.0)
    cfg.get("tf_cameraLeft_flangeLeft[3][3]", 0.0) == pytest.approx(1.0)
    row_3 = cfg.get("tf_cameraLeft_flangeLeft[3]", [])
    assert type(row_3) is list
    assert row_3 == pytest.approx([0.0, 0.0, 0.0, 1.0])

    tf_cameraLeft_flangeLeft = cfg.get("tf_cameraLeft_flangeLeft", [])
    print("tf_cameraLeft_flangeLeft: ", tf_cameraLeft_flangeLeft)
    assert type(tf_cameraLeft_flangeLeft) is list

    matrix_left = cfg.get("tf_cameraLeft_flangeLeft", [])
    print("matrix: ", matrix_left)
    expected_left = [
        [0.016704, -0.999699, 0.017956, 0.121916],
        [0.999475, 0.016197, -0.028061, -0.001066],
        [0.027762, 0.018415, 0.999445, 0.062262],
        [0.0, 0.0, 0.0, 1.0],
    ]

    for row, expected_row in zip(matrix_left, expected_left):
        assert row == pytest.approx(expected_row)

    # check tf_cameraRight_flangeRight
    matrix_right = cfg.get("tf_cameraRight_flangeRight", "")
    print("tf_cameraRight_flangeRight: ", matrix_right)
    expected_right = [
        [-0.998739, 0.049286, -0.009507, 0.026459],
        [-0.049185, -0.998733, -0.0106, 0.120016],
        [-0.010018, -0.010119, 0.999899, 0.05738],
        [0.0, 0.0, 0.0, 1.0],
    ]
    for row, expected_row in zip(matrix_right, expected_right):
        assert row == pytest.approx(expected_row)

    # check tf_body_head
    matrix_head = cfg.get("tf_body_head", "")
    print("tf_body_head: ", matrix_head)
    expected_head = [
        [-0.002843, -0.312851, 0.949798, 0.067073],
        [-0.999372, -0.032654, -0.013747, 0.031832],
        [0.035315, -0.949241, -0.312561, 0.22218],
        [0.0, 0.0, 0.0, 1.0],
    ]
    for row, expected_row in zip(matrix_head, expected_head):
        assert row == pytest.approx(expected_row)

    # test set
    cfg.set("tf_cameraLeft_flangeLeft[0]", [-0.998739, 0.049286, -0.009507, 0.026459])
    cfg.set("tf_cameraLeft_flangeLeft[1]", [-0.049185, -0.998733, -0.0106, 0.120016])
    cfg.set("tf_cameraLeft_flangeLeft[2]", [-0.010018, -0.010119, 0.999899, 0.05738])
    cfg.set("tf_cameraLeft_flangeLeft[3]", [0.0, 0.0, 0.0, 1.0])
    matrix_left = cfg.get("tf_cameraLeft_flangeLeft", [])
    expected_right = [
        [-0.998739, 0.049286, -0.009507, 0.026459],
        [-0.049185, -0.998733, -0.0106, 0.120016],
        [-0.010018, -0.010119, 0.999899, 0.05738],
        [0.0, 0.0, 0.0, 1.0],
    ]
    for row, expected_row in zip(matrix_left, expected_right):
        assert row == pytest.approx(expected_row)

    matrix_left = cfg.require("tf_cameraLeft_flangeLeft")
    matrix_right = cfg.require("tf_cameraRight_flangeRight")
    matrix_head = cfg.require("tf_body_head")
    print("matrix_left", matrix_left)
    print("matrix_right", matrix_right)
    print("matrix_head", matrix_head)

    cfg.save()
    # NOTE: 格式或注释等信息可能和原文件不完全一样，但数值保持不变
    # cfg.save(file_path="/home/wheelloong/tmp/abc.yaml")
    matrix_left_save = cfg.require("tf_cameraLeft_flangeLeft")
    matrix_right_save = cfg.require("tf_cameraRight_flangeRight")
    matrix_head_save = cfg.require("tf_body_head")

    for row, expected_row in zip(matrix_left, matrix_left_save):
        assert row == pytest.approx(expected_row)
    for row, expected_row in zip(matrix_right, matrix_right_save):
        assert row == pytest.approx(expected_row)
    for row, expected_row in zip(matrix_head, matrix_head_save):
        assert row == pytest.approx(expected_row)

    cfg.set("tf_cameraLeft_flangeLeft[0][1]", 0.1)
    cfg.set("tf_cameraLeft_flangeLeft[0][2]", 0.2)

    assert cfg.get("tf_cameraLeft_flangeLeft[0][1]") == pytest.approx(0.1)
    assert cfg.get("tf_cameraLeft_flangeLeft[0][2]") == pytest.approx(0.2)


def test_camera_config(tmp_path):
    print("Testing camera.yaml...")
    cfg_path = _copy_resource(tmp_path, "camera.yaml")
    cfg = WheelConfig(file_path=str(cfg_path))
    assert cfg.format == "yaml"
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())

    head_serial = cfg.require("camera_parameters.camera_head_serial")
    assert head_serial == "243322070725"
    head_type = cfg.require("camera_parameters.camera_head_type")
    assert head_type == "D435"

    left_serial = cfg.require("camera_parameters.camera_left_serial")
    assert left_serial == "230322273425"
    left_type = cfg.require("camera_parameters.camera_left_type")
    assert left_type == "D405"

    right_serial = cfg.require("camera_parameters.camera_right_serial")
    assert right_serial == "230322273511"
    right_type = cfg.require("camera_parameters.camera_right_type")
    assert right_type == "D405"

    cfg.set("camera_parameters.camera_head_serial", "13456789")
    assert "13456789" == cfg.require("camera_parameters.camera_head_serial")
    cfg.set("camera_parameters.camera_head_type", "D475")
    assert "D475" == cfg.require("camera_parameters.camera_head_type")


def test_io_config(tmp_path):
    print("Testing io.yaml...")
    cfg_path = _copy_resource(tmp_path, "io.yaml")
    cfg = WheelConfig(file_path=str(cfg_path))
    assert cfg.format == "yaml"
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())
    assert isinstance(cfg.get_root(), list)

    list_0 = cfg.require("[0]")
    print("list_0: ", list_0)
    assert type(list_0) is dict
    assert cfg.get("[0].digital_output", -1) == 0
    value = cfg.get("[0].value", True)
    print("value: ", value)
    assert cfg.get("[0].value", True) is False

    list_2 = cfg.require("[2]")
    assert type(list_2) is dict
    assert cfg.get("[2].group_output", -1) == 0
    assert cfg.get("[2].value", []) == [0, 1]

    cfg.set("[0].value", True)
    assert cfg.get("[0].value")

    cfg.save()
    # cfg.save(file_path="/home/wheelloong/tmp/abc.yaml")


def test_waist_zero(tmp_path):
    print("Testing waist_zero.yaml...")
    cfg_path = _copy_resource(tmp_path, "waist_zero.yaml")
    cfg = WheelConfig(file_path=str(cfg_path))
    assert cfg.format == "yaml"
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())
    assert isinstance(cfg.get_root(), dict)

    assert cfg.get("kinco.resolution", 0) == 65536
    assert cfg.get("kinco.zero", -1) == 0
    assert cfg.get("kinco.distance", 0) == 400

    assert cfg.get("zeroerr.resolution", 0) == 524288
    assert cfg.get("zeroerr.zero", 0) == 262144
    assert cfg.get("zeroerr.degree", 0) == 60

    cfg.set("zeroerr.degree", 55)
    assert cfg.get("zeroerr.degree", 0) == 55


def test_task_json(tmp_path):
    print("Testing task.json...")
    cfg_path = _copy_resource(tmp_path, "task.json")
    cfg = WheelConfig(file_path=str(cfg_path))
    assert cfg.format == "json"
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())
    assert isinstance(cfg.get_root(), dict)

    task_name = cfg.require("current_task_info.task_name")
    assert task_name == "test_task"

    loaded_time = cfg.require("current_task_info.loaded_time")
    assert loaded_time == "2025-12-15T18:12:54.589080"

    cfg.set("current_task_info.task_name", "demo_task")
    assert cfg.get("current_task_info.task_name", "") == "demo_task"


def test_vr_udp_json(tmp_path):
    print("Testing vr_udp.json...")
    cfg_path = _copy_resource(tmp_path, "vr_udp.json")
    cfg = WheelConfig(file_path=str(cfg_path))
    assert cfg.format == "json"
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())
    assert isinstance(cfg.get_root(), dict)

    ip = cfg.require("Network_config.VR_broadcast.IP")
    assert ip == "192.168.2.108"

    port = cfg.require("Network_config.VR_broadcast.Port")
    assert port == 4032

    ip = cfg.require("Network_config.VR_rev.IP")
    assert ip == "0.0.0.0"

    port = cfg.require("Network_config.VR_rev.Port")
    assert port == 5015

    fail_cnt = cfg.require("Network_config.connect_fail_cnt")
    assert fail_cnt == 1

    cfg.set("Network_config.connect_fail_cnt", 100)
    assert cfg.get("Network_config.connect_fail_cnt", 0) == 100

    cfg.save()
    # cfg.save(file_path="/home/wheelloong/tmp/abc.json")

    with pytest.raises(ConfigPathError):
        cfg.set("Network_config.none_exist", 123)


def test_tool_config(tmp_path):
    print("Testing tools.yaml...")
    cfg_path = _copy_resource(tmp_path, "tools.yaml")
    cfg = WheelConfig(file_path=str(cfg_path))
    assert cfg.format == "yaml"
    print("init data: ", cfg.data)
    print("---")
    print("root data: ", cfg.get_root())
    assert isinstance(cfg.get_root(), dict)

    tool = cfg.require("tool")
    assert type(tool) is dict
    assert len(tool) == 3

    for k, v in tool.items():
        assert type(v) is list
        assert len(v) == 2
        assert type(k) is str
        assert v[0] == pytest.approx([0, 1, 2, 3, 4, 5, 6])
        assert v[1] == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])

    t0 = cfg.require("tool.t0")
    assert type(t0) is list
    assert len(t0) == 2
    assert t0[0] == pytest.approx([0, 1, 2, 3, 4, 5, 6])
    assert t0[1] == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])

    t1 = cfg.require("tool.t1")
    assert type(t1) is list
    assert len(t1) == 2
    assert t1[0] == pytest.approx([0, 1, 2, 3, 4, 5, 6])
    assert t1[1] == pytest.approx([0.1, 0.2, 0.3, 0.4, 0.5, 0.6, 0.7])

    new_value = [[6, 5, 4, 3, 2, 1, 0], [0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1]]
    new_tool = {
        "t0": new_value,
        "t1": new_value,
        "t2": new_value,
        "t3": new_value,
        "t4": new_value
    }
    cfg.set("tool", new_tool)

    # cfg.save(file_path="/home/wheelloong/tmp/abc.yaml")
    # reloaded = WheelConfig(file_path="/home/wheelloong/tmp/abc.yaml")

    cfg.save()
    reloaded = WheelConfig(file_path=str(cfg_path))
    reloaded_tool = reloaded.require("tool")
    assert type(reloaded_tool) is dict
    assert len(reloaded_tool) == 5
    for k, v in reloaded_tool.items():
        assert type(v) is list
        assert len(v) == 2
        assert type(k) is str
        assert v[0] == pytest.approx([6, 5, 4, 3, 2, 1, 0])
        assert v[1] == pytest.approx([0.7, 0.6, 0.5, 0.4, 0.3, 0.2, 0.1])
    assert reloaded.require("arm_name") == "jaka_vfa"


if __name__ == '__main__':
    # pytest.main(['-v', '-s'])
    pytest.main([__file__, "-v", "-s"])
