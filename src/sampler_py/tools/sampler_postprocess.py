import argparse
import json
import os
import shutil
from collections import defaultdict
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Dict, List, Tuple


@dataclass
class CameraStats:
    name: str
    has_color: bool
    color_count: int
    has_depth: bool
    depth_count: int
    expected_fps: int = 0
    actual_fps: float = 0.0


@dataclass
class DataStats:
    base_dir: str
    has_data: bool
    required_items_present: bool
    missing_items: List[str] = field(default_factory=list)
    cameras: Dict[str, CameraStats] = field(default_factory=dict)
    meta_camera_list: List[str] = field(default_factory=list)
    camera_diff: Dict[str, List[str]] = field(default_factory=dict)
    duration: float = 0.0


def count_images_in_dir(path: str, exts: tuple) -> int:
    """统计目录下指定后缀的文件数量"""
    if not os.path.isdir(path):
        return 0
    return sum(1 for f in os.listdir(path) if os.path.isfile(os.path.join(path, f)) and f.lower().endswith(exts))


def collect_data_stats(dir_path: str) -> DataStats:
    data_dir = os.path.join(dir_path, "data")
    required_items = ["camera", "meta_info.json", "record"]

    stats = DataStats(
        base_dir=dir_path,
        has_data=os.path.isdir(data_dir),
        required_items_present=False,
    )

    if not stats.has_data:
        return stats

    # 检查必要项
    missing = []
    for item in required_items:
        if not os.path.exists(os.path.join(data_dir, item)):
            missing.append(item)

    stats.missing_items = missing
    stats.required_items_present = len(missing) == 0

    # 读取 meta_info.json
    meta_path = os.path.join(data_dir, "meta_info.json")
    meta_info = {}
    if os.path.isfile(meta_path):
        with open(meta_path, "r") as f:
            meta_info = json.load(f)
        stats.meta_camera_list = meta_info.get("camera_list", [])
        stats.duration = float(meta_info.get("duration", 0.0))

    # 遍历 camera 目录
    camera_dir = os.path.join(data_dir, "camera")
    actual_cameras = []
    if os.path.isdir(camera_dir):
        for cam_name in os.listdir(camera_dir):
            cam_path = os.path.join(camera_dir, cam_name)
            if os.path.isdir(cam_path):
                actual_cameras.append(cam_name)

                # color 必须存在且统计 jpg
                color_path = os.path.join(cam_path, "color")
                color_count = count_images_in_dir(color_path, (".jpg", ".jpeg"))
                has_color = os.path.isdir(color_path) and color_count > 0

                # depth 可选，统计 png
                depth_path = os.path.join(cam_path, "depth")
                depth_count = count_images_in_dir(depth_path, (".png",))
                has_depth = os.path.isdir(depth_path) and depth_count > 0

                # 预期 fps
                expected_fps = 0
                if "camera_list" in meta_info and cam_name in meta_info["camera_list"]:
                    idx = meta_info["camera_list"].index(cam_name)
                    expected_fps = meta_info["camera_fps"][idx]

                # 实际 fps = color_count / duration
                actual_fps = round(color_count / stats.duration, 2) if stats.duration > 0 else 0.0

                stats.cameras[cam_name] = CameraStats(
                    name=cam_name,
                    has_color=has_color,
                    color_count=color_count,
                    has_depth=has_depth,
                    depth_count=depth_count,
                    expected_fps=expected_fps,
                    actual_fps=actual_fps,
                )

    # 计算 meta 和实际的差异
    expected_set = set(stats.meta_camera_list)
    actual_set = set(actual_cameras)
    stats.camera_diff = {
        "missing": list(expected_set - actual_set),
        "extra": list(actual_set - expected_set),
    }

    return stats


def collect_all_stats(base_dir: str) -> List[DataStats]:
    """遍历 base_dir 下的子目录，按时间排序，收集 DataStats"""
    subdirs = [os.path.join(base_dir, d) for d in os.listdir(base_dir) if os.path.isdir(os.path.join(base_dir, d))]

    # 按文件夹修改时间排序（使用 mtime）
    subdirs.sort(key=lambda d: os.path.getmtime(d))

    stats_list = []
    for d in subdirs:
        try:
            stats = collect_data_stats(d)
            stats_list.append(stats)
        except Exception as e:
            print(f"[WARN] Failed to process {d}: {e}")

    return stats_list


def plot_stats(stats_list: List[DataStats]):
    import matplotlib.pyplot as plt

    """画图：两个子图，分别显示 has_data 和 required_items_present"""
    x = list(range(len(stats_list)))
    has_data = [1 if s.has_data else 0 for s in stats_list]
    required_ok = [1 if s.required_items_present else 0 for s in stats_list]
    labels = [os.path.basename(s.base_dir) for s in stats_list]

    fig, axes = plt.subplots(2, 1, figsize=(12, 8), sharex=True)

    # 子图1: has_data
    axes[0].plot(x, has_data, marker="o", color="tab:blue", label="has_data")
    axes[0].set_ylabel("has_data (0/1)")
    axes[0].set_yticks([0, 1], ["No", "Yes"])
    axes[0].legend()
    axes[0].grid(True, linestyle="--", alpha=0.6)

    # 子图2: required_items_present
    axes[1].plot(x, required_ok, marker="s", color="tab:orange", label="required_items_present")
    axes[1].set_ylabel("required_items_present (0/1)")
    axes[1].set_yticks([0, 1], ["No", "Yes"])
    axes[1].set_xticks(x, labels, rotation=45, ha="right")
    axes[1].legend()
    axes[1].grid(True, linestyle="--", alpha=0.6)

    fig.suptitle("Data Validation Statistics", fontsize=14)
    plt.tight_layout()
    plt.show()


def plot_camera_fps(stats_list: List[DataStats]):
    import matplotlib.pyplot as plt

    """每个相机一个子图，显示实际 FPS 折线"""
    # 收集所有相机名称
    all_cameras = set()
    for s in stats_list:
        all_cameras.update(s.cameras.keys())
    all_cameras = sorted(all_cameras)

    x = list(range(len(stats_list)))
    labels = [os.path.basename(s.base_dir) for s in stats_list]

    fig, axes = plt.subplots(len(all_cameras), 1, figsize=(12, 4 * len(all_cameras)), sharex=True)

    # 如果只有一个相机，axes 不是 list，需要包装成 list
    if len(all_cameras) == 1:
        axes = [axes]

    for ax, cam in zip(axes, all_cameras):
        fps_values = []
        for s in stats_list:
            if cam in s.cameras:
                fps_values.append(s.cameras[cam].actual_fps)
            else:
                fps_values.append(0.0)  # 缺失相机记为 0

        ax.plot(x, fps_values, marker="o", label=f"{cam} actual_fps", color="tab:blue")
        ax.set_ylabel("FPS")
        ax.set_title(f"Camera: {cam}")
        ax.grid(True, linestyle="--", alpha=0.6)
        ax.legend()

    # 统一 x 轴标签（在最下面的子图）
    axes[-1].set_xticks(x, labels, rotation=45, ha="right")

    fig.suptitle("Actual FPS per Camera", fontsize=14)
    plt.tight_layout()
    plt.show()


from collections import Counter
from dataclasses import dataclass, field
from typing import Dict, List


@dataclass
class FolderQualityStats:
    total: int
    good: int
    bad: int
    bad_percentage: float
    bad_has_data: int
    bad_required_items: int
    missing_items_count: Dict[str, int] = field(default_factory=dict)


def compute_quality_stats(stats_list: List[DataStats], required_items: List[str]) -> FolderQualityStats:
    total = len(stats_list)

    bad_has_data = sum(1 for s in stats_list if not s.has_data)
    bad_required_items = sum(1 for s in stats_list if not s.required_items_present)
    bad = sum(1 for s in stats_list if (not s.has_data) or (not s.required_items_present))
    good = total - bad

    # 统计缺失的 required_items
    missing_items_counter = Counter()
    for s in stats_list:
        if not s.required_items_present:
            for item in required_items:
                if item in s.missing_items:
                    missing_items_counter[item] += 1

    bad_percentage = (bad / total * 100.0) if total > 0 else 0.0

    return FolderQualityStats(
        total=total,
        good=good,
        bad=bad,
        bad_percentage=round(bad_percentage, 2),
        bad_has_data=bad_has_data,
        bad_required_items=bad_required_items,
        missing_items_count=dict(missing_items_counter),
    )


def collect_camera_actual_fps(stats_list: List[DataStats]) -> Dict[str, List[float]]:
    """
    统计每个相机的真实帧率
    :param stats_list: 多个 DataStats
    :return: {camera_name: [fps1, fps2, ...]}
    """
    # 收集所有相机名称
    all_cameras = set()
    for s in stats_list:
        all_cameras.update(s.cameras.keys())
    all_cameras = sorted(all_cameras)

    fps_dict = {cam: [] for cam in all_cameras}

    for s in stats_list:
        for cam in all_cameras:
            if cam in s.cameras:
                fps_dict[cam].append(s.cameras[cam].actual_fps)
            else:
                fps_dict[cam].append(0.0)  # 缺失相机记为 0

    return fps_dict


from typing import Dict, List

import numpy as np


def summarize_camera_fps(stats_list: List[DataStats]):
    """
    对每个相机统计真实帧率: 平均值，中位值，最大最小值
    排除不完整数据(has_data=False 或 required_items_present=False)
    """
    # 收集所有相机名称
    all_cameras = set()
    for s in stats_list:
        all_cameras.update(s.cameras.keys())
    all_cameras = sorted(all_cameras)

    for cam in all_cameras:
        fps_values = []
        for s in stats_list:
            # 排除不完整数据
            if not s.has_data or not s.required_items_present:
                continue
            if cam in s.cameras:
                fps_values.append(s.cameras[cam].actual_fps)
        if fps_values:
            fps_array = np.array(fps_values)
            avg = np.mean(fps_array)
            median = np.median(fps_array)
            fmax = np.max(fps_array)
            fmin = np.min(fps_array)
            print(f"Camera: {cam}")
            print(f"  Average FPS: {avg:.2f}")
            print(f"  Median FPS:  {median:.2f}")
            print(f"  Max FPS:     {fmax:.2f}")
            print(f"  Min FPS:     {fmin:.2f}\n")
        else:
            print(f"Camera: {cam} - No valid data available.\n")


from typing import Dict, List, Tuple


def collect_fps_anomalies(stats_list: List[DataStats], fps_min=20.0, fps_max=40.0) -> Dict[str, List[Tuple[str, float]]]:
    """
    收集异常 FPS 值及其所属文件夹
    :param stats_list: DataStats 列表
    :param fps_min: 最小正常 FPS
    :param fps_max: 最大正常 FPS
    :return: {camera_name: [(base_dir, fps), ...]}
    """
    anomaly_dict: Dict[str, List[Tuple[str, float]]] = {}

    # 收集所有相机名称
    all_cameras = set()
    for s in stats_list:
        all_cameras.update(s.cameras.keys())
    all_cameras = sorted(all_cameras)

    # 初始化字典
    for cam in all_cameras:
        anomaly_dict[cam] = []

    # 遍历统计
    for s in stats_list:
        if not s.has_data or not s.required_items_present:
            continue  # 排除不完整数据
        for cam in all_cameras:
            if cam in s.cameras:
                fps = s.cameras[cam].actual_fps
                if fps < fps_min or fps > fps_max:
                    anomaly_dict[cam].append((s.base_dir, fps))

    return anomaly_dict


def check_h5(filepath):
    import h5py

    error_info = []
    try:
        with h5py.File(filepath, "r") as f:
            # assert "action" in f and "state" in f, "H5 file does not contain required datasets"
            for topgroup in ["action", "state"]:
                if topgroup not in f:
                    error_info.append(f"{topgroup} group not found")
                for group in ["effector", "joint", "end"]:
                    if group not in f[topgroup]:
                        error_info.append(f"{topgroup}/{group} group not found")
                    for ds in ["position", "effort", "velocity"]:
                        if ds not in f[topgroup]["joint"]:
                            error_info.append(f"{topgroup}/joint/{ds} dataset not found")
                        if len(f[topgroup]["joint"][ds].shape) != 2:
                            error_info.append(f"{topgroup}/joint/{ds} dataset shape is error: {f[topgroup]['joint'][ds].shape}")
                    for ds in ["position", "orientation"]:
                        if ds not in f[topgroup]["end"]:
                            error_info.append(f"{topgroup}/end/{ds} dataset not found")
                        if len(f[topgroup]["end"][ds].shape) != 3:
                            error_info.append(f"{topgroup}/end/{ds} dataset shape is error: {f[topgroup]['end'][ds].shape}")
                    for ds in ["position", "force"]:
                        if ds not in f[topgroup]["effector"]:
                            error_info.append(f"{topgroup}/effector/{ds} dataset not found")
            if error_info:
                return False, "\n".join(error_info)
            return True, ""
    except Exception as e:
        return False, str(e)


def delete_incomplete_data(stats_list: List[DataStats], fps_anomalies: Dict[str, List[Tuple[str, float]]]):
    """
    打印不完整数据及原因，并按用户确认删除对应文件夹
    """
    # 收集待删除文件夹及原因
    delete_reasons = defaultdict(list)

    # 根据 has_data / required_items_present 判定
    for s in stats_list:
        if not s.has_data:
            delete_reasons[s.base_dir].append("has_data=False")
        if not s.required_items_present:
            delete_reasons[s.base_dir].append("required_items_present=False")

        vaild, err_ms = check_h5(Path(s.base_dir) / "data/record/raw_joints.h5")
        if not vaild:
            delete_reasons[s.base_dir].append(f"h5文件损坏:{err_ms}")

    # 根据 FPS 异常判定
    for cam, records in fps_anomalies.items():
        for base_dir, fps in records:
            delete_reasons[base_dir].append(f"FPS异常 ({cam}: {fps:.2f})")

    if not delete_reasons:
        print("没有需要删除的不完整数据。")
        return

    # 打印待删除文件夹及原因
    print(f"待删除的文件夹数量: {len(delete_reasons)}")
    for d, reasons in sorted(delete_reasons.items()):
        reason_str = ", ".join(reasons)
        print(f"  {d}  -->  原因: {reason_str}")

    # 确认删除
    confirm = input("确认删除以上文件夹吗？输入 'Y' 才删除: ")
    if confirm.strip().upper() == "Y":
        for d in delete_reasons.keys():
            try:
                shutil.rmtree(d)
                print(f"已删除: {d}")
            except Exception as e:
                print(f"删除失败: {d}, 错误: {e}")
    else:
        print("取消删除。")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="统计并删除不完整数据")
    parser.add_argument("base_dir", default="~/Downloads/aa", help="数据根目录，例如 /media/wx/QL_ros2")
    parser.add_argument("-d", "--delete_incomplete", action="store_true", help="删除不完整数据")
    parser.add_argument("--fps_min", type=float, default=20.0, help="异常帧率下限")
    parser.add_argument("--fps_max", type=float, default=50.0, help="异常帧率上限")
    args = parser.parse_args()

    # 收集 DataStats
    # base_dir = "/home/wx/Downloads/aa"
    delete_incomplete = True
    # delete_incomplete = args.delete_incomplete
    base_dir = args.base_dir
    stats_list = collect_all_stats(base_dir)

    required_items = ["camera", "meta_info.json", "record"]
    quality = compute_quality_stats(stats_list, required_items)
    print(quality)

    # 收集 FPS 异常
    fps_anomalies = collect_fps_anomalies(stats_list, fps_min=args.fps_min, fps_max=args.fps_max)

    if delete_incomplete:
        delete_incomplete_data(stats_list, fps_anomalies)
    else:
        print("delete_incomplete 未启用，仅打印统计信息。")
        # 可以选择打印统计信息
        for cam, records in fps_anomalies.items():
            print(f"Camera: {cam}, anomaly count: {len(records)}")


"""
python src/sampler_py/tools/sampler_postprocess.py /home/wx/Downloads/LoongDataMiddleware_1.0.10/tmp/workspace
"""
