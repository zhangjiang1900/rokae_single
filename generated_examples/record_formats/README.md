# HIL-SERL 与 ROKAE 录制格式小样本

这些文件是不连接 ROS/机械臂的结构示例，不是真实训练数据：

- `hil_serl_success_example.pkl`：模拟 `record_success_fail.py` 的 success 文件，含 1 条 transition。
- `hil_serl_failure_example.pkl`：模拟 failure 文件，含 2 条 transition。
- `rokae_align_camera_example.h5`：模拟 `record.py -> bag_to_h5.py` 的相机时间轴对齐输出，含 4 帧。

核心差别：

| 项目 | HIL-SERL classifier PKL | ROKAE HDF5 |
|---|---|---|
| 根对象 | `list[transition]` | 一个完整 episode 的 HDF5 树 |
| 图像 | 已裁剪/缩放的 RGB `uint8 (1,128,128,3)` | 原分辨率 JPEG 字节，需要解码 |
| 状态 | 扁平的 `state (1,19)`（RAM 配置） | 具名 joint/TCP/gripper datasets |
| action | 策略/人工干预的 6 维归一化动作 | 记录的绝对 joint/TCP 命令 |
| 时间 | 没有显式时间戳 | 纳秒时间戳和源时间戳 |
| 标签 | 由 success/failure 文件归属给出 | `reward` 当前固定为最后一帧 1 |

PKL 内的 `rewards` 不是人工 success/failure 分类标签；上游训练脚本根据文件名把整份 success/failure 数据分别设置为 label 1/0。

重新生成并查看：

```bash
cd /home/zj/rokae_single/generated_examples/record_formats
python generate_examples.py
python inspect_examples.py
```

也可以使用仓库已有的 PKL 查看器：

```bash
python /home/zj/rokae_single/view_pkl.py hil_serl_success_example.pkl --cli
```

`inspect_examples.py` 也可以查看指定的可信文件：

```bash
python inspect_examples.py /path/to/data.pkl /path/to/episode_align_camera.h5
```

读取 HDF5 中第一张 head JPEG：

```python
import cv2
import h5py
import numpy as np

with h5py.File("rokae_align_camera_example.h5", "r") as f:
    jpeg = np.asarray(f["cameras/head/color/data"][0], dtype=np.uint8)
    bgr = cv2.imdecode(jpeg, cv2.IMREAD_COLOR)
    print(bgr.shape)  # (480, 640, 3)
```

注意：PKL 只能加载可信文件，因为 `pickle.load()` 能执行文件中携带的 Python 构造逻辑。
