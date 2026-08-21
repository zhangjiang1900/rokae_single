#!/usr/bin/env python3
"""Select one live reward-classifier ROI and save an Actor crop config."""

from __future__ import annotations

import argparse
import copy
import datetime as dt
import os
import sys
import time
from pathlib import Path

import cv2
import numpy as np


WORKSPACE_ROOT = Path(__file__).resolve().parents[6]
if str(WORKSPACE_ROOT) not in sys.path:
    sys.path.insert(0, str(WORKSPACE_ROOT))

from rl_mark import (  # noqa: E402
    atomic_write_json,
    load_crop_config,
    validate_crop_config,
)


CAMERA_TOPICS = {
    "head": "/head/color/image_raw/compressed",
    "left": "/left/color/image_raw/compressed",
    "right": "/right/color/image_raw/compressed",
}


def build_actor_crop_config(
    base_config,
    *,
    camera,
    image_shape,
    roi,
    base_path,
    topic,
    captured_at=None,
):
    """Clone a valid rl_mark crop config and replace one live camera ROI."""
    _, classifier_camera = validate_crop_config(base_config)
    if camera != classifier_camera:
        raise ValueError(
            f"live crop camera {camera!r} must match classifier_camera "
            f"{classifier_camera!r}"
        )

    source_height, source_width = (int(value) for value in image_shape[:2])
    left, top, width, height = (int(value) for value in roi)
    if (
        source_height <= 0
        or source_width <= 0
        or width <= 0
        or height <= 0
        or left < 0
        or top < 0
        or left + width > source_width
        or top + height > source_height
    ):
        raise ValueError(
            f"invalid {camera} ROI {(left, top, width, height)} for "
            f"{source_width}x{source_height} image"
        )

    timestamp = captured_at or dt.datetime.now().astimezone().isoformat(
        timespec="seconds"
    )
    result = copy.deepcopy(base_config)
    is_full_frame = (left, top, width, height) == (
        0,
        0,
        source_width,
        source_height,
    )
    result["cameras"][camera] = {
        "mode": "full_frame" if is_full_frame else "roi",
        "top": top,
        "left": left,
        "height": height,
        "width": width,
        "source_height": source_height,
        "source_width": source_width,
    }
    result["actor_runtime_crop"] = {
        "source": "live_ros_compressed_image",
        "base_crop_config": str(Path(base_path).expanduser().resolve()),
        "camera": camera,
        "topic": topic,
        "captured_at": timestamp,
        "process_id": os.getpid(),
    }
    result["updated_at"] = timestamp
    validate_crop_config(result)
    return result


def capture_compressed_frame(topic, timeout_sec):
    """Capture one decoded BGR frame from a BEST_EFFORT ROS image topic."""
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import CompressedImage

    class FrameNode(Node):
        def __init__(self):
            super().__init__("rokae_actor_crop_selector")
            self.image = None
            qos = QoSProfile(
                reliability=ReliabilityPolicy.BEST_EFFORT,
                history=HistoryPolicy.KEEP_LAST,
                depth=2,
            )
            self.create_subscription(
                CompressedImage, topic, self._on_image, qos
            )

        def _on_image(self, message):
            image = cv2.imdecode(
                np.frombuffer(message.data, dtype=np.uint8),
                cv2.IMREAD_COLOR,
            )
            if image is not None:
                self.image = image

    rclpy.init(args=None)
    node = FrameNode()
    try:
        deadline = time.monotonic() + float(timeout_sec)
        while node.image is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
        if node.image is None:
            raise TimeoutError(
                f"no decodable image received from {topic} within "
                f"{float(timeout_sec):.1f}s"
            )
        return node.image.copy()
    finally:
        node.destroy_node()
        rclpy.shutdown()


def select_roi(image, camera):
    title = f"Actor reward crop: {camera} (drag ROI, Enter=accept, C=cancel)"
    print(
        f"[actor_crop] Select the reward ROI on the live {camera} image.\n"
        "[actor_crop] Drag with the mouse, then press Enter/Space to accept; "
        "press C to cancel."
    )
    try:
        roi = cv2.selectROI(
            title,
            image,
            showCrosshair=True,
            fromCenter=False,
        )
    finally:
        cv2.destroyAllWindows()
    if tuple(int(value) for value in roi) == (0, 0, 0, 0):
        raise RuntimeError("live crop selection cancelled; Actor was not started")
    return tuple(int(value) for value in roi)


def build_arg_parser():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--base", required=True, type=Path)
    parser.add_argument("--output", required=True, type=Path)
    parser.add_argument("--timeout", type=float, default=10.0)
    return parser


def main():
    args = build_arg_parser().parse_args()
    base_path = args.base.expanduser().resolve()
    output_path = args.output.expanduser().resolve()
    if output_path.exists():
        raise FileExistsError(
            f"refusing to overwrite existing Actor crop config: {output_path}"
        )

    base_config = load_crop_config(base_path)
    _, camera = validate_crop_config(base_config)
    topic = CAMERA_TOPICS[camera]
    print(f"[actor_crop] waiting for camera={camera} topic={topic}")
    image = capture_compressed_frame(topic, args.timeout)
    roi = select_roi(image, camera)
    result = build_actor_crop_config(
        base_config,
        camera=camera,
        image_shape=image.shape,
        roi=roi,
        base_path=base_path,
        topic=topic,
    )
    atomic_write_json(output_path, result)
    print(
        f"[actor_crop] saved camera={camera} "
        f"roi=left:{roi[0]} top:{roi[1]} width:{roi[2]} height:{roi[3]}\n"
        f"[actor_crop] config={output_path}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
