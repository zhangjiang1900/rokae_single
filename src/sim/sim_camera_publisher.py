#!/usr/bin/env python3
"""
Sim camera publisher — the ROS-side half of the sim camera pipeline.

The Isaac bridge (`rokae_isaaclab_bridge.py --cameras`) renders head/left/right and writes raw RGB
into shm (ImageChannel). This node reads those frames and republishes them as `CompressedImage` on
the SAME topics the real `rs_camera_node` uses, so recording / VLA / RL get sim images with ZERO
changes. Runs in the ROS env (has rclpy + cv2); the Isaac process never touches ROS — images cross
the boundary via shm, dodging the warp/rclpy segfault (see SIM_DROP_IN_PLAN.md Phase 2 note).

Start the Isaac bridge (with --cameras) FIRST — it creates the image shm; this attaches and waits.

Run (ROS env):
    source scripts/ros_setup.sh
    python3 src/sim/sim_camera_publisher.py
"""
import os
import sys
import time

import cv2
import numpy as np  # noqa: F401  (used indirectly via cv2 buffers / sim_shm)
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CompressedImage

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from sim_shm import ImageChannel, MARK_CAM_HEAD, MARK_CAM_LEFT, MARK_CAM_RIGHT  # noqa: E402

# (name, shm mark, ROS topic) — topics match record.py / RokaeEnv (head + left + right).
CAMS = [
    ("head",  MARK_CAM_HEAD,  "/head/color/image_raw/compressed"),
    ("left",  MARK_CAM_LEFT,  "/left/color/image_raw/compressed"),
    ("right", MARK_CAM_RIGHT, "/right/color/image_raw/compressed"),
]
PUB_HZ = 30.0
JPEG_QUALITY = 85


def _attach(mark, retries=600, delay=0.1):
    """Attach an image shm segment (created by the Isaac bridge). Wait/retry for the bridge."""
    last = None
    for _ in range(retries):
        try:
            return ImageChannel(mark, create=False)
        except OSError as e:
            last = e
            time.sleep(delay)
    raise last


class SimCameraPublisher(Node):
    def __init__(self):
        super().__init__("sim_camera_publisher")
        self.get_logger().info("[sim_cam] waiting for Isaac bridge image shm "
                               "(start the bridge with --cameras first) ...")
        self.chans = {n: _attach(m) for n, m, _ in CAMS}
        # BEST_EFFORT/KEEP_LAST depth 2 == what the real camera publisher and the consumers use.
        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        self.pubs = {n: self.create_publisher(CompressedImage, t, qos) for n, _, t in CAMS}
        self.last_seq = {n: -1 for n, _, _ in CAMS}
        self.create_timer(1.0 / PUB_HZ, self._tick)
        self.get_logger().info("[sim_cam] up: publishing /head /left /right from sim shm @ %.0f Hz."
                               % PUB_HZ)

    def _tick(self):
        for n, _, _ in CAMS:
            rgb, seq = self.chans[n].read_rgb()
            if rgb is None or seq == self.last_seq[n]:
                continue
            self.last_seq[n] = seq
            # Isaac renders RGB; encode to a BGR jpeg so downstream cv2.imdecode yields BGR,
            # exactly like the real rs_camera_node (record.py / RokaeEnv both imdecode to BGR).
            bgr = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
            ok, buf = cv2.imencode(".jpg", bgr, [int(cv2.IMWRITE_JPEG_QUALITY), JPEG_QUALITY])
            if not ok:
                continue
            msg = CompressedImage()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = n
            msg.format = "jpeg"
            msg.data = buf.tobytes()
            self.pubs[n].publish(msg)


def main():
    rclpy.init()
    node = SimCameraPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        for ch in node.chans.values():
            ch.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
