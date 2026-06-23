"""
RealSense camera publisher — ONE OS PROCESS PER CAMERA.

Each camera runs in its own process (own Python interpreter, own GIL, own CPU
core), so two RealSense cameras with depth alignment + JPEG encode can each
reach ~30 fps instead of sharing a single core (~15 fps) under the GIL.

Topics per camera <name>:
  /<name>/color/image_raw/compressed        (sensor_msgs/CompressedImage)
  /<name>/aligned_depth_to_color/image_raw  (sensor_msgs/Image, if depth_enable)
  /<name>/color/camera_info                 (sensor_msgs/CameraInfo)
"""

import glob
import math
import multiprocessing as mp
import subprocess
import time

import cv2
import numpy as np
import pyrealsense2 as rs
import rclpy
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

from app.core.config import logger, opts

# Color and depth are published TOGETHER from the same frameset, so they keep
# equal counts and are frame-level synchronized (like Butler raw, depth≈color).
# Butler requires MinCameraFPS=30.
CAMERA_FPS   = 30
INFO_FPS     = 1     # republish camera_info at 1 Hz so recordings capture intrinsics
JPEG_QUALITY = 80


# ──────────────────────── single-camera ROS node ────────────────────────
class OneCameraNode(Node):
    """Publishes the topics for a single camera. Runs alone in its process."""

    def __init__(self, cfg: dict):
        super().__init__(f"rs_camera_{cfg['name']}")
        self.cfg = cfg
        name = cfg["name"]

        qos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST, depth=2)
        self.color_pub = self.create_publisher(
            CompressedImage, f"/{name}/color/image_raw/compressed", qos)
        self.depth_pub = (
            self.create_publisher(Image, f"/{name}/aligned_depth_to_color/image_raw", qos)
            if cfg["depth_enable"] else None)
        self.info_pub = self.create_publisher(
            CameraInfo, f"/{name}/color/camera_info", qos)

        self.color_frame_id = f"{name}_color_optical_frame"
        self.depth_frame_id = f"{name}_depth_optical_frame"

        # software blue-channel gain (fixes the D405 yellow cast; 1.0 = off). RealSense path only.
        self.blue_gain = float(cfg.get("color_blue_gain", 1.0))

    def publish_color(self, bgr):
        if self.blue_gain != 1.0:
            bgr = bgr.copy()                       # frame buffer may be read-only
            bgr[:, :, 0] = np.clip(bgr[:, :, 0] * self.blue_gain, 0, 255).astype(np.uint8)
        ok, buf = cv2.imencode(".jpg", bgr, [cv2.IMWRITE_JPEG_QUALITY, JPEG_QUALITY])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.color_frame_id
        msg.format = "jpeg"
        msg.data = buf.tobytes()
        self.color_pub.publish(msg)

    def publish_jpeg(self, jpeg_buf):
        """Publish an already-JPEG-encoded buffer (e.g. a UVC MJPG frame) directly, with no
        decode/re-encode. MJPG frames from V4L2 are complete JPEGs → wire-compatible as-is."""
        msg = CompressedImage()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.color_frame_id
        msg.format = "jpeg"
        msg.data = jpeg_buf.tobytes() if hasattr(jpeg_buf, "tobytes") else bytes(jpeg_buf)
        self.color_pub.publish(msg)

    def publish_depth(self, depth_u16):
        if self.depth_pub is None:
            return
        msg = Image()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.depth_frame_id
        msg.height, msg.width = depth_u16.shape
        msg.encoding = "16UC1"
        msg.step = msg.width * 2
        msg.data = depth_u16.tobytes()
        self.depth_pub.publish(msg)

    def publish_camera_info(self, intr, w, h):
        msg = CameraInfo()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.color_frame_id
        msg.width, msg.height = w, h
        msg.distortion_model = "plumb_bob"
        msg.k = [intr.fx, 0.0, intr.ppx, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 1.0]
        msg.d = list(intr.coeffs)
        msg.r = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
        msg.p = [intr.fx, 0.0, intr.ppx, 0.0, 0.0, intr.fy, intr.ppy, 0.0, 0.0, 0.0, 1.0, 0.0]
        self.info_pub.publish(msg)


def apply_color_options(profile, cfg: dict):
    """Apply optional color exposure/gain/brightness from config to the RGB sensor.

    Picks the sensor exposing `brightness` (the color sensor on D435; the single
    module on D405) so we never touch the stereo/depth sensor by mistake.
    """
    name = cfg["name"]
    try:
        sensors = profile.get_device().query_sensors()
    except Exception as e:
        logger.warning(f"[{name}] cannot query sensors: {e}")
        return
    sensor = next((s for s in sensors if s.supports(rs.option.brightness)), None)
    if sensor is None:
        logger.warning(f"[{name}] no color sensor with brightness option; skip tuning")
        return
    try:
        if cfg["color_auto_exposure"]:
            sensor.set_option(rs.option.enable_auto_exposure, 1)
            if cfg["color_brightness"]:
                sensor.set_option(rs.option.brightness, float(cfg["color_brightness"]))
        else:
            sensor.set_option(rs.option.enable_auto_exposure, 0)
            if cfg["color_exposure"] > 0:
                sensor.set_option(rs.option.exposure, float(cfg["color_exposure"]))
            if cfg["color_gain"] >= 16:
                sensor.set_option(rs.option.gain, float(cfg["color_gain"]))

        # ── white balance ──
        if cfg.get("color_white_balance"):
            sensor.set_option(rs.option.enable_auto_white_balance, 0)
            sensor.set_option(rs.option.white_balance, float(cfg["color_white_balance"]))
        else:
            sensor.set_option(rs.option.enable_auto_white_balance,
                              1 if cfg.get("color_auto_white_balance", True) else 0)

        # ── color science (ISP) — None means leave default ──
        for opt, key in ((rs.option.saturation, "color_saturation"),
                         (rs.option.sharpness,  "color_sharpness"),
                         (rs.option.contrast,   "color_contrast")):
            v = cfg.get(key)
            if v is not None and sensor.supports(opt):
                sensor.set_option(opt, float(v))

        logger.info(f"[{name}] color tuning: AE={cfg['color_auto_exposure']} "
                    f"exp={cfg['color_exposure']} gain={cfg['color_gain']} "
                    f"brightness={cfg['color_brightness']} "
                    f"wb={cfg.get('color_white_balance') or 'auto'} "
                    f"sat={cfg.get('color_saturation')} sharp={cfg.get('color_sharpness')}")
    except Exception as e:
        logger.warning(f"[{name}] failed to set color options: {e}")


# ──────────────────────── per-camera worker process ────────────────────────
def camera_worker(cfg: dict, startup_delay: float):
    """Entry point of each camera's dedicated process."""
    name = cfg["name"]
    if startup_delay > 0:
        time.sleep(startup_delay)

    rclpy.init()
    node = OneCameraNode(cfg)
    logger.info(f"[{name}] process started (SN={cfg['sn']}, model={cfg['mode']})")

    w, h = cfg["width"], cfg["height"]
    rs_cfg = rs.config()
    rs_cfg.enable_device(cfg["sn"])
    rs_cfg.enable_stream(rs.stream.color, w, h, rs.format.bgr8, 30)
    if cfg["depth_enable"]:
        rs_cfg.enable_stream(rs.stream.depth, w, h, rs.format.z16, 30)

    try:
        pipeline = rs.pipeline()
        profile = pipeline.start(rs_cfg)
    except Exception as e:
        logger.error(f"[{name}] failed to start pipeline: {e}")
        rclpy.shutdown()
        return

    apply_color_options(profile, cfg)

    # NOTE: we publish RAW depth (no depth→color alignment), like Butler's raw
    # bag (/camera/depth/image_raw). align.process() is expensive and caps the
    # frame rate / drops frames at 30fps. Alignment, if needed, is a post-step.
    intr = profile.get_stream(rs.stream.color).as_video_stream_profile().get_intrinsics()
    logger.info(f"[{name}] streaming {w}x{h} → publish color+depth@{CAMERA_FPS}fps (raw depth)")

    info_interval  = 1.0 / INFO_FPS
    last_info  = -math.inf
    err_count  = 0

    # NO software frame-rate gate: wait_for_frames() already blocks at the
    # hardware rate (CAMERA_FPS). A `now - last_frame >= 1/fps` gate aliases
    # against the equal hardware period — a frame arriving microseconds early
    # gets dropped and we wait a full period, pulling 30fps down to ~20. So we
    # publish EVERY frameset and let the sensor pace us.
    try:
        while rclpy.ok():
            try:
                try:
                    frames = pipeline.wait_for_frames(timeout_ms=2000)
                except RuntimeError:
                    continue

                now = time.monotonic()
                if now - last_info >= info_interval:
                    node.publish_camera_info(intr, w, h)
                    last_info = now

                cf = frames.get_color_frame()
                if cf:
                    img = np.asanyarray(cf.get_data())
                    if img.ndim == 3:
                        node.publish_color(img)
                if cfg["depth_enable"]:
                    df = frames.get_depth_frame()
                    if df:
                        depth = np.asanyarray(df.get_data())
                        if depth.ndim == 2:
                            node.publish_depth(depth)

            except Exception as e:
                err_count += 1
                if err_count <= 5 or err_count % 100 == 0:
                    logger.warning(f"[{name}] frame skipped ({err_count}): {e}")
                continue
    except KeyboardInterrupt:
        pass
    finally:
        pipeline.stop()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        logger.info(f"[{name}] process stopped")


# ──────────────────────── UVC (V4L2) camera path (e.g. Orbbec Gemini color) ────────────────────────
def _find_v4l_color_node(serial: str):
    """Find the /dev/video* COLOR node for a UVC camera by its USB serial. Node numbers are NOT
    stable across replug, so we match the serial via udev. A multi-stream cam (e.g. Orbbec Gemini)
    also exposes IR/depth nodes that advertise MJPG — those are greyscale (Y10/Y16/GREY). The COLOR
    node is the one with YUYV; we only fall back to MJPG on a node that is NOT greyscale."""
    mjpg_fallback = None
    for dev in sorted(glob.glob("/dev/video*"), key=lambda d: int("".join(filter(str.isdigit, d)) or 0)):
        try:
            props = subprocess.run(["udevadm", "info", "--query=property", "--name", dev],
                                   capture_output=True, text=True, timeout=3).stdout
            sd = dict(line.split("=", 1) for line in props.splitlines() if "=" in line)
            if serial not in (sd.get("ID_SERIAL_SHORT", ""), ) and serial not in sd.get("ID_SERIAL", ""):
                continue
            fmts = subprocess.run(["v4l2-ctl", "-d", dev, "--list-formats"],
                                  capture_output=True, text=True, timeout=3).stdout
            if "YUYV" in fmts:                       # YUYV = unambiguous color node
                return dev
            is_grey = any(g in fmts for g in ("Y10", "Y16", "GREY"))
            if "MJPG" in fmts and not is_grey and mjpg_fallback is None:
                mjpg_fallback = dev
        except Exception:
            continue
    return mjpg_fallback


def _open_uvc_capture(cfg: dict, w: int, h: int, fps: int, use_mjpg: bool):
    """Re-resolve the color node by serial and open it. Returns (cap, dev) or (None, None).
    The /dev/video* numbers shift across replug / USB reset, so we re-find the node on EVERY
    (re)open rather than caching it."""
    dev = _find_v4l_color_node(cfg["sn"])
    if dev is None:
        return None, None
    cap = cv2.VideoCapture(dev, cv2.CAP_V4L2)
    if use_mjpg:
        # MJPG: compressed on the USB wire (~10x less bandwidth). CONVERT_RGB=0 makes cap.read()
        # return the RAW JPEG bytes, which we publish as-is (no decode/re-encode) — also dodges
        # the cv2 MJPG-decode bug.
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"MJPG"))
        cap.set(cv2.CAP_PROP_CONVERT_RGB, 0)
    else:
        cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*"YUYV"))  # raw, decoded to BGR by OpenCV
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, w)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, h)
    cap.set(cv2.CAP_PROP_FPS, fps)
    if not cap.isOpened():
        cap.release()
        return None, None
    return cap, dev


def uvc_camera_worker(cfg: dict, startup_delay: float):
    """Entry point for a UVC (non-RealSense) camera's process. Color-only via OpenCV/V4L2."""
    name = cfg["name"]
    if startup_delay > 0:
        time.sleep(startup_delay)

    rclpy.init()
    node = OneCameraNode(cfg)
    w, h, fps = cfg["width"], cfg["height"], int(cfg.get("color_fps", CAMERA_FPS))
    use_mjpg = str(cfg.get("uvc_format", "YUYV")).upper() == "MJPG"

    cap, dev = _open_uvc_capture(cfg, w, h, fps, use_mjpg)
    while cap is None and rclpy.ok():
        logger.error(f"[{name}] no UVC color node for serial {cfg['sn']} "
                     f"(camera connected?) — retrying in 2s")
        time.sleep(2.0)
        cap, dev = _open_uvc_capture(cfg, w, h, fps, use_mjpg)
    if cap is None:
        rclpy.shutdown()
        return
    logger.info(f"[{name}] UVC {dev} (SN={cfg['sn']}) streaming {w}x{h}@{fps}fps "
                f"[{'MJPG passthrough' if use_mjpg else 'YUYV'}] → {cfg['name']} color")

    # CRITICAL: on read failure we MUST back off. A bare `continue` busy-loops at ~1e6/s when
    # cap.read() returns instantly (e.g. the Orbbec stream dies) — it pegs a full CPU core and
    # floods the log (observed 1.2e8 fails / 36 MB). After REOPEN_AFTER consecutive failures the
    # stream is treated as dead (USB hiccup / node renumber) → release and reopen.
    REOPEN_AFTER = 30
    fail = 0          # consecutive read failures
    err_count = 0     # total, for throttled logging
    try:
        while rclpy.ok():
            ok, frame = cap.read()               # blocks at the hardware rate when healthy -> no fps gate
            if not ok or frame is None:
                fail += 1
                err_count += 1
                if err_count <= 5 or err_count % 100 == 0:
                    logger.warning(f"[{name}] frame read failed (consec={fail}, total={err_count})")
                time.sleep(0.05)                 # back off — never busy-spin
                if fail >= REOPEN_AFTER:
                    logger.warning(f"[{name}] stream dead after {fail} fails → reopening device")
                    cap.release()
                    cap = None
                    while cap is None and rclpy.ok():
                        time.sleep(1.0)
                        cap, dev = _open_uvc_capture(cfg, w, h, fps, use_mjpg)
                    if cap is not None:
                        logger.info(f"[{name}] reopened on {dev}")
                    fail = 0
                continue
            fail = 0
            if use_mjpg:
                buf = np.asarray(frame).reshape(-1)
                if buf.size >= 2 and buf[0] == 0xFF and buf[1] == 0xD8:   # valid JPEG SOI
                    node.publish_jpeg(buf)
                else:
                    err_count += 1
                    if err_count <= 5 or err_count % 100 == 0:
                        logger.warning(f"[{name}] non-JPEG MJPG frame skipped ({err_count})")
            elif frame.ndim == 3:
                node.publish_color(frame)
    except KeyboardInterrupt:
        pass
    finally:
        if cap is not None:
            cap.release()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        logger.info(f"[{name}] process stopped")


def _cam_to_dict(cam) -> dict:
    """Extract picklable plain fields from a pydantic camera config."""
    return {
        "name": cam.name, "sn": cam.sn, "mode": cam.mode,
        "manufacturer": getattr(cam, "manufacturer", "RealSense"),
        "uvc_format": getattr(cam, "uvc_format", "YUYV"),
        "color_fps": getattr(cam, "color_fps", CAMERA_FPS),
        "color_blue_gain": getattr(cam, "color_blue_gain", 1.0),
        "info_enable": getattr(cam, "info_enable", False),
        "width": cam.width, "height": cam.height,
        "depth_enable": cam.depth_enable,
        "color_auto_exposure": cam.color_auto_exposure,
        "color_exposure": cam.color_exposure,
        "color_gain": cam.color_gain,
        "color_brightness": cam.color_brightness,
        "color_auto_white_balance": cam.color_auto_white_balance,
        "color_white_balance": cam.color_white_balance,
        "color_saturation": cam.color_saturation,
        "color_sharpness": cam.color_sharpness,
        "color_contrast": cam.color_contrast,
    }


def main(args=None):
    # 'spawn' gives each camera a clean interpreter (no inherited ROS context)
    ctx = mp.get_context("spawn")
    procs = []
    for i, cam in enumerate(opts.cameras):
        cfg = _cam_to_dict(cam)
        # RealSense → pyrealsense2 worker; anything else (Orbbec/UVC) → V4L2 worker
        is_realsense = cfg.get("manufacturer", "RealSense").lower() in ("realsense", "intel")
        worker = camera_worker if is_realsense else uvc_camera_worker
        p = ctx.Process(target=worker, args=(cfg, i * 3.0), daemon=False)
        p.start()
        procs.append(p)
    logger.info(f"rs_camera: launched {len(procs)} camera process(es)")

    try:
        for p in procs:
            p.join()
    except KeyboardInterrupt:
        for p in procs:
            p.terminate()
        for p in procs:
            p.join(timeout=3)


if __name__ == "__main__":
    main()
