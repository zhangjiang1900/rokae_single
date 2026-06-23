import logging
import os
from pathlib import Path
from typing import List, Optional

try:
    import coloredlogs
except ImportError:
    coloredlogs = None
import toml
from pydantic import BaseModel, Field
from pydantic_settings import BaseSettings


class CameraConfig(BaseModel):
    depth_enable: bool
    sn: str
    name: str
    color_fps: float
    color_topic: str
    color_compressed: bool
    depth_fps: float
    depth_topic: str
    depth_compressed: bool

    manufacturer: str
    mode: str
    width: int
    height: int

    # ── color image brightness tuning (optional) ──
    # color_auto_exposure True  : camera auto-adjusts; color_brightness shifts the
    #                             AE target (-64..64), exposure/gain left to AE.
    # color_auto_exposure False : fixed exposure for flicker-free constant brightness;
    #                             uses color_exposure (µs, ≤33000 at 30fps) + color_gain (16..248).
    color_auto_exposure: bool = True
    color_exposure: int = 0      # µs, applied only when AE off (0 = leave)
    color_gain: int = 0          # 16..248, applied only when AE off (0 = leave)
    color_brightness: int = 0    # -64..64, AE-target shift when AE on (0 = default)

    # ── color science (ISP, does NOT affect fps) — None = leave camera default ──
    color_auto_white_balance: bool = True
    color_white_balance: Optional[int] = None  # 2800..6500 K; set disables auto WB
    color_saturation: Optional[int] = None     # 0..100  (higher = more vivid)
    color_sharpness: Optional[int] = None      # 0..100
    color_contrast: Optional[int] = None        # 0..100
    # software per-frame blue-channel multiply (RealSense color path only). D405's blue is
    # ~20% low vs R/G (yellow cast); 1.25 lifts B/R≈0.8→1.0 to match the D435. 1.0 = off.
    color_blue_gain: float = 1.0

    # UVC (non-RealSense, e.g. Orbbec) wire format. "YUYV" = raw (heavy USB bandwidth);
    # "MJPG" = compressed on the wire (~10x less) and published as JPEG passthrough (no re-encode).
    uvc_format: str = "YUYV"

    infra1_enable: bool = False
    infra2_enable: bool = False
    infra1_topic: str = ""
    infra2_topic: str = ""

    info_enable: bool = False
    info_topic: str = ""


class DriverConfig(BaseModel):
    pvt_fps: float
    pvt_topic: str
    end_pos_fps: float
    end_pos_topic: str


class ChassisConfig(BaseModel):
    chassis_pose_topic: str
    chassis_action_speed_topic: str
    chassis_state_speed_topic: str


class StorageConfig(BaseModel):
    root: Path


class WsConfig(BaseModel):
    port: int


class RobotDof(BaseModel):
    lleg: int
    rleg: int
    larm: int
    rarm: int
    waist: int
    neck: int
    rhand: int
    lhand: int


class RobotDetail(BaseModel):
    type: str
    SN: str
    author: str
    version: str
    ee_type: str


class Robot(BaseModel):
    detail: RobotDetail
    dof: RobotDof


class GeneralConfig(BaseModel):
    preview_period: float = Field(0.67)
    progress_period: float = Field(0.2)
    preview_stride: int = Field(3)

    enable_postprocess: bool = Field(True)


class Settings(BaseSettings):
    cameras: List[CameraConfig] = Field([])
    driver: DriverConfig
    chassis: ChassisConfig
    storage: StorageConfig
    ws: WsConfig
    robot: Robot
    general: GeneralConfig

    @classmethod
    def from_toml(cls, toml_file: str | Path = "config.toml") -> "Settings":
        """
        从 TOML 文件创建 Settings 实例
        """
        with open(toml_file, "r", encoding="utf-8") as f:
            data = toml.load(f)
        return cls.model_validate(data, strict=False)


config_path = os.path.expanduser(os.path.join(
    os.environ.get("WHEEL_CONFIG_HOME") or "~/rokae_single/src",
    "config/sampler_config/config.toml",
))

opts = Settings.from_toml(config_path)

logger = logging.getLogger("sampler")

if not logger.handlers:
    format_string = "%(asctime)s %(message)s"
    try:
        coloredlogs.install(level="DEBUG", logger=logger, fmt=format_string, datefmt="%Y-%m-%d %H:%M:%S")
    except Exception:
        logging.basicConfig(level=logging.DEBUG, format=format_string, datefmt="%Y-%m-%d %H:%M:%S")
    logger.propagate = False


if __name__ == "__main__":
    logger.info(opts.robot)
    logger.info(opts.storage.root / "test")
