import json
from typing import List

from pydantic import BaseModel, Field
from pydantic_settings import BaseSettings


class JointConfig(BaseModel):
    name: str
    fps: float


class EndConfig(BaseModel):
    category: str = "continuous"
    type: str = "hand"
    unit: str = "centimeter"
    name: str


class SamplerMetaInfo(BaseSettings):
    author: str
    robot_type: str
    SN: str
    version: str
    ee_type: str
    camera_list: List[str]
    camera_fps: List[float]
    sensor_type: List[str]
    joint: List[JointConfig] = Field(default_factory=list)
    ee_list: List[EndConfig] = Field(default_factory=list)
    create_time: str
    duration: float
    file_size: float

    def save_json(self, path: str):
        """保存到 JSON 文件"""
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.model_dump(), f, ensure_ascii=False, indent=2)

    @classmethod
    def load_json(cls, path: str):
        """从 JSON 文件加载"""
        with open(path, "r", encoding="utf-8") as f:
            data = json.load(f)
        return cls.model_validate(data, strict=False)


# === 示例用法 ===
if __name__ == "__main__":
    data = {
        "author": "青龙",
        "robot_type": "loong",
        "SN": "",
        "version": "1.0.0",
        "ee_type": "omnipicker",
        "camera_list": ["head", "hand_left", "hand_right"],
        "camera_fps": [30, 30, 30],
        "sensor_type": ["rgbd", "rgbd", "rgbd"],
        "joint": [
            {"name": "effector", "fps": 200},
            {"name": "end", "fps": 200},
            {"name": "joint", "fps": 200},
        ],
        "create_time": "2024-09-23 09:42:50 +08:00",
        "duration": "15.058",
        "file_size": "12222.12",
    }

    cfg = SamplerMetaInfo.model_validate(data, strict=False)
    print(cfg)

    # 保存到 json 文件
    cfg.save_json("robot_config.json")

    print("加载 json 文件")
    cfg = SamplerMetaInfo.load_json("robot_config.json")
    print(cfg)
