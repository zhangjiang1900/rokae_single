import json
from pydantic import BaseModel, Field
from typing import List


class Intrinsic(BaseModel):
    """相机内参"""

    distortion_model: str = Field(default="UNKNOWN", description="畸变模型")
    fx: float = 0.0
    fy: float = 0.0
    k1: float = 0.0
    k2: float = 0.0
    k3: float = 0.0
    p1: float = 0.0
    p2: float = 0.0
    ppx: float = 0.0
    ppy: float = 0.0


class Extrinsic(BaseModel):
    """相机外参"""

    rotation_matrix: List[List[float]] = Field(default_factory=lambda: [[1, 0, 0], [0, 1, 0], [0, 0, 1]])
    translation_vector: List[float] = Field(default_factory=lambda: [0.0, 0.0, 0.0])


class CameraConfig(BaseModel):
    """单个相机配置"""

    manufacturer: str
    mode: str = "D405"
    SN: str = ""
    fps: int = 30
    width: int = 640
    height: int = 480
    intrinsic: Intrinsic = Field(default_factory=Intrinsic)
    extrinsic: Extrinsic = Field(default_factory=Extrinsic)

    def save_json(self, path: str):
        """保存到 JSON 文件"""
        with open(path, "w", encoding="utf-8") as f:
            json.dump(self.model_dump(), f, ensure_ascii=False, indent=2)

    @classmethod
    def load_json(cls, path: str):
        """从 JSON 文件加载 (支持 Pydantic 2.0+)"""
        with open(path, "r", encoding="utf-8") as f:
            json_str = f.read()
        return cls.model_validate_json(json_str, strict=False)


if __name__ == "__main__":
    data = {
        "manufacturer": "test",
        "mode": "test",
        "SN": "test",
        "fps": 30,
        "height": 1080,
        "intrinsic": {
            "fx": 1000.0,
            "fy": 1000.0,
            "k1": 0.0,
            "k2": 0.0,
            "k3": 0.0,
            "p1": 0.0,
            "p2": 0.0,
            "cx": 960.0,
            "cy": 540.0,
        },
        "extrinsic": {
            "R": [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
            "t": [0.0, 0.0, 0.0],
        },
    }
    config = CameraConfig(**data)
    config.save_json("test.json")
