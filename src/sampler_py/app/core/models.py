import enum
from typing import List, Optional, Union

from pydantic import BaseModel, Field


class EmptyPayload(BaseModel):
    """空负载模型"""

    pass


class TelemetryPayload(BaseModel):
    """遥测数据配置负载"""

    temp_folder: str = Field(..., description="临时文件夹路径")
    data_folder: str = Field(..., description="数据文件夹路径")
    equipment: str = Field(..., description="设备名称")
    fps: int = Field(..., description="帧率", ge=1)


class SelectedCameraPayload(BaseModel):
    """选中相机负载"""

    camera_names: List[str] = Field(..., description="相机名称列表")


class ErrorPayload(BaseModel):
    """错误响应负载"""

    code: int = Field(..., description="错误代码")
    message: str = Field(..., description="错误消息")


class CameraInfo(BaseModel):
    """相机信息子模型"""

    name: str = Field(..., description="相机名称")
    fps: int = Field(..., description="相机帧率")


class CameraInfoPayload(BaseModel):
    """相机信息响应负载"""

    cameras: List[CameraInfo] = Field(..., description="相机信息列表")


class CameraFramePayload(BaseModel):
    """相机帧数据负载"""

    image: str = Field(..., description="图像数据(Base64编码)")
    image_type: str = Field(..., description="图像类型(jpg/png等)")
    camera_name: str = Field(..., description="相机名称")
    dims: List[int] = Field(..., description="图像维度")


class Progress(BaseModel):
    name: str = Field(..., description="dataset 名称")
    count: int = Field(..., description="dataset 帧数")


class SamplerProgressPayload(BaseModel):
    """采样进度负载"""

    camera_frames: List[Progress] = Field(..., description="相机帧信息")
    joint_frames: List[Progress] = Field(..., description="关节帧信息")


class PostProgressPayload(BaseModel):
    """后处理进度负载"""

    progress: float = Field(..., description="进度百分比", ge=0, le=100)


# 定义命令枚举
class RequestCmd(str, enum.Enum):
    GET_CAMERA_INFO = "GET_CAMERA_INFO"
    START_PREVIEW = "START_PREVIEW"
    STOP_PREVIEW = "STOP_PREVIEW"
    START_TELEMETRY = "START_TELEMETRY"
    STOP_TELEMETRY = "STOP_TELEMETRY"
    DATA_POSTPROCESS = "DATA_POSTPROCESS"
    RECOVER = "RECOVER"


# 定义通用请求模型
class RequestModel(BaseModel):
    """通用请求模型"""

    cmd: RequestCmd = Field(..., description="命令类型")
    mid: Optional[int] = Field(None, description="消息ID")
    type: Optional[str] = Field(None, description="消息类型")
    data: Optional[Union[EmptyPayload, TelemetryPayload, SelectedCameraPayload]] = Field(..., description="请求数据")


# 定义命令枚举
class ResponseCmd(str, enum.Enum):
    ACK = "ACK"
    ERROR = "ERROR"
    SEND_CAMERA_FRAME = "SEND_CAMERA_FRAME"
    SEND_SAMPLER_PROCESS = "SEND_SAMPLER_PROCESS"


class ResponseType(str, enum.Enum):
    CameraInfoPayload = "CameraInfoPayload"
    EmptyPayload = "EmptyPayload"
    ErrorPayload = "ErrorPayload"
    PostProgressPayload = "PostProgressPayload"
    CameraFramePayload = "CameraFramePayload"
    SamplerProgressPayload = "SamplerProgressPayload"


# 定义通用响应模型
class ResponseModel(BaseModel):
    """通用响应模型"""

    cmd: ResponseCmd = Field(..., description="命令类型")
    mid: Optional[int] = Field(None, description="消息ID")
    type: Optional[str] = Field(None, description="消息类型")
    data: Optional[
        Union[
            EmptyPayload,
            ErrorPayload,
            CameraInfoPayload,
            CameraFramePayload,
            SamplerProgressPayload,
            PostProgressPayload,
        ]
    ] = Field(..., description="响应数据")
