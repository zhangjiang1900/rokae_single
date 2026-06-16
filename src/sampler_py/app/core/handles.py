from pathlib import Path

from app.core.config import logger, opts
from app.core.models import *
from app.core.sampler_bag_node import SamplerBagNode


async def handlerGetCameraInfo(node: Union[SamplerBagNode], req: RequestModel) -> ResponseModel:
    cameras_res = []
    for camera in opts.cameras:
        cameras_res.append(CameraInfo(name=camera.name, fps=camera.color_fps))
    # logger.debug(f"Get camera info {cameras_res}")

    res = CameraInfoPayload(cameras=cameras_res)
    return ResponseModel(
        cmd=ResponseCmd.ACK,
        mid=req.mid,
        type=ResponseType.CameraInfoPayload,
        data=res,
    )


async def handleStartPreview(node: Union[SamplerBagNode], req: RequestModel) -> ResponseModel:
    if req.data:
        payload = SelectedCameraPayload.model_validate(req.data)
        cameras = [camera.name for camera in opts.cameras]
        camera_names = list(set(payload.camera_names) & set(cameras))
        node.startPreview(camera_names)
        logger.info(f"Start preview: {camera_names}")
    else:
        node.startPreview(opts.cameras)
        logger.info("Start preview: all cameras")

    return ResponseModel(
        cmd=ResponseCmd.ACK,
        mid=req.mid,
        type=ResponseType.EmptyPayload,
        data=EmptyPayload(),
    )


async def handleStopPreview(node: Union[SamplerBagNode], req: RequestModel) -> ResponseModel:
    # payload = SelectedCameraPayload.model_validate(req.data)

    node.stopPreview()
    logger.info(f"Stop preview")

    return ResponseModel(
        cmd=ResponseCmd.ACK,
        mid=req.mid,
        type=ResponseType.EmptyPayload,
        data=EmptyPayload(),
    )


async def handleStartStorage(node: Union[SamplerBagNode], req: RequestModel) -> ResponseModel:
    if req.data:
        payload = TelemetryPayload.model_validate(req.data)
        bag_root = Path(payload.temp_folder)
    else:
        bag_root = opts.storage.root / "temp"

    if not opts.general.enable_postprocess:
        bag_root = payload.data_folder

    success, err_msg = node.startStorage(bag_root)
    logger.info(f"Start storage result: {success}, {err_msg}")

    if success:
        return ResponseModel(
            cmd=ResponseCmd.ACK,
            mid=req.mid,
            type=ResponseType.EmptyPayload,
            data=EmptyPayload(),
        )
    else:
        err = ErrorPayload(code=400, message=f"Invalid message:{err_msg}")
        return ResponseModel(
            cmd=ResponseCmd.ERROR,
            mid=req.mid if req.mid else -1,
            type=ResponseType.ErrorPayload,
            data=err,
        )


async def handleStopStorage(node: Union[SamplerBagNode], req: RequestModel) -> ResponseModel:
    success, err_msg = node.stopStorage()
    logger.info(f"Stop storage result: {success}, {err_msg}")

    if success:
        return ResponseModel(
            cmd=ResponseCmd.ACK,
            mid=req.mid,
            type=ResponseType.EmptyPayload,
            data=EmptyPayload(),
        )
    else:
        err = ErrorPayload(code=400, message=f"Invalid message:{err_msg}")
        return ResponseModel(
            cmd=ResponseCmd.ERROR,
            mid=req.mid if req.mid else -1,
            type=ResponseType.ErrorPayload,
            data=err,
        )


async def handleDataPostProcess(node: Union[SamplerBagNode], req: RequestModel) -> ResponseModel:
    if req.data:
        payload = TelemetryPayload.model_validate(req.data)
        bag_root = Path(payload.temp_folder)
        storage_root = Path(payload.data_folder)
    else:
        bag_root = opts.storage.root / "temp"
        storage_root = opts.storage.root / "data"

    if not opts.general.enable_postprocess:
        logger.info("Postprocess disabled")
    else:
        logger.info(f"Data post process: {bag_root} -> {storage_root}")
        node.postProcess(bag_root, storage_root)

    res = PostProgressPayload(progress=1.0)
    return ResponseModel(
        cmd=ResponseCmd.ACK,
        mid=req.mid,
        type=ResponseType.PostProgressPayload,
        data=res,
    )


async def handleRecover(node: Union[SamplerBagNode], req: RequestModel) -> ResponseModel:
    logger.info(f"Recover: {req.data}")

    node.recover()
    return ResponseModel(
        cmd=ResponseCmd.ACK,
        mid=req.mid,
        type=ResponseType.EmptyPayload,
        data=EmptyPayload(),
    )


async def handleInvalidMsg(req: Optional[dict], detail: str) -> ResponseModel:
    err = ErrorPayload(code=400, message=f"Invalid message:{detail}")
    return ResponseModel(
        cmd=ResponseCmd.ERROR,
        mid=-1,
        type=ResponseType.ErrorPayload,
        data=err,
    )


async def handleInternalError(detail: str) -> ResponseModel:
    err = ErrorPayload(code=500, message=f"Internal error:{detail}")
    return ResponseModel(
        cmd=ResponseCmd.ERROR,
        mid=-1,
        type=ResponseType.ErrorPayload,
        data=err,
    )


async def handleWsClose(node: Union[SamplerBagNode]):
    logger.info(f"WsClose do Recover")

    node.recover()


handler_map = {
    RequestCmd.GET_CAMERA_INFO: handlerGetCameraInfo,
    RequestCmd.START_PREVIEW: handleStartPreview,
    RequestCmd.STOP_PREVIEW: handleStopPreview,
    RequestCmd.START_TELEMETRY: handleStartStorage,
    RequestCmd.STOP_TELEMETRY: handleStopStorage,
    RequestCmd.DATA_POSTPROCESS: handleDataPostProcess,
    RequestCmd.RECOVER: handleRecover,
}
