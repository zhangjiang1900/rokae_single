import asyncio
import json
import threading
import traceback

import rclpy
import uvicorn
from app.core.config import logger, opts
from app.core.handles import handleInternalError, handleInvalidMsg, handler_map, handleWsClose
from app.core.models import RequestModel, ResponseModel
from app.core.sampler_bag_node import SamplerBagNode
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from pydantic import ValidationError
from rclpy.executors import MultiThreadedExecutor

app = FastAPI()
sampler_node = None


@app.websocket("/")
async def sampler_endpoint(ws: WebSocket):
    global sampler_node

    await ws.accept()
    logger.info(f"webSocket client connected")

    sampler_node.ws = ws

    loop = asyncio.get_running_loop()
    sampler_node.loop = loop  # ✅ 保存主事件循环
    try:
        async for msg in ws.iter_json():
            req = RequestModel.model_validate(msg)
            res: ResponseModel = await handler_map[req.cmd](sampler_node, req)
            await ws.send_json(res.model_dump())
        logger.info(f"webSocket client disconnected")

    except ValidationError as e:
        res = await handleInvalidMsg(msg, str(e))
        await ws.send_json(res.model_dump())
        await ws.close()
        logger.critical(f"ValidationError! recv invalid msg {msg}. {traceback.format_exc()}")

    except json.JSONDecodeError as e:
        res = await handleInvalidMsg(None, "msg is not a valid json")
        await ws.send_json(res.model_dump())
        await ws.close()
        logger.critical(f"JSONDecodeError! recv invalid msg. {traceback.format_exc()}")

    except WebSocketDisconnect:
        logger.info(f"webSocket client disconnected")
        await handleWsClose(sampler_node)

    except Exception as e:
        res = await handleInternalError(str(e))
        await ws.send_json(res.model_dump())
        await ws.close()
        logger.critical(f"InternalError: {traceback.format_exc()},{type(e)}")


def run_fastapi(port):
    # uvicorn.run(app, host="0.0.0.0", port=port, workers=2)

    uvicorn.run("app.main:app", host="0.0.0.0", port=port, reload=False)


def run_ros2_node():
    global sampler_node

    rclpy.init()
    # sampler_node = SamplerNode()
    sampler_node = SamplerBagNode()
    logger.info("SamplerNode initialized")

    executor = MultiThreadedExecutor(num_threads=4)
    executor.add_node(sampler_node)

    try:
        executor.spin()
    finally:
        executor.shutdown()
        sampler_node.destroy_node()
        rclpy.shutdown()


def run_ros2_node_single_thread():
    global sampler_node

    rclpy.init()
    # sampler_node = SamplerNode()
    sampler_node = SamplerBagNode()
    logger.info("SamplerNode initialized")

    try:
        rclpy.spin(sampler_node)
    finally:
        sampler_node.destroy_node()
        rclpy.shutdown()


def main():
    # thread = threading.Thread(target=run_ros2_node_single_thread, daemon=True, args=())
    thread = threading.Thread(target=run_fastapi, daemon=True, args=(opts.ws.port,))
    thread.start()

    # run_fastapi(opts.ws.port)
    # run_ros2_node() # 使用这个，会有话题preview话题订阅失败的可能性
    run_ros2_node_single_thread()

    thread.join()
    
    rclpy.shutdown()


if __name__ == "__main__":
    main()
