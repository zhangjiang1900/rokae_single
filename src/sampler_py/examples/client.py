import asyncio
import json
import logging

import websockets

# logging.basicConfig(level=logging.INFO, format="%(asctime)s - %(levelname)s - %(message)s", datefmt="%Y-%m-%d %H:%M:%S")
logging.basicConfig(level=logging.INFO, format="%(asctime)s.%(msecs)03d - %(message)s", datefmt="%Y-%m-%d %H:%M:%S")

logger = logging.getLogger(__name__)


# 定义请求的 JSON 结构
def create_request(cmd, mid, type, data):
    return json.dumps({"cmd": cmd, "mid": mid, "type": type, "data": data})


# 处理服务端的响应
async def handle_response(response):
    ws_response = json.loads(response)
    if ws_response["cmd"] == "ACK":
        logger.info(f'{ws_response["cmd"]}, {ws_response["mid"]}, {ws_response["type"]}')
    # if ws_response["cmd"] == "ERROR":
    #     print(ws_response["data"])
    # elif ws_response["cmd"] == "SEND_CAMERA_FRAME":
    #     print(
    #         "SEND_CAMERA_FRAME",
    #         len(ws_response["data"]["image"]),
    #         ws_response["data"]["image_type"],
    #         ws_response["data"]["camera_name"],
    #     )
    # elif ws_response["type"] == "CameraInfoPayload":
    #     print(ws_response["data"])
    elif ws_response["type"] == "SamplerProgressPayload":
        print("SamplerProgressPayload", ws_response["data"])
    #     # exit(1)


# 发送消息的协程
async def send_messages(websocket):
    # if stage == 1:
    # 测试 GET_CAMERA_INFO 命令
    # request = create_request(cmd="GET_CAMERA_INFO", mid=1, type="EmptyPayload", data={})
    # await websocket.send(request)
    # print(f"Sent request: {request}")
    # await asyncio.sleep(2)

    # request = create_request(cmd="START_PREVIEW", mid=2, type="SelectedCameraPayload", data={"camera_names": ["camera_head"]})
    # await websocket.send(request)
    # print(f"Sent request: {request}")

    # await asyncio.sleep(2)

    # request = create_request(cmd="STOP_PREVIEW", mid=3, type="SelectedCameraPayload", data={"camera_names": ["camera_head"]})
    # await websocket.send(request)
    # print(f"Sent request: {request}")

    request = create_request(
        cmd="START_TELEMETRY",
        mid=4,
        type="TelemetryPayload",
        data={"temp_folder": "/tmp", "data_folder": "", "equipment": "device1", "fps": 30},
    )
    await websocket.send(request)
    # print(f"Sent request: {request}")

    await asyncio.sleep(3)

    request = create_request(cmd="STOP_TELEMETRY", mid=5, type="EmptyPayload", data={})
    await websocket.send(request)
    # print(f"Sent request: {request}")

    # request = create_request(
    #     cmd="DATA_POSTPROCESS",
    #     mid=6,
    #     type="TelemetryPayload",
    #     data={"temp_folder": "/tmp", "data_folder": "/data", "equipment": "device1", "fps": 30},
    # )
    # await websocket.send(request)
    # print(f"Sent request: {request}")


# 发送完所有消息后，关闭发送端
# await websocket.close()


# 接收消息的协程
async def receive_messages(websocket):
    try:
        async for response in websocket:
            await handle_response(response)
    except websockets.exceptions.ConnectionClosed:
        print(" ============ Connection closed by server.============")


# WebSocket 客户端逻辑
async def websocket_client():
    uri = f"ws://localhost:{port}"  # 替换为你的 WebSocket 服务器地址和端口
    async with websockets.connect(uri) as websocket:
        # 创建发送和接收任务
        send_task = asyncio.create_task(send_messages(websocket))
        receive_task = asyncio.create_task(receive_messages(websocket))

        # 等待发送和接收任务完成
        await asyncio.gather(send_task, receive_task)


stage = 4
port = 18780

# 运行客户端
asyncio.get_event_loop().run_until_complete(websocket_client())
