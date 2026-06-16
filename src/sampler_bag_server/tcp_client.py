import json
import socket
import time
from typing import Tuple


class RemoteRecorderClient:
    def __init__(self, host="127.0.0.1", port=18789):
        self.host = host
        self.port = port

    def _send_command(self, payload: dict) -> Tuple[bool, str]:
        """
        发送 TCP 请求并等待响应
        """
        try:
            with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
                s.settimeout(10.0)  # 防止 C++ 端等待第一帧过久导致这里无响应
                s.connect((self.host, self.port))

                # 发送 JSON
                s.sendall(json.dumps(payload).encode("utf-8"))

                # 接收响应
                data = s.recv(4096)
                if not data:
                    return False, "Empty response from server"

                resp = json.loads(data.decode("utf-8"))
                return resp.get("success", False), resp.get("message", "No message")

        except ConnectionRefusedError:
            return False, "Connection refused. Is the C++ recorder node running?"
        except socket.timeout:
            return False, "Request timed out (Maybe waiting for first frame took too long)"
        except Exception as e:
            return False, f"Socket error: {str(e)}"

    def startStorage(self, storage_root: str, topics: list = None) -> Tuple[bool, str]:
        """
        远程调用 C++ startStorage。
        注意：此函数会阻塞，直到 C++ 端订阅并收到第一帧数据（或超时）。

        Args:
            storage_root: 存储路径
            topics: 要录制的 topics 列表，如果为 None 则录制所有 topics
        """
        payload = {"command": "startStorage", "storage_root": storage_root}
        if topics is not None:
            payload["topics"] = topics
        return self._send_command(payload)

    def stopStorage(self) -> Tuple[bool, str]:
        """
        远程调用 C++ stopStorage。
        """
        payload = {"command": "stopStorage"}
        return self._send_command(payload)


# --- 使用示例 ---
if __name__ == "__main__":
    client = RemoteRecorderClient()

    # 1. 开始录制
    # C++ 端会检查目录是否存在，并应用 QoS Override
    # 只有当 C++ 端收到第一帧数据后，这里才会返回
    print("Requesting start...")
    # 可以指定 topics，例如: client.startStorage("my_bag_test_01", topics=["/camera/image", "/joint_states"])
    # 或者不指定 topics，录制所有: client.startStorage("my_bag_test_01")
    success, msg = client.startStorage(
        "./my_bag_test_01", topics=["/head/color/image_raw/compressed", "/left/color/image_raw/compressed", "/driver_pvt"]
    )
    print(f"Start Result: {success}, Message: {msg}")

    if success:
        # 模拟录制时间
        time.sleep(5)

        # 2. 停止录制
        print("Requesting stop...")
        success, msg = client.stopStorage()
        print(f"Stop Result: {success}, Message: {msg}")
