import socket
import json
import time
import threading

class QTClientSimulator:
    def __init__(self, host='127.0.0.1', port=5002):
        self.host = host
        self.port = port
        self.client_socket = None
        self.is_connected = False
        self.stop_event = threading.Event()

    def connect(self):
        """连接到 QT Server"""
        try:
            self.client_socket = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.client_socket.connect((self.host, self.port))
            self.is_connected = True
            print(f"[QT Client] Successfully connected to server at {self.host}:{self.port}")
        except Exception as e:
            print(f"[QT Client] Connection failed: {e}")
            self.is_connected = False

    def send_message(self, message_dict):
        """发送消息到服务器"""
        if not self.is_connected or not self.client_socket:
            print("[QT Client] Not connected to server.")
            return

        try:
            message_str = json.dumps(message_dict)
            # 根据协议，消息以换行符 '' 结尾
            self.client_socket.sendall((message_str + '\n').encode('utf-8'))
            print(f"[QT Client] Sent: {message_str}")
        except Exception as e:
            print(f"[QT Client] Failed to send message: {e}")
            self.is_connected = False

    def send_heartbeat(self):
        """发送心跳包"""
        heartbeat_msg = {"type": "heartbeat"}
        self.send_message(heartbeat_msg)

    def receive_messages(self):
        """接收来自服务器的消息"""
        buffer = ""
        while not self.stop_event.is_set() and self.is_connected:
            try:
                # 设置一个较小的超时，以便可以响应 stop_event
                self.client_socket.settimeout(1.0)
                data = self.client_socket.recv(1024).decode('utf-8')
                if not data:
                    print("[QT Client] Server closed the connection.")
                    break

                buffer += data
                # 处理可能一次收到多条消息的情况
                while '\n' in buffer:
                    line, buffer = buffer.split('\n', 1)
                    if line.strip():
                        try:
                            response = json.loads(line.strip())
                            print(f"[QT Client] Received: {response}")
                        except json.JSONDecodeError:
                            print(f"[QT Client] Received non-JSON data: {line.strip()}")
            except socket.timeout:
                continue # 正常，继续循环
            except Exception as e:
                print(f"[QT Client] Error receiving message: {e}")
                break

        self.is_connected = False

    def start_heartbeat_thread(self, interval=5):
        """启动一个线程，定期发送心跳包"""
        def heartbeat_loop():
            while not self.stop_event.is_set() and self.is_connected:
                self.send_heartbeat()
                time.sleep(interval)

        heartbeat_thread = threading.Thread(target=heartbeat_loop, daemon=True)
        heartbeat_thread.start()
        return heartbeat_thread

    def test_vr_function(self):
        """主测试函数：连接、发送VR模式命令、维持心跳、接收响应"""
        self.connect()
        if not self.is_connected:
            return

        # 启动接收消息的线程
        receive_thread = threading.Thread(target=self.receive_messages, daemon=True)
        receive_thread.start()

        # 启动心跳线程
        heartbeat_thread = self.start_heartbeat_thread()

        time.sleep(3)

        # 发送切换到VR模式的命令
        vr_command = {
            "command": "switch",
            "target": "VR"
        }
        self.send_message(vr_command)

        # 保持主线程运行，直到用户中断
        try:
            while self.is_connected:
                time.sleep(1)
        except KeyboardInterrupt:
            print("[QT Client] Interrupted by user.")

        # 停止所有线程并关闭连接
        self.stop_event.set()
        heartbeat_thread.join(timeout=2)
        receive_thread.join(timeout=2)
        self.close()

    def close(self):
        """关闭连接"""
        self.stop_event.set()
        if self.client_socket:
            try:
                self.client_socket.shutdown(socket.SHUT_RDWR)
            except Exception:
                pass
            try:
                self.client_socket.close()
            except Exception:
                pass
        print("[QT Client] Connection closed.")

if __name__ == "__main__":
    client = QTClientSimulator()
    client.test_vr_function()