import socket, threading, json
from ..utils import logger

class SysB_Server(threading.Thread):
    def __init__(self, host='0.0.0.0', port=9999, name="Socket_Server"):
        super().__init__()
        self.host = host
        self.port = port
        self.name = name
        self.parser = None  # 外部注入 Parser 实例
        self.is_running = False
        self.sock = None
        self._initialize_socket()

    def _initialize_socket(self):
        """初始化socket"""
        try:
            self.sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.sock.settimeout(1.0)  # 设置超时以便能够检查停止信号
            self.sock.bind((self.host, self.port))
            self.sock.listen(5)
        except Exception as e:
            logger.error(f"[{self.name}] Failed to initialize socket: {e}")
            raise

    def run(self):
        """服务器主循环"""
        self.is_running = True
        logger.info(f"[{self.name}] Listening on port {self.port}...")
        
        try:
            while self.is_running:
                try:
                    conn, addr = self.sock.accept()
                    logger.info(f"[{self.name}] Connection from: {addr}")
                    
                    # 为每个连接创建新线程
                    client_thread = threading.Thread(
                        target=self.handle_client_safe,
                        args=(conn, addr),
                        daemon=True,
                        name=f"{self.name}_Client_{addr[0]}_{addr[1]}"
                    )
                    client_thread.start()
                    
                except socket.timeout:
                    continue  # 超时是正常的，继续循环
                except socket.error as e:
                    if self.is_running:
                        logger.warning(f"[{self.name}] Socket error: {e}")
                except Exception as e:
                    if self.is_running:
                        logger.error(f"[{self.name}] Unexpected error: {e}")
                        
        except Exception as e:
            logger.error(f"[{self.name}] Critical server error: {e}")
        finally:
            self.cleanup()

    def handle_client_safe(self, conn, addr):
        """安全的客户端处理包装器"""
        try:
            conn.settimeout(30.0)  # 设置客户端连接超时
            self.handle(conn)
        except Exception as e:
            logger.error(f"[{self.name}] Client {addr} handling error: {e}")
        finally:
            try:
                conn.close()
            except Exception:
                pass

    def handle(self, conn):
        """处理客户端连接 - 子类重写此方法"""
        try:
            data = conn.recv(1024).decode('utf-8')
            if not data.strip():
                return
                
            logger.info(f"[{self.name}] Received data: {data}")
            
            if self.parser is None:
                response = {"status": "error", "message": "Parser not initialized"}
            else:
                response = self.parser.parse(data)
                
            conn.sendall(json.dumps(response).encode('utf-8'))
            
        except socket.timeout:
            logger.warning(f"[{self.name}] Client connection timed out")
        except ConnectionResetError:
            logger.info(f"[{self.name}] Client disconnected")
        except Exception as e:
            logger.error(f"[{self.name}] Handling exception: {e}")
            try:
                error_response = {"status": "error", "message": str(e)}
                conn.sendall(json.dumps(error_response).encode('utf-8'))
            except Exception:
                pass  # 发送错误响应失败，忽略

    def stop(self):
        """停止服务器"""
        logger.info(f"[{self.name}] Stopping server...")
        self.is_running = False
        
    def cleanup(self):
        """清理资源"""
        try:
            if self.sock:
                self.sock.close()
            logger.info(f"[{self.name}] Server cleanup completed")
        except Exception as e:
            logger.error(f"[{self.name}] Cleanup error: {e}")
