from .base_server import SysB_Server
from ..utils import logger, SafeDict
import threading, queue, time, json, socket

class SysB_Server_QT(SysB_Server):
    def __init__(self):
        super().__init__(port=5002, name="QT_Socket_Server")
        self.active_sockets = SafeDict()
        self.active_connections = SafeDict()
        self.last_heartbeat_time = SafeDict()
        self.command_queues = SafeDict()
        self._hb_thread = None
        # self.start_heartbeat_checker()
        self._hb_stop = threading.Event()

    def run(self):
        """QT服务器主循环"""
        self.is_running = True
        logger.info(f"[{self.name}] Starting QT server with heartbeat checker...")
        self._start_heartbeat_checker()  # 启动心跳检测
        
        try:
            while self.is_running:
                try:
                    conn, addr = self.sock.accept()
                    logger.info(f"[{self.name}] QT connection from: {addr}")
                    # import pdb; pdb.set_trace()
                    
                    # QT服务器使用自己的客户端处理逻辑
                    client_thread = threading.Thread(
                        target=self._handle_qt_client,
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
            self._stop_heartbeat_checker()
            self.cleanup()
    
    def _start_heartbeat_checker(self):
        if self._hb_thread and self._hb_thread.is_alive():
            return
        self._hb_stop.clear()
        self._hb_thread = threading.Thread(target=self._hb_loop, daemon=True, name="QTHeartbeat")
        self._hb_thread.start()

    def _stop_heartbeat_checker(self):
        self._hb_stop.set()
        if self._hb_thread and self._hb_thread.is_alive():
            self._hb_thread.join(timeout=2.0)


    def _hb_loop(self):
        while not self._hb_stop.is_set():
            self.check_connections()
            self._hb_stop.wait(5.0)

    def _handle_qt_client(self, conn, addr):
        """QT专用的客户端处理方法"""
        conn_id = f"{addr[0]}:{addr[1]}"
        
        try:
            # 注册连接
            self.active_sockets.set(conn_id, conn)
            self.active_connections.set(conn_id, addr)
            self.last_heartbeat_time.set(conn_id, time.time())
            self.command_queues.set(conn_id, queue.Queue())
            
            conn.settimeout(30.0)
            self._qt_recv_loop(conn, conn_id)
            
        except Exception as e:
            logger.error(f"[QT] Client {addr} error: {e}")
        finally:
            self.cleanup_connection(conn_id)
            try:
                conn.close()
            except Exception:
                pass

    def _qt_recv_loop(self, conn, conn_id):
        buffer = ""  # 缓冲区
        try:
            while self.is_running:
                try:
                    data = conn.recv(1024).decode('utf-8')
                    if not data:
                        break
                    
                    buffer += data
                    logger.debug(f"[QT] Received data from {conn_id}: {data}")
        
                    while '\n' in buffer:
                        line, buffer = buffer.split('\n', 1)
                        if line.strip():
                            self.process_qt_message(conn, conn_id, line.strip())
                except socket.timeout:
                    continue
                except ConnectionResetError:
                    logger.info(f"[QT] Client {conn_id} disconnected")
                    break
                except Exception as e:
                    logger.error(f"[QT] Connection error for {conn_id}: {e}")
                    break                   
        except Exception as e:
            logger.error(f"[QT] Critical error for {conn_id}: {e}")

    def process_qt_message(self, conn, conn_id, message):
        """处理QT消息"""
        try:
            msg = json.loads(message)
            
            if msg.get("type") == "heartbeat":
                # 更新心跳时间
                self.last_heartbeat_time.set(conn_id, time.time())
                response = {"type": "heartbeat", "status": "alive"}
                conn.sendall((json.dumps(response) + '\n').encode('utf-8'))
            else:
                # 处理普通命令
                if self.parser is None:
                    response = {"status": "error", "message": "Parser not initialized"}
                else:
                    # # 将指令加入缓存队列
                    # self.command_queues[conn].append(line)
                    # # 异步处理缓存队列
                    # threading.Thread(target=self.process_command_queue, args=(conn,)).start()
                    response = self.parser.parse(message)
                
                conn.sendall((json.dumps(response) + '\n').encode('utf-8'))
                
        except json.JSONDecodeError as e:
            logger.error(f"[QT] JSON parsing failed for {conn_id}: {e}")
            error_response = {"status": "error", "message": "Invalid JSON format"}
            try:
                conn.sendall((json.dumps(error_response) + '\n').encode('utf-8'))
            except Exception:
                pass
        except Exception as e:
            logger.error(f"[QT] Message processing error for {conn_id}: {e}")

    def check_connections(self):
        """检查连接心跳"""
        if not self.is_running:
            return
            
        now = time.time()
        expired_connections = []
        
        # 检查过期连接
        for conn_id in self.last_heartbeat_time.keys():
            last_heartbeat = self.last_heartbeat_time.get(conn_id, 0)
            if now - last_heartbeat > 15:  # 15秒超时
                expired_connections.append(conn_id)
                logger.warning(f"[QT] Connection {conn_id} heartbeat expired")
        
        # 清理过期连接
        for conn_id in expired_connections:
            self.cleanup_connection(conn_id)

    # def process_command_queue(self, conn):
    #     """异步处理每个客户端的命令队列"""
    #     while True:
    #         with self.lock:
    #             if not self.command_queues[conn]:
    #                 return
    #             data = self.command_queues[conn].pop(0)
    #         try:
    #             response = self.parser.parse(data)
    #             print(f"[QT] Command processed: {response}")
    #         except Exception as e:
    #             print(f"[QT] Failed to send response: {type(e).__name__}, {e}")
    #             with self.lock:
    #                 self.command_queues[conn].insert(0, data)  # 出错放回队列头部
    #             break
    
    def cleanup_connection(self, conn_id):
        self.active_connections.delete(conn_id)
        self.last_heartbeat_time.delete(conn_id)
        self.command_queues.delete(conn_id)
        try:
            conn = self.active_sockets.get(conn_id)
            if conn:
                try:
                    conn.shutdown(socket.SHUT_RDWR)
                except Exception:
                    pass
                try:
                    conn.close()
                except Exception:
                    pass
            self.active_sockets.delete(conn_id)
        except Exception as e:
            logger.warning(f"[QT] Failed to close connection {conn_id}: {e}")
