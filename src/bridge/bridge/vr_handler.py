import numpy as np
import socket, select, threading, time
from .utils import logger


# =============================
# 常量定义
# =============================
DATA_SIZE = 1344  # sizeof(float)*48*7
INIT_TOLERANCE = 0.0001
LONG_TRIGGER_PHASE = 1
RECOVER_PHASE = 0.1

class VRHandler:
    def __init__(self, config):
        """根据配置文件初始化 VR 相关的变量"""
        self.config = config
        self.data = np.zeros(336, dtype=np.float32)
        self.is_online = False
        self.udpvr_socket = None
        self.data_lock = threading.Lock()
        self.fail_rev_cnt = 0

    def _initialize_udpvr(self):
        """初始化UDP-VR广播"""
        try:
            if self.udpvr_socket:
                logger.info("Closing existing broadcast socket...")
                self.udpvr_socket.close()
                self.udpvr_socket = None

            # self.udpvr_ip = self.config.get_value("Network_config.VR_rev.IP", "0.0.0.0")
            # self.udpvr_port = self.config.get_value("Network_config.VR_rev.Port", 9999)
            # self.udpvr_ip = "192.168.112.97"
            # self.udpvr_port = 4032
            self.udpvr_ip = "0.0.0.0"
            self.udpvr_port = 5015

            # self.udpvr_ip_pub = self.config.get_value("Network_config.VR_broadcast.IP", "255.255.255.255")
            # self.udpvr_port_pub = self.config.get_value("Network_config.VR_broadcast.Port", 9998)
            self.udpvr_ip_pub = "192.168.114.6"
            self.udpvr_port_pub = 4032

            self.udpvr_socket = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            self.udpvr_socket.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
            self.udpvr_socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            self.udpvr_socket.settimeout(1.0)

            # 绑定到监听地址
            self.udpvr_socket.bind((self.udpvr_ip, self.udpvr_port))
    
            logger.info("UDP-VR socket setup successful")

        except Exception as e:
            logger.error(f"Failed to initialize UDP-VR: {e}")
            raise

    def data_process_v2(self, raw_data: bytes):
        float_data = np.frombuffer(raw_data, dtype=np.float32)
        self.data = float_data


    def launch(self):
        if self.udpvr_socket:
            self.udpvr_socket.close()
        self._initialize_udpvr()

        while not self.exit_flag:
            try:
                if not self.udpvr_socket:
                    logger.info("UDP-VR socket already closed, exit VR thread")
                    break
                
                # 设置超时接收
                ready = select.select([self.udpvr_socket], [], [], 1.0)
                
                if ready[0]:
                    buffer, addr = self.udpvr_socket.recvfrom(2048)
                    logger.debug(f"Received {len(buffer)} bytes from {addr}: {buffer}") 
                    
                    if len(buffer) != DATA_SIZE:
                        logger.warning(f"\033[33mWarning: Received data size mismatch: {len(buffer)} bytes, "
                              f"but expected: {DATA_SIZE} bytes\033[0m")
                        continue
                    
                    # 处理接收到的数据
                    with self.data_lock:
                        self.data_process_v2(buffer)
                    
                    self.has_received_data = True
                    self.data_update_success = True
                    self.is_online = True
                    self.fail_rev_cnt = 0
                
                else:
                    # 接收超时
                    logger.warning("\033[33mWarning: Receive timeout\033[0m")
                    self.fail_rev_cnt += 1
                    
                    if self.fail_rev_cnt > self.config.get_value("Network_config.connect_fail_cnt", 10):
                        logger.warning("\033[31mError: Failed to receive data, reset socket now!\033[0m")
                        self.fail_rev_cnt = 0
                        
                        # 发送广播消息
                        try:
                            msg = b"Hello, devices!"
                            self.udpvr_socket.sendto(msg, (self.udpvr_ip_pub, self.udpvr_port_pub))
                        except Exception as e:
                            logger.error(f"Broadcast send failed: {e}")
                    
                    self.is_online = False
                    
            except (ValueError, OSError):
                # socket 已经关闭
                logger.info("UDP-VR socket closed, exiting vr_excute loop")
                break
            except Exception as e:
                logger.error(f"Receive error: {e}")
                time.sleep(0.1)
                continue
    
    def exit(self):
        # logger.info("Starting VR EXIT...")
        try:  
            self.exit_flag = True
            
            # if hasattr(self, 'udpvr_socket'):
            #     self.udpvr_socket.close()

            # logger.info("VR EXIT  successfully")

        except Exception as e:
            logger.error(f"Error during VR EXIT: {str(e)}")


