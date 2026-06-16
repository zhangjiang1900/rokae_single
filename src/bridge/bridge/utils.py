import logging
import os
import threading
import time
from logging.handlers import RotatingFileHandler
from typing import Dict, Any, List
import numpy as np
from contextlib import contextmanager
import socket
from datetime import datetime

# =============================
# Logging
# =============================
LOG_LEVEL = os.environ.get("BRIDGE_LOGLEVEL", "INFO").upper()
log_dir = os.path.expanduser("~/.ros/log/bridge_node")
os.makedirs(log_dir, exist_ok=True)
log_filename = f"bridge_node_{datetime.now().strftime('%Y%m%d_%H%M%S')}.log"
log_path = os.path.join(log_dir, log_filename)
logging.basicConfig(
    level=getattr(logging, LOG_LEVEL, logging.INFO),
    format="%(asctime)s - %(name)s - %(levelname)s - %(message)s",
    handlers=[
        RotatingFileHandler(
            log_path, 
            maxBytes=10*1024*1024,  # 单个日志文件最大 10MB
            backupCount=5,          # 最多保留 5 个旧文件
            encoding="utf-8"
        ),
        logging.StreamHandler()
    ]
)
logger = logging.getLogger("bridge_node")

# =============================
# Utils
# =============================

def convert_ndarray(obj):
    """递归转换numpy数组为Python原生类型，增加类型检查"""
    if obj is None:
        return None
    if isinstance(obj, dict):
        return {k: convert_ndarray(v) for k, v in obj.items()}
    elif isinstance(obj, (list, tuple)):
        return [convert_ndarray(i) for i in obj]
    elif isinstance(obj, np.ndarray):
        return obj.tolist()
    elif isinstance(obj, np.generic):
        return obj.item()
    else:
        return obj
    
@contextmanager
def safe_socket_operation(sock, operation_name="socket operation"):
    """安全的socket操作上下文管理器"""
    try:
        yield sock
    except socket.timeout:
        logger.warning("%s timed out", operation_name)
    except socket.error as e:
        logger.error("%s socket error: %s", operation_name, e)
    except Exception as e:
        logger.error("%s unexpected error: %s", operation_name, e)

class SafeDict:
    """线程安全的字典包装器"""
    def __init__(self):
        self._dict: Dict[Any, Any] = {}
        self._lock = threading.RLock()

    def get(self, key, default=None):
        with self._lock:
            return self._dict.get(key, default)

    def set(self, key, value):
        with self._lock:
            self._dict[key] = value

    def delete(self, key):
        with self._lock:
            return self._dict.pop(key, None)

    def keys(self):
        with self._lock:
            return list(self._dict.keys())

    def items(self):
        with self._lock:
            return list(self._dict.items())

    def values(self):
        with self._lock:
            return list(self._dict.values())

    def __contains__(self, key):
        with self._lock:
            return key in self._dict
        
class RateLimiter:
    """速率限制器"""
    def __init__(self, max_calls: int, time_window: float):
        self.max_calls = max_calls
        self.time_window = time_window
        self.calls: List[float] = []
        self.lock = threading.Lock()
    
    def allow(self) -> bool:
        now = time.time()
        with self.lock:
            # 清理过期的调用记录
            self.calls = [call_time for call_time in self.calls if now - call_time < self.time_window]
            
            if len(self.calls) >= self.max_calls:
                return False
            
            self.calls.append(now)
            return True
