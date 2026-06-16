import asyncio
import logging
from typing import Dict, Any, Tuple
import traceback
from rclpy.node import Node
import threading
from abc import ABC, abstractmethod
from ..manager.cmd_manager import CmdManager
from ..cmd.cmd_base import CmdState
import asyncio

thread_local = threading.local()
logger = logging.getLogger(__name__)

class TaskBase(ABC):
    """任务基类,所有具体任务需继承此类并实现run方法"""
    _instances: Dict[type, "TaskBase"] = {}
    _singleton_lock = threading.Lock()

    def __new__(cls, *args, **kwargs):
        """单例创建逻辑：确保每个类（父类/子类）仅创建一个实例"""
        with cls._singleton_lock:  
            if cls not in cls._instances:
                cls._instances[cls] = super().__new__(cls)
                cls._instances[cls]._initialized = False
        return cls._instances[cls]
    def __init__(self, node: Node):
        """初始化逻辑：仅执行一次（避免单例下状态重置和资源泄漏）"""
        if self._initialized:
            return
        self._cur_step = 0  # 
        self._node = node  # 
        self.cmd = CmdManager(node)  
        self._cur_state = 3  
        self._initialized = True
        logger.info(f"TaskBase [{self.__class__.__name__}] 初始化完成")

    def __del__(self):
        self.cmd=None

    def get_state(self) -> int:
        return self.cmd.state

    def set_state(self, tar_state: int):
        self.cmd.state = tar_state
        return self.cmd.state

    def get_step(self) -> int:
        return self._cur_step

    def set_step(self, step) -> int:
        self._cur_step = step
    
    @abstractmethod
    def run(self, **kwargs) -> Tuple[bool, str, int]:
        """
        任务执行主方法,子类重写此方法
        """
        raise NotImplementedError(
            f"子类 [{self.__class__.__name__}] 必须实现 run 方法，不可直接调用父类 run"
        )
    
    def stop(self):
        print("Task Base Stop!!!!")
        pass
